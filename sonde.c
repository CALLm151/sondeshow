/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * sonde.c — radiosonde decoding for sondeshow.
 *
 * The decoders (rs1729, see rs1729/README.md) run as separate processes: they get
 * IQ float32 at 64 kHz on stdin and write JSON lines to stdout.
 *
 * Modes (-T / ?T=):
 *   auto (default) or a list of more than one type: only the dft_detect detector runs
 *        (limited to the chosen types); once it finds a type, it stops and only the matching
 *        decoder is started, with the frequency offset the detector measured. If the decoder
 *        outputs nothing for 30 s or the frequency changes — back to searching.
 *   all  — all decoders at once (heavy: an Orange Pi does not have enough CPU).
 *   one type — only its decoder.
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <signal.h>
#include <pthread.h>
#include <time.h>
#include <sys/wait.h>
#include "sonde.h"

#define CH_FS SONDE_FS
#define MAXN  32768                  /* at most this many samples per sonde_feed call */

static const char *dec_names[] = {
    "rs41mod", "m10m20mod", "dfm09mod", "imet54mod", "lms6Xmod",
    "meisei100mod", "mp3h1mod", "mts01mod", "cf06ht03mod",
};
#define NDEC (int)(sizeof dec_names / sizeof dec_names[0])
#define DEC_ALL ((1 << NDEC) - 1)
_Static_assert(NDEC + 1 <= SONDE_MAXFD, "SONDE_MAXFD");
/* short names for -T and /ctl?T= (in the same order) */
static const char *dec_short[NDEC] = {
    "rs41", "m10", "dfm", "imet54", "lms6", "meisei", "mrz", "mts01", "cf06",
};
/*
 * Extra arguments: as radiosonde_auto_rx starts them (autorx/decode.py), so that the values
 * match the other receivers in SondeHub: RS41 --ptu2 (humidity by the RH2 method) and
 * --jsnsubfrm1 (the calibration once, for rs41_subframe), M10/M20 -vvv (no humidity otherwise);
 * --ptu where supported; --auto for DFM detects the polarity
 * (DFM-06 is inverted); --dc = the decoder's own offset correction.
 * The AFC here (centring on the mean frequency) is used only for RS41: its spectrum is
 * symmetric and the narrow IQ filter of rs41mod (7.4 kHz) needs it, while --dc loses ~3 dB there.
 * For M10 the mean frequency is ~4.6 kHz away from what the decoder expects (checked with
 * a real sonde), so the others get the channel without AFC and correct it themselves with --dc.
 */
static const char *dec_args[NDEC][3] = {
    { "--ptu2", "--jsnsubfrm1" }, { "--ptu", "--dc", "-vvv" }, { "--ptu", "--auto", "--dc" }, { "--ptu", "--dc" }, { "--dc" },
    { "--ptu", "--dc" }, { "--ptu", "--dc" }, { "--dc" }, { "--dc" },
};
static const char dec_afc[NDEC] = { 1, 0, 0, 0, 0, 0, 0, 0, 0 };
/* the type names in dft_detect (for --types and for recognising its output) */
static const char *dec_dft[NDEC] = {
    "RS41", "M10,M20", "DFM9", "IMET5", "LMS6", "MEISEI", "MRZ", "MTS01", "CF6GTH",
};
static char dec_dir[1024];
static int dec_avail;                /* mask of the decoders found */
static int det_avail;                /* is dft_detect there */

#define DET NDEC                     /* the detector's slot in dec[] */
static struct {
    pid_t pid;
    int in, out;                     /* in: we write IQ (guarded by dec_lock), out: we read JSON */
    char line[4096];
    int len;
    char last[4096];                 /* the last JSON — for new clients */
    int lastlen;
} dec[NDEC + 1];
static pthread_mutex_t dec_lock = PTHREAD_MUTEX_INITIALIZER;
static volatile float afc_now;       /* Hz */

/* settings (main thread) */
static int enabled, dmask = DEC_ALL, dauto = 1;
static uint32_t cur_center, cur_tune;
/* auto mode (main thread) */
static int det_type = -1;            /* detected type (index in dec_names) or -1 = searching */
static int det_prev = -1;            /* what the detector found before, for confirmation */
static int det_mask_run;             /* the --types the detector runs with */
static double det_seen;              /* last line from the decoder of the detected type */
/* offset measured by the detector: starts the AFC for RS41, constant for the others */
static volatile float dec_shift;     /* Hz, for the decoders without AFC */
static volatile float afc_seed;
static volatile int afc_seed_set;

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

int sonde_parse(const char *s, int *autom)
{
    if (!strcmp(s, "auto")) { *autom = 1; return DEC_ALL; }
    if (!strcmp(s, "all")) { *autom = 0; return DEC_ALL; }
    int m = 0;
    for (const char *p = s; *p; ) {
        size_t n = strcspn(p, ",");
        for (int d = 0; d < NDEC; d++)
            if (strlen(dec_short[d]) == n && !strncmp(p, dec_short[d], n)) m |= 1 << d;
        p += n;
        if (*p) p++;
    }
    *autom = __builtin_popcount(m) > 1;
    return m;
}

int sonde_info(char *s, int cap)
{
    int n = snprintf(s, cap, "\"decs\":%d,\"decmask\":%d,\"auto\":%d,\"det\":\"%s\",\"detoff\":%.0f,\"dectypes\":[",
                     dec_avail, dmask, dauto, det_type >= 0 ? dec_short[det_type] : "",
                     det_type >= 0 ? (double)dec_shift : 0.0);
    for (int d = 0; d < NDEC && n < cap; d++)
        n += snprintf(s + n, cap - n, "%s\"%s\"", d ? "," : "", dec_short[d]);
    if (n < cap) n += snprintf(s + n, cap - n, "]");
    return n < cap ? n : cap - 1;
}

const char *sonde_last(int i, int *len)
{
    if (i < 0 || i >= NDEC) return NULL;
    *len = dec[i].lastlen;
    return dec[i].last;
}

float sonde_afc(void) { return afc_now; }
float sonde_offset(void)
{
    int d = det_type;
    if (d >= 0) return dec_afc[d] ? afc_now : dec_shift;
    return !dauto && (dmask & 1) ? afc_now : 0;      /* RS41 chosen by hand */
}

/* ------------------------------------------------------------ IQ to the processes */

/*
 * AFC: the mean frequency from the correlation s[n]*conj(s[n-1]) with a ~0.25 s time constant; the signal
 * is shifted by it (only for the decoders with dec_afc, see above).
 * The level is normalised to RMS ~0.3. Written in chunks <= PIPE_BUF: these are atomic,
 * and with a full pipe the chunk is dropped (the decoder loses a frame, but not the sync of the IQ pairs).
 */
void sonde_feed(const float *iq, int n, uint32_t tune)
{
    static float buf[2 * MAXN], raw[2 * MAXN], sh[2 * MAXN];
    static uint32_t last_tune;
    static double cr = 1, ci = 0, afc;
    static double hr = 1, hi = 0;          /* NCO for the constant offset dec_shift */
    static double acc_r, acc_i, pw = 1e-9;
    static float pr, pi;
    const double k = 1.0 / 16000;

    if (n > MAXN) n = MAXN;
    if (tune != last_tune) { last_tune = tune; afc = 0; acc_r = acc_i = 0; }
    if (afc_seed_set) { afc = afc_seed; acc_r = acc_i = 0; afc_seed_set = 0; }
    float shift = dec_shift;
    if (shift != 0) {                      /* the signal is at shift Hz -> we move it to 0 */
        double wh = -2 * M_PI * shift / CH_FS, hsr = cos(wh), hsi = sin(wh);
        float g0 = 0.3f / sqrtf(pw);
        for (int i = 0; i < n; i++) {
            float xr = iq[2 * i], xi = iq[2 * i + 1];
            sh[2 * i]     = (xr * hr - xi * hi) * g0;
            sh[2 * i + 1] = (xr * hi + xi * hr) * g0;
            double t = hr * hsr - hi * hsi;
            hi = hr * hsi + hi * hsr;
            hr = t;
        }
        double hm = sqrt(hr * hr + hi * hi);
        hr /= hm; hi /= hm;
    }
    double w = -2 * M_PI * afc / CH_FS, sr = cos(w), si = sin(w);
    float g = 0.3f / sqrtf(pw);
    for (int i = 0; i < n; i++) {
        float xr = iq[2 * i], xi = iq[2 * i + 1];
        float s_r = xr * cr - xi * ci, s_i = xr * ci + xi * cr;
        double t = cr * sr - ci * si;
        ci = cr * si + ci * sr;
        cr = t;
        acc_r += (s_r * pr + s_i * pi - acc_r) * k;
        acc_i += (s_i * pr - s_r * pi - acc_i) * k;
        pw += (s_r * s_r + s_i * s_i - pw) * k;
        pr = s_r; pi = s_i;
        buf[2 * i] = s_r * g;
        buf[2 * i + 1] = s_i * g;
        raw[2 * i] = xr * g;
        raw[2 * i + 1] = xi * g;
    }
    double m = sqrt(cr * cr + ci * ci);
    cr /= m; ci /= m;
    if (pw < 1e-12) pw = 1e-12;
    afc += atan2(acc_i, acc_r) * CH_FS / (2 * M_PI) * 0.05 * n / 1024;
    if (afc > 10000) afc = 10000;
    if (afc < -10000) afc = -10000;
    afc_now = afc;

    pthread_mutex_lock(&dec_lock);
    for (int d = 0; d <= DET; d++) {       /* the detector gets the raw channel */
        if (dec[d].in < 0) continue;
        const char *p = (const char *)(d == DET ? raw : dec_afc[d] ? buf : shift != 0 ? sh : raw);
        for (size_t left = n * 8; left; ) {
            size_t c = left > 4096 ? 4096 : left;
            if (write(dec[d].in, p, c) < 0 && errno != EAGAIN) break;
            p += c; left -= c;
        }
    }
    pthread_mutex_unlock(&dec_lock);
}

/* ------------------------------------------------------------ processes */

int sonde_init(const char *dir, const char *argv0)
{
    if (dir && dir[0]) snprintf(dec_dir, sizeof dec_dir, "%s", dir);
    else {                             /* default: rs1729/ next to the executable */
        char exe[900];
        ssize_t k = readlink("/proc/self/exe", exe, sizeof exe - 1);
        if (k <= 0) { snprintf(exe, sizeof exe, "%s", argv0); k = strlen(exe); }
        exe[k] = 0;
        char *sl = strrchr(exe, '/');
        if (sl) *sl = 0; else strcpy(exe, ".");
        snprintf(dec_dir, sizeof dec_dir, "%s/rs1729", exe);
    }
    char p[1200];
    for (int d = 0; d < NDEC; d++) {
        snprintf(p, sizeof p, "%s/%s", dec_dir, dec_names[d]);
        if (access(p, X_OK) == 0) dec_avail |= 1 << d;
    }
    snprintf(p, sizeof p, "%s/dft_detect", dec_dir);
    det_avail = access(p, X_OK) == 0;
    for (int d = 0; d <= DET; d++) dec[d].in = dec[d].out = -1;
    fprintf(stderr, "sonde decoders: %d of %d in %s, detector: %s\n",
            __builtin_popcount(dec_avail), NDEC, dec_dir, det_avail ? "yes" : "no");
    return __builtin_popcount(dec_avail);
}

static const char *slot_name(int d) { return d == DET ? "dft_detect" : dec_names[d]; }

/* starts dec_dir/<slot name> with the arguments av in slot d: stdin = IQ, stdout = lines */
static void spawn(int d, char *const av[])
{
    char p[1200];
    int pin[2], pout[2];
    snprintf(p, sizeof p, "%s/%s", dec_dir, slot_name(d));
    if (access(p, X_OK)) return;
    if (pipe2(pin, O_CLOEXEC) < 0) return;
    if (pipe2(pout, O_CLOEXEC) < 0) { close(pin[0]); close(pin[1]); return; }
    pid_t pid = fork();
    if (pid == 0) {
        dup2(pin[0], 0);
        dup2(pout[1], 1);
        int nul = open("/dev/null", O_WRONLY);
        if (nul >= 0) dup2(nul, 2);
        close_range(3, ~0U, 0);   /* sockets, USB etc. must not stay open in the child */
        /* lower priority: on a slow CPU (e.g. Orange Pi) sondeshow must keep up with
           reading USB, or it loses samples and decodes nothing; the decoder just drops data */
        if (nice(10) < 0) { /* does not matter */ }
        execv(p, av);
        _exit(127);
    }
    close(pin[0]); close(pout[1]);
    if (pid < 0) { close(pin[1]); close(pout[0]); return; }
    fcntl(pin[1], F_SETPIPE_SZ, 1 << 20);
    fcntl(pin[1], F_SETFL, O_NONBLOCK);
    fcntl(pout[0], F_SETFL, O_NONBLOCK);
    dec[d].pid = pid;
    dec[d].out = pout[0];
    dec[d].len = 0;
    pthread_mutex_lock(&dec_lock);
    dec[d].in = pin[1];
    pthread_mutex_unlock(&dec_lock);
}

static void dec_kill(int d)
{
    pthread_mutex_lock(&dec_lock);
    if (dec[d].in >= 0) close(dec[d].in);
    dec[d].in = -1;
    pthread_mutex_unlock(&dec_lock);
    if (dec[d].out >= 0) close(dec[d].out);
    dec[d].out = -1;
    if (dec[d].pid > 0) {
        kill(dec[d].pid, SIGKILL);       /* a frozen process too; the decoders have nothing to clean up */
        waitpid(dec[d].pid, NULL, 0);
    }
    dec[d].pid = 0;
}

/* starts the decoders from the mask that are not running yet, and stops the rest */
static void dec_start(int mask)
{
    for (int d = 0; d < NDEC; d++) {
        if (!(mask & (1 << d))) { if (dec[d].pid > 0) dec_kill(d); continue; }
        if (dec[d].pid > 0) continue;
        char *av[12];
        int a = 0;
        av[a++] = (char *)dec_names[d];
        av[a++] = "--IQ"; av[a++] = "0.0"; av[a++] = "--lpIQ"; av[a++] = "--json";
        for (int k = 0; k < 3; k++)
            if (dec_args[d][k]) av[a++] = (char *)dec_args[d][k];
        av[a++] = "-"; av[a++] = "64000"; av[a++] = "32"; av[a] = NULL;
        spawn(d, av);
    }
}

/* the detector, limited to the types in the mask (restarted if the mask changes) */
static void det_start(int mask)
{
    if (dec[DET].pid > 0 && det_mask_run == mask) return;
    if (dec[DET].pid > 0) dec_kill(DET);
    char types[200] = "";
    for (int d = 0; d < NDEC; d++)
        if (mask & dec_avail & (1 << d)) {
            if (types[0]) strcat(types, ",");
            strcat(types, dec_dft[d]);
        }
    if (!types[0]) return;
    /* --dc: the offset of a cheap dongle (a few kHz) gets in the way of detection otherwise */
    char *av[] = { "dft_detect", "-c", "--IQ", "0.0", "--dc", "--types", types,
                   "-", "64000", "32", NULL };
    spawn(DET, av);
    det_mask_run = mask;
    det_prev = -1;
}

static void dec_stop(void)
{
    for (int d = 0; d <= DET; d++) dec_kill(d);
}

/* ------------------------------------------------------------ control */

/* which processes must run according to the settings and the state of auto mode */
static void sonde_apply(void)
{
    int autom = dauto && det_avail;

    if (!enabled) { dec_stop(); det_type = -1; dec_shift = 0; return; }
    if (!autom) {
        det_type = -1;
        dec_shift = 0;
        dec_kill(DET);
        dec_start(dmask);
        return;
    }
    if (det_type >= 0) {
        dec_kill(DET);
        dec_start(1 << det_type);
    } else {
        dec_start(0);
        dec_shift = 0;
        det_start(dmask);
    }
}

void sonde_config(int en, int mask, int autom, uint32_t center, uint32_t tune)
{
    /* another frequency or other types -> auto mode searches again */
    int retuned = center != cur_center || tune != cur_tune;
    int research = retuned;
    /* another frequency: the running decoders still hold a few seconds of the old signal, and a
       frame from it would get the new frequency (and could be another sonde) -> start them anew.
       In auto mode sonde_apply() stops them anyway; with fixed types they would keep running. */
    if (retuned) dec_stop();
    if (mask) {
        research |= mask != dmask || autom != dauto;
        dmask = mask;
        dauto = autom;
    }
    enabled = en && dec_avail;
    cur_center = center;
    cur_tune = tune;
    if (research) det_type = -1;
    sonde_apply();
}

/* back to searching (signal lost) */
static void det_reset(void)
{
    if (det_type < 0) return;
    det_type = -1;
    sonde_apply();
    sonde_out_info();
}

/* line from dft_detect: "<TYPE>: <correlation> , <offset>Hz" (the offset is with --IQ) */
static void det_line(const char *s)
{
    char type[32];
    float score = 0, df = 0;
    if (det_type >= 0 || sscanf(s, "%31[^:]: %f , %fHz", type, &score, &df) < 2) return;
    int d = -1;
    for (int k = 0; k < NDEC && d < 0; k++) {
        const char *p = dec_dft[k];          /* comma-separated list */
        size_t n = strlen(type);
        for (const char *q = p; *q; ) {
            size_t m = strcspn(q, ",");
            if (m == n && !strncmp(q, type, n)) { d = k; break; }
            q += m; if (*q) q++;
        }
        if (k == 2 && !strncmp(type, "DFM", 3)) d = k;   /* DFM9 / DFM6 */
    }
    if (d < 0 || !(dec_avail & (1 << d))) return;
    /* a sure match at once, a weaker one only if it repeats */
    if (fabsf(score) < 0.85f && det_prev != d) { det_prev = d; return; }
    fprintf(stderr, "detected type %s (%.2f, %+.0f Hz)\n", dec_short[d], score, df);
    det_type = d;
    det_seen = now_s();
    if (dec_afc[d]) { dec_shift = 0; afc_seed = df; afc_seed_set = 1; }
    else dec_shift = df;
    sonde_apply();
    sonde_out_info();
}

/* once a second: signal lost in auto mode; restart of stopped processes */
void sonde_tick(void)
{
    static double last;
    double t = now_s();
    if (t - last < 1) return;
    last = t;
    if (!enabled) return;
    if (det_type >= 0 && t - det_seen > 30) {
        fprintf(stderr, "no frames from %s for 30 s — searching again\n", dec_names[det_type]);
        det_reset();
    } else sonde_apply();
}

/* ------------------------------------------------------------ process output */

/* JSON from the decoder -> all clients, with frequency, AFC, receive time and (if there is a
   position) azimuth and elevation from the station added — for the horizon picture */
static void dec_line(int d, const char *s)
{
    if (d == DET) { det_line(s); return; }
    if (d == det_type && s[0]) det_seen = now_s();   /* any line (text too) = the signal is here */
    if (s[0] != '{') return;           /* the decoders write plain text too */
    float off = dec_afc[d] ? afc_now : d == det_type ? dec_shift : 0.0f;
    char sky[48] = "", sn[24] = "";
    float snr = sonde_out_snr();
    if (snr > -100) snprintf(sn, sizeof sn, "\"snr\":%.1f,", snr);
    double az, el;
    if (sonde_out_sky(s, &az, &el)) snprintf(sky, sizeof sky, "\"az\":%.1f,\"el\":%.2f,", az, el);
    int n = snprintf(dec[d].last, sizeof dec[d].last, "{\"rx_freq\":%u,\"afc\":%.0f,\"rx_time\":%ld,%s%s%s",
                     cur_tune, off, (long)time(NULL), sn, sky, s + 1);
    if (n <= 0 || n >= (int)sizeof dec[d].last) { dec[d].lastlen = 0; return; }
    dec[d].lastlen = n;
    sonde_out_json(dec[d].last, n);
}

static void dec_read(int d)
{
    for (;;) {
        if (dec[d].out < 0) return;                /* stopped in the meantime (auto mode) */
        ssize_t r = read(dec[d].out, dec[d].line + dec[d].len, sizeof dec[d].line - 1 - dec[d].len);
        if (r < 0 && errno == EINTR) continue;
        if (r < 0) return;                         /* EAGAIN */
        if (r == 0) {                              /* the process has stopped */
            fprintf(stderr, "%s stopped\n", slot_name(d));
            dec_kill(d);
            return;
        }
        dec[d].len += r;
        dec[d].line[dec[d].len] = 0;
        char *s = dec[d].line, *nl;
        while ((nl = strchr(s, '\n'))) {
            *nl = 0;
            dec_line(d, s);
            s = nl + 1;
        }
        dec[d].len -= s - dec[d].line;
        memmove(dec[d].line, s, dec[d].len);
        if (dec[d].len >= (int)sizeof dec[d].line - 1) dec[d].len = 0;   /* line too long */
    }
}

int sonde_pollfds(struct pollfd *p, int max)
{
    int n = 0;
    for (int d = 0; d <= DET && n < max; d++)
        if (dec[d].out >= 0) p[n++] = (struct pollfd){ .fd = dec[d].out, .events = POLLIN };
    return n;
}

void sonde_poll(const struct pollfd *p, int n)
{
    for (int k = 0; k < n; k++) {
        if (!p[k].revents) continue;
        for (int d = 0; d <= DET; d++)     /* the slot may already be stopped by a previous line */
            if (dec[d].out == p[k].fd) { dec_read(d); break; }
    }
}
