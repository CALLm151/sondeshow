/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * sondeshow.c — RTL-SDR -> HTTP: waterfall + demodulated audio to the browser.
 *
 * Build (the linker embeds index.html):
 *   gcc -O2 -o sondeshow sondeshow.c -Wl,--format=binary -Wl,index.html \
 *       -Wl,--format=default -Wl,-z,noexecstack -lrtlsdr -lpthread -lm
 *
 * Protocol:
 *   GET /        -> index.html
 *   GET /stream  -> endless binary stream of packets:
 *                   [type:1][0:1][length:2 LE][data]
 *                   type 1 = waterfall row (FFTN bytes, dB = b/2 - 127.5)
 *                   type 2 = mono audio, 8-bit mu-law
 *                   type 3 = JSON with the state
 *                   type 4 = [level: dB = b/2 - 127.5][flags: 1 = stereo, 2 = squelch open]
 *                           [AFC of the sonde decoders, Hz: int16 LE]
 *                           [signal-to-noise ratio in the channel, 0.1 dB: int16 LE; -32768 = not known]
 *                   type 5 = stereo audio, mu-law, L R L R ...
 *                   type 6 = JSON line from a sonde decoder (rs1729), with rx_freq, afc, rx_time, snr added
 *                           and az, el (azimuth and elevation from the station, if there is a position)
 *   GET /bookmarks -> JSON [[Hz,"mode" or "","text"],...] from bookmark = ... in the settings
 *   GET /horizon -> JSON {"pos":0|1 (is there a position),"k":..,"near":..,"far":..,"margin":..,"t":[360 angles]|null,"b":[..]|null}
 *   GET /ctl?c=<Hz>&t=<Hz>&m=wfm|nfm|am|usb|lsb&g=<dB>|auto&b=<Hz>&a=8000|16000|32000&q=<dB>&s=0|1&d=0|1&T=<types>&A=0|1
 *                   c = centre frequency, t = demodulated frequency, b = bandwidth,
 *                   a = audio sample rate, q = squelch threshold (-130 = off), s = stereo,
 *                   d = sonde decoding (turns NFM on; another mode turns it off),
 *                   T = sonde decoders: auto, all or rs41,m10,dfm,... (see -T),
 *                   A = sending audio (type 2/5); shared by all, also turned off when
 *                       no clients are connected — audio is sent only while someone listens
 *
 * Demodulation is shared: all clients hear the same thing.
 * Audio is 8, 16 or 32 kHz — whole divisors of 64 kHz, no fractional resampling.
 *
 * Sondes: the decoders from rs1729/ run as child processes (all at once) and get the 64 kHz
 * channel through a pipe as IQ float32, before the NFM filter, with AFC and normalised level.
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
#include <poll.h>
#include <time.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <rtl-sdr.h>
#include "sonde.h"
#include "upload.h"
#include "scan.h"
#include "rot.h"
#include "aprs.h"
#include "version.h"

#define FFTN      1024
#define IF_FS     256000             /* intermediate sample rate */
#define CH_FS     64000              /* channel / demodulator (except WFM) */
_Static_assert(CH_FS == SONDE_FS, "the sonde channel is CH_FS");
#define BUFLEN    (16384 * 4)        /* bytes per rtl-sdr block = 32768 IQ samples */
#define MAXN      (BUFLEN / 2)
#define MAXCL     16
#define INFOCAP   16384
#define OUTCAP    (256 * 1024)       /* output buffer per client; packets are dropped on overflow */

enum { PKT_WF = 1, PKT_AUDIO = 2, PKT_INFO = 3, PKT_LEVEL = 4, PKT_AUDIO_ST = 5, PKT_SONDE = 6 };
enum { M_WFM, M_NFM, M_AM, M_USB, M_LSB, M_COUNT };
static const char *mode_names[M_COUNT] = { "wfm", "nfm", "am", "usb", "lsb" };

/* bookmarks from the settings (see add_bookmark), JSON without the closing ] */
#define BMCAP 32768
static char bm_json[BMCAP] = "[";
static int bm_len = 1, bm_n;
static const int bw_min[M_COUNT] = { 50000, 1000, 1000, 500, 500 };
static const int bw_max[M_COUNT] = { 220000, 50000, 50000, 6000, 6000 };

extern const char _binary_index_html_start[], _binary_index_html_end[];

typedef struct { float r, i; } cf;

/* ------------------------------------------------------------ state */

static rtlsdr_dev_t *dev;
static int fs = 2048000;
static int wf_fps = 15;
static char gains_json[512] = "[]";

static pthread_mutex_t ctl_lock = PTHREAD_MUTEX_INITIALIZER;
static struct {
    uint32_t center, tune;
    int mode, gain, arate, stereo, sonde;
    int audio;               /* 1 = send audio (some client has turned it on) */
    int gen;                 /* incremented on a change that needs new filters */
    float sq;                /* squelch threshold in dB; <= -130 = off */
    int bw[M_COUNT];         /* bandwidth for every mode */
} ctl = {
    .center = 100000000, .tune = 100000000, .mode = M_WFM, .gain = -1,
    .arate = 16000, .stereo = 1, .sq = -130,
    .bw = { 200000, 12000, 9000, 2700, 2700 },
};

typedef struct {
    int fd, stream;
    char req[2048];
    int reqlen;
    uint8_t *out;
    int outlen;
} conn_t;

static conn_t conns[MAXCL];
static pthread_mutex_t cl_lock = PTHREAD_MUTEX_INITIALIZER;
static int wake_pipe[2];
static int sonde_n;                  /* how many sonde decoders there are */

/* ------------------------------------------------------------ sending */

/* called with cl_lock held */
static void push(conn_t *c, int type, const void *d, int len)
{
    if (c->fd < 0 || !c->stream || c->outlen + 4 + len > OUTCAP)
        return;
    uint8_t *o = c->out + c->outlen;
    o[0] = type; o[1] = 0; o[2] = len & 255; o[3] = len >> 8;
    memcpy(o + 4, d, len);
    c->outlen += 4 + len;
}

static void broadcast(int type, const void *d, int len)
{
    pthread_mutex_lock(&cl_lock);
    for (int i = 0; i < MAXCL; i++)
        push(&conns[i], type, d, len);
    pthread_mutex_unlock(&cl_lock);
    char b = 1;
    if (write(wake_pipe[1], &b, 1) < 0) { /* full pipe — does not matter */ }
}

static int make_info(char *s, int cap)
{
    pthread_mutex_lock(&ctl_lock);
    int n = snprintf(s, cap,
        "{\"center\":%u,\"tune\":%u,\"rate\":%d,\"mode\":\"%s\",\"gain\":%.1f,"
        "\"gains\":%s,\"fft\":%d,\"arate\":%d,\"bw\":%d,\"bwmin\":%d,\"bwmax\":%d,"
        "\"sq\":%.0f,\"stereo\":%d,\"sonde\":%d,\"audio\":%d,\"ver\":\"" SONDESHOW_VERSION "\",",
        ctl.center, ctl.tune, fs, mode_names[ctl.mode],
        ctl.gain < 0 ? -1.0 : ctl.gain / 10.0, gains_json, FFTN, ctl.arate,
        ctl.bw[ctl.mode], bw_min[ctl.mode], bw_max[ctl.mode], ctl.sq, ctl.stereo,
        ctl.sonde, ctl.audio);
    pthread_mutex_unlock(&ctl_lock);
    if (n < cap) n += sonde_info(s + n, cap - n);
    if (n < cap) n += snprintf(s + n, cap - n, ",");
    if (n < cap) n += scan_info(s + n, cap - n);
    if (n < cap) n += snprintf(s + n, cap - n, ",");
    if (n < cap) n += rot_info(s + n, cap - n);
    if (n < cap) n += snprintf(s + n, cap - n, ",");
    if (n < cap) n += aprs_info(s + n, cap - n);
    if (n < cap) n += snprintf(s + n, cap - n, "}");
    return n < cap ? n : cap - 1;
}

static void send_info(void)
{
    char info[INFOCAP];
    int n = make_info(info, sizeof info);
    broadcast(PKT_INFO, info, n);
}

/* for sonde.c */
void sonde_out_json(const char *s, int n) { broadcast(PKT_SONDE, s, n); upload_add(s); scan_frame(s); rot_frame(s); }
void sonde_out_info(void) { send_info(); }
int sonde_out_sky(const char *s, double *az, double *el) { return scan_sky(s, az, el); }

/* ------------------------------------------------------------ FFT */

static cf fft_tw[FFTN / 2];
static int fft_rev[FFTN];
static float fft_win[FFTN];

static void fft_init(void)
{
    int bits = 0;
    while ((1 << bits) < FFTN) bits++;
    for (int i = 0; i < FFTN; i++) {
        int r = 0;
        for (int b = 0; b < bits; b++)
            if (i & (1 << b)) r |= 1 << (bits - 1 - b);
        fft_rev[i] = r;
        fft_win[i] = 0.5f - 0.5f * cosf(2 * M_PI * i / FFTN);   /* Hann */
    }
    for (int i = 0; i < FFTN / 2; i++) {
        fft_tw[i].r = cos(-2 * M_PI * i / FFTN);
        fft_tw[i].i = sin(-2 * M_PI * i / FFTN);
    }
}

static void fft(cf *x)
{
    for (int i = 0; i < FFTN; i++) {
        int j = fft_rev[i];
        if (j > i) { cf t = x[i]; x[i] = x[j]; x[j] = t; }
    }
    for (int len = 2; len <= FFTN; len <<= 1) {
        int half = len / 2, step = FFTN / len;
        for (int i = 0; i < FFTN; i += len)
            for (int k = 0; k < half; k++) {
                cf w = fft_tw[k * step], a = x[i + k], b = x[i + k + half];
                cf t = { b.r * w.r - b.i * w.i, b.r * w.i + b.i * w.r };
                x[i + k]        = (cf){ a.r + t.r, a.i + t.i };
                x[i + k + half] = (cf){ a.r - t.r, a.i - t.i };
            }
    }
}

/* averaged spectrum in dB (for scanning: is there a signal on a given frequency); written in the
   rtl-sdr thread, read in the main one — the floats may be mixed from two rows, it does not matter */
static float spec[FFTN];
static volatile uint32_t spec_center;
static volatile int spec_n;               /* rows since the last centre change */
static float lin[FFTN];                   /* the same as power (not dB), averaged over ~0.5 s: for channel_snr */

static void waterfall(const cf *iq, int n, uint32_t center)
{
    static long acc;
    static cf buf[FFTN];
    static float pw[FFTN];
    uint8_t line[FFTN];

    acc += n;
    if (acc < fs / wf_fps) return;
    acc -= fs / wf_fps;

    int avg = n / FFTN;
    if (avg > 8) avg = 8;
    if (avg < 1) return;

    memset(pw, 0, sizeof pw);
    for (int a = 0; a < avg; a++) {
        const cf *s = iq + a * FFTN;
        for (int i = 0; i < FFTN; i++)
            buf[i] = (cf){ s[i].r * fft_win[i], s[i].i * fft_win[i] };
        fft(buf);
        for (int i = 0; i < FFTN; i++)
            pw[i] += buf[i].r * buf[i].r + buf[i].i * buf[i].i;
    }
    /* full-scale tone -> 0 dB */
    float norm = 1.0f / (avg * (FFTN / 2.0f) * (FFTN / 2.0f));
    float ka = 1 - expf(-1.0f / (0.5f * wf_fps));
    for (int i = 0; i < FFTN; i++) {
        float db = 10 * log10f(pw[(i + FFTN / 2) % FFTN] * norm + 1e-20f);
        int v = (int)((db + 127.5f) * 2);
        line[i] = v < 0 ? 0 : v > 255 ? 255 : v;
        spec[i] = center != spec_center ? db : spec[i] + (db - spec[i]) * 0.3f;
        float p = pw[(i + FFTN / 2) % FFTN] * norm;
        lin[i] = center != spec_center ? p : lin[i] + (p - lin[i]) * ka;
    }
    if (center != spec_center) { spec_center = center; spec_n = 0; }
    spec_n++;
    broadcast(PKT_WF, line, FFTN);
}

static int fcmp(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return x < y ? -1 : x > y;
}

/* signal-to-noise ratio in a channel bw Hz wide, whose middle is off Hz from the centre frequency, for any
   kind of signal. The power in the band is added up (partial bins at its ends too); the noise per bin comes
   from the spectrum on both sides. The noise inside the band is subtracted: SNR = P / (N * bins) - 1.
   rtl-sdr thread. dB, not below SNR_FLOOR; SNR_NONE = not known yet */
#define SNR_FLOOR -5.0f              /* under this the result is only the fluctuation of the noise */
#define SNR_NONE  -1000.0f
static volatile float snr_now = SNR_NONE;

static float channel_snr(double off, double bw)
{
    if (spec_n < 5) return SNR_NONE;
    float nz[FFTN];
    double binw = (double)fs / FFTN, mid = off / binw + FFTN / 2, half = bw / 2 / binw;
    double guard = half + 4000 / binw + 2, far = half + (bw > 100000 ? bw : 100000) / binw;
    double p = 0, bins = 0;
    int nn = 0;
    for (int k = 0; k < FFTN; k++) {
        double d = fabs(k - mid), in = half + 0.5 - d;      /* how much of bin k is in the band */
        double lim = 2 * half < 1 ? 2 * half : 1;
        if (in > lim) in = lim;
        if (in > 0) { p += in * lin[k]; bins += in; }
        if (d > guard && d <= far && k >= FFTN / 20 && k < FFTN - FFTN / 20 && k != FFTN / 2) nz[nn++] = lin[k];
    }
    if (nn < 10 || bins <= 0) return SNR_NONE;
    qsort(nz, nn, sizeof nz[0], fcmp);
    /* the median; for a wide channel the quarter point, as there are often other stations beside it */
    float n = nz[bw > 100000 ? nn / 4 : nn / 2];
    if (n <= 0) return SNR_NONE;
    double r = p / (n * bins) - 1;
    float db = r > 0 ? 10 * log10(r) : SNR_FLOOR;
    return db > SNR_FLOOR ? db : SNR_FLOOR;
}

float sonde_out_snr(void) { return snr_now; }

/* ------------------------------------------------------------ FIR decimation */

typedef struct {
    int n, dec, pos, ph;
    float *h;
    cf *z;           /* 2*n, every sample is stored twice -> no modulo in the loop */
} fir_t;

/* fc is the normalised cutoff frequency (Hz / fs) */
static void fir_init(fir_t *f, int n, int dec, double fc)
{
    free(f->h); free(f->z);
    f->n = n; f->dec = dec; f->pos = 0; f->ph = 0;
    f->h = malloc(n * sizeof(float));
    f->z = calloc(2 * n, sizeof(cf));
    double sum = 0;
    for (int k = 0; k < n; k++) {
        double x = k - (n - 1) / 2.0;
        double s = x == 0 ? 2 * fc : sin(2 * M_PI * fc * x) / (M_PI * x);
        double w = 0.54 - 0.46 * cos(2 * M_PI * k / (n - 1));   /* Hamming */
        f->h[k] = s * w;
        sum += f->h[k];
    }
    for (int k = 0; k < n; k++) f->h[k] /= sum;
}

static int fir_run(fir_t *f, const cf *in, int nin, cf *out)
{
    int no = 0;
    for (int i = 0; i < nin; i++) {
        f->z[f->pos] = f->z[f->pos + f->n] = in[i];
        if (++f->pos == f->n) f->pos = 0;
        if (++f->ph == f->dec) {
            f->ph = 0;
            const cf *z = f->z + f->pos;
            float r = 0, im = 0;
            for (int k = 0; k < f->n; k++) {
                r  += f->h[k] * z[k].r;
                im += f->h[k] * z[k].i;
            }
            out[no++] = (cf){ r, im };
        }
    }
    return no;
}

/* ------------------------------------------------------------ demodulation */

/*
 * WFM:   fs --f1--> 256 kHz -> FM detector -> stereo decoder (MPX)
 *          --f2--> 64 kHz (M and S together: M in .r, S in .i) -> de-emphasis --f4--> audio
 * other: fs --f1--> 256 kHz --f2--> 64 kHz --f3 (channel filter, width b)-->
 *          detector at 64 kHz --f4--> audio
 */
static fir_t f1, f2, f3, f4;
static int cur_gen = -1;
static double nco_r = 1, nco_i = 0;
static cf prev, deem;
static float dc, env, ssb_r = 1, ssb_i = 0, sq_gain;
static int sq_open;

/* PLL for the 19 kHz pilot tone */
#define PLL_W0   (2 * M_PI * 19000 / IF_FS)
#define PLL_WMAX (2 * M_PI * 20 / IF_FS)
#define PLL_LP   0.0037f                  /* ~150 Hz low-pass of the phase detector */
#define PLL_G    3.5e-4f                  /* loop bandwidth ~10 Hz */
#define PLL_B    6e-8f
static struct { float ph, w, I, Q; int cnt, on; } pll;

static void dsp_setup(int mode, int bw, int arate)
{
    int d1 = fs / IF_FS;
    if (mode == M_WFM) {
        fir_init(&f1, 16 * d1, d1, bw / 2.0 / fs);
        fir_init(&f2, 64, 4, 16000.0 / IF_FS);
    } else {
        fir_init(&f1, 16 * d1, d1, 90000.0 / fs);
        fir_init(&f2, 64, 4, 26000.0 / IF_FS);
        fir_init(&f3, 255, 1, bw / 2.0 / CH_FS);
    }
    /* audio filter: up to 15 kHz for WFM, otherwise by the bandwidth */
    double ac = mode == M_WFM ? 15000 : mode >= M_USB ? 100 + bw : bw / 2.0;
    if (ac > 0.45 * arate) ac = 0.45 * arate;
    fir_init(&f4, 127, CH_FS / arate, ac / CH_FS);

    prev = deem = (cf){ 0, 0 };
    dc = 0;
    env = 0.01f;
    ssb_r = 1; ssb_i = 0;
    pll.ph = 0; pll.w = PLL_W0; pll.I = pll.Q = 0; pll.cnt = pll.on = 0;
}

static float fm_detect(cf s)
{
    float d = atan2f(s.i * prev.r - s.r * prev.i, s.r * prev.r + s.i * prev.i);
    prev = s;
    return d;
}

/* returns the demodulated difference signal S = (L-R)/2 */
static float pll_step(float x)
{
    float c = cosf(pll.ph), s = sinf(pll.ph);
    pll.I += PLL_LP * (x * c - pll.I);
    pll.Q += PLL_LP * (-x * s - pll.Q);
    float e = atan2f(pll.Q, pll.I);
    pll.w += PLL_B * e;
    if (pll.w > PLL_W0 + PLL_WMAX) pll.w = PLL_W0 + PLL_WMAX;
    if (pll.w < PLL_W0 - PLL_WMAX) pll.w = PLL_W0 - PLL_WMAX;
    pll.ph += pll.w + PLL_G * e;
    if (pll.ph > M_PI) pll.ph -= 2 * M_PI;
    /* the pilot is sin(t), the subcarrier is sin(2t); the PLL is locked to cos(ph) = sin(t),
       so sin(2t) = -sin(2ph) = -2 sin(ph) cos(ph) with the phase of the current sample */
    return -4 * x * s * c;
}

static void pll_lock_update(void)
{
    int good = pll.I > 0.01f && pll.I > 4 * fabsf(pll.Q);
    pll.cnt += good ? 1 : -1;
    if (pll.cnt < 0) pll.cnt = 0;
    if (pll.cnt > 30) pll.cnt = 30;
    if (pll.cnt >= 20) pll.on = 1;
    else if (pll.cnt < 10) pll.on = 0;
}

static float agc(float v, float decay)
{
    float a = fabsf(v);
    env = a > env ? a : env * decay;
    return v * 0.5f / (env > 3e-4f ? env : 3e-4f);
}

static uint8_t mulaw(float x)
{
    int s = (int)(x * 32767), sign = 0;
    if (s < 0) { s = -s; sign = 0x80; }
    if (s > 32635) s = 32635;
    s += 0x84;
    int exp = 7;
    for (int m = 0x4000; !(s & m) && exp > 0; m >>= 1) exp--;
    int mant = (s >> (exp + 3)) & 0x0f;
    return ~(sign | (exp << 4) | mant);
}

static void rtl_cb(unsigned char *b, uint32_t len, void *ctx)
{
    static cf iq[MAXN], t1[MAXN], t2[MAXN];
    static float lut[256];
    static uint8_t abuf[2 * MAXN];
    (void)ctx;

    if (lut[0] == 0)
        for (int i = 0; i < 256; i++) lut[i] = (i - 127.5f) / 127.5f;

    int n = len / 2;
    if (n > MAXN) n = MAXN;

    pthread_mutex_lock(&ctl_lock);
    uint32_t center = ctl.center, tune = ctl.tune;
    int mode = ctl.mode, bw = ctl.bw[ctl.mode], arate = ctl.arate, want_st = ctl.stereo, gen = ctl.gen;
    int sonde = ctl.sonde, audio = ctl.audio;
    float sq = ctl.sq;
    pthread_mutex_unlock(&ctl_lock);
    if (gen != cur_gen) { dsp_setup(mode, bw, arate); cur_gen = gen; }

    for (int i = 0; i < n; i++)
        iq[i] = (cf){ lut[b[2 * i]], lut[b[2 * i + 1]] };

    waterfall(iq, n, center);

    /* mixing: the chosen frequency -> 0 Hz (for SSB the centre of the band) */
    double off = (double)tune - center, ssb_off = 100 + bw / 2.0;
    if (mode == M_USB) off += ssb_off;
    if (mode == M_LSB) off -= ssb_off;
    float snr = center == spec_center ? channel_snr(off + (sonde ? sonde_offset() : 0), bw) : SNR_NONE;
    snr_now = snr;
    double w = -2 * M_PI * off / fs, sr = cos(w), si = sin(w);
    double cr = nco_r, ci = nco_i;
    for (int i = 0; i < n; i++) {
        float x = iq[i].r, y = iq[i].i;
        t1[i] = (cf){ x * cr - y * ci, x * ci + y * cr };
        double t = cr * sr - ci * si;
        ci = cr * si + ci * sr;
        cr = t;
    }
    double m = sqrt(cr * cr + ci * ci);
    nco_r = cr / m; nco_i = ci / m;

    int m1 = fir_run(&f1, t1, n, t2);      /* t2: 256 kHz complex */
    int na, npw, st = 0;
    double pw = 0;
    float gain_out;

    if (mode == M_WFM) {
        const float k = IF_FS / (2 * M_PI * 75000);        /* deviation 75 kHz -> 1.0 */
        npw = m1;
        for (int i = 0; i < m1; i++) {
            pw += t2[i].r * t2[i].r + t2[i].i * t2[i].i;
            float x = fm_detect(t2[i]) * k;
            t1[i] = (cf){ x, pll_step(x) };                /* M and S in one complex number */
        }
        pll_lock_update();
        st = want_st && pll.on;
        int m2 = fir_run(&f2, t1, m1, t2);
        const float a = expf(-1.0f / (CH_FS * 50e-6f));     /* de-emphasis 50 us */
        for (int i = 0; i < m2; i++) {
            deem.r = deem.r * a + (1 - a) * t2[i].r;
            deem.i = deem.i * a + (1 - a) * t2[i].i;
            t2[i] = deem;
        }
        na = fir_run(&f4, t2, m2, t1);
        gain_out = 0.8f;
    } else {
        int m2 = fir_run(&f2, t2, m1, t1);
        if (sonde && mode == M_NFM) sonde_feed(&t1[0].r, m2, tune);
        npw = fir_run(&f3, t1, m2, t2);    /* t2: 64 kHz, filtered channel */
        float ws = (mode == M_USB ? 1 : -1) * 2 * M_PI * ssb_off / CH_FS;
        float wr = cosf(ws), wi = sinf(ws);
        for (int i = 0; i < npw; i++) {
            cf s = t2[i];
            float v;
            pw += s.r * s.r + s.i * s.i;
            if (mode == M_NFM) {
                v = fm_detect(s) * (CH_FS / (2 * M_PI * 5000)) * 0.7f;
            } else if (mode == M_AM) {
                float mag = sqrtf(s.r * s.r + s.i * s.i);
                dc += (mag - dc) * 0.0003f;
                v = mag - dc;
            } else {               /* USB / LSB: shifting back by the offset, real part */
                v = s.r * ssb_r - s.i * ssb_i;
                float t = ssb_r * wr - ssb_i * wi;
                ssb_i = ssb_r * wi + ssb_i * wr;
                ssb_r = t;
            }
            t1[i] = (cf){ v, 0 };
        }
        float mm = sqrtf(ssb_r * ssb_r + ssb_i * ssb_i);
        ssb_r /= mm; ssb_i /= mm;
        na = fir_run(&f4, t1, npw, t2);
        float decay = expf(-1.0f / (0.5f * arate));
        for (int i = 0; i < na; i++)
            t1[i].r = mode == M_NFM ? t2[i].r : agc(t2[i].r, decay);
        gain_out = 1.0f;
    }

    /* squelch by the power in the channel, 3 dB hysteresis */
    float lvl = 10 * log10f(pw / (npw ? npw : 1) + 1e-20f);
    sq_open = sq <= -130 || lvl > sq - (sq_open ? 3 : 0);
    float target = sq_open ? gain_out : 0, kr = 1 - expf(-1.0f / (0.005f * arate));

    if (st) {
        for (int i = 0; i < na; i++) {
            sq_gain += (target - sq_gain) * kr;
            float M = t1[i].r * sq_gain, S = t1[i].i * sq_gain;
            abuf[2 * i]     = mulaw(M + S);
            abuf[2 * i + 1] = mulaw(M - S);
        }
        if (na > 0 && audio) broadcast(PKT_AUDIO_ST, abuf, 2 * na);
    } else {
        for (int i = 0; i < na; i++) {
            sq_gain += (target - sq_gain) * kr;
            abuf[i] = mulaw(t1[i].r * sq_gain);
        }
        if (na > 0 && audio) broadcast(PKT_AUDIO, abuf, na);
    }

    int lv = (int)((lvl + 127.5f) * 2);
    int16_t af = sonde ? (int16_t)lrintf(sonde_afc()) : 0;
    int16_t sn = snr <= SNR_NONE ? -32768 : (int16_t)lrintf(snr * 10);
    uint8_t lp[6] = { lv < 0 ? 0 : lv > 255 ? 255 : lv, (st ? 1 : 0) | (sq_open ? 2 : 0),
                      (uint16_t)af & 255, (uint16_t)af >> 8, (uint16_t)sn & 255, (uint16_t)sn >> 8 };
    broadcast(PKT_LEVEL, lp, 6);
}

static void *reader(void *arg)
{
    (void)arg;
    rtlsdr_reset_buffer(dev);
    rtlsdr_read_async(dev, rtl_cb, NULL, 0, BUFLEN);
    fprintf(stderr, "rtl-sdr: reading stopped\n");
    exit(1);
}

/* ------------------------------------------------------------ control */

static int num(const char *v, double *d);

/* user = request from the web interface (a manual frequency/mode change stops scanning) */
static void apply_ctl(char *q, int user)
{
    uint32_t c = 0, t = 0;
    double raz = 0;
    int have_raz = 0, ra = -1, sc = -1, m = -1, g = -2, bw = -1, ar = -1, st = -1, sd = -1, au = -1, tm = 0, ta = 0, have_c = 0, have_t = 0, have_q = 0;
    float sq = 0;

    for (char *tok = strtok(q, "&"); tok; tok = strtok(NULL, "&")) {
        char *v = strchr(tok, '=');
        if (!v) continue;
        *v++ = 0;
        if (!strcmp(tok, "c")) { c = strtoul(v, NULL, 10); have_c = 1; }
        else if (!strcmp(tok, "t")) { t = strtoul(v, NULL, 10); have_t = 1; }
        else if (!strcmp(tok, "m")) {
            for (int i = 0; i < M_COUNT; i++)
                if (!strcmp(v, mode_names[i])) m = i;
        }
        else if (!strcmp(tok, "g")) g = !strcmp(v, "auto") ? -1 : (int)lround(atof(v) * 10);
        else if (!strcmp(tok, "b")) bw = atoi(v);
        else if (!strcmp(tok, "a")) ar = atoi(v);
        else if (!strcmp(tok, "q")) { sq = atof(v); have_q = 1; }
        else if (!strcmp(tok, "s")) st = atoi(v) != 0;
        else if (!strcmp(tok, "d")) sd = atoi(v) != 0;
        else if (!strcmp(tok, "A")) au = atoi(v) != 0;
        else if (!strcmp(tok, "T")) { int k = sonde_parse(v, &ta); if (k) tm = k; }
        else if (!strcmp(tok, "scan")) sc = atoi(v) != 0;
        else if (!strcmp(tok, "raz")) have_raz = num(v, &raz);   /* manual rotator azimuth */
        else if (!strcmp(tok, "rauto")) ra = atoi(v) != 0;    /* the rotator tracks/scans */
    }
    if (sd == 1) m = M_NFM;                /* sondes are decoded only in NFM */
    if (!sonde_n) sd = 0;

    if (have_c && rtlsdr_set_center_freq(dev, c) == 0) {
        pthread_mutex_lock(&ctl_lock);
        ctl.center = rtlsdr_get_center_freq(dev);
        pthread_mutex_unlock(&ctl_lock);
    }
    if (g != -2) {
        if (g < 0) rtlsdr_set_tuner_gain_mode(dev, 0);
        else { rtlsdr_set_tuner_gain_mode(dev, 1); rtlsdr_set_tuner_gain(dev, g); }
        pthread_mutex_lock(&ctl_lock);
        ctl.gain = g < 0 ? -1 : rtlsdr_get_tuner_gain(dev);
        pthread_mutex_unlock(&ctl_lock);
    }

    pthread_mutex_lock(&ctl_lock);
    if (have_t) ctl.tune = t;
    if (m >= 0 && m != ctl.mode) { ctl.mode = m; ctl.gen++; }
    if (bw > 0) {
        if (bw < bw_min[ctl.mode]) bw = bw_min[ctl.mode];
        if (bw > bw_max[ctl.mode]) bw = bw_max[ctl.mode];
        if (bw != ctl.bw[ctl.mode]) { ctl.bw[ctl.mode] = bw; ctl.gen++; }
    }
    if ((ar == 8000 || ar == 16000 || ar == 32000) && ar != ctl.arate) { ctl.arate = ar; ctl.gen++; }
    if (have_q) ctl.sq = sq < -130 ? -130 : sq > 0 ? 0 : sq;
    if (st >= 0) ctl.stereo = st;
    if (sd >= 0) ctl.sonde = sd;
    if (au >= 0) ctl.audio = au;
    if (ctl.mode != M_NFM) ctl.sonde = 0;
    double half = fs * 0.45;
    if (fabs((double)ctl.tune - ctl.center) > half) ctl.tune = ctl.center;
    int sonde = ctl.sonde;
    uint32_t center = ctl.center, tune = ctl.tune;
    pthread_mutex_unlock(&ctl_lock);

    sonde_config(sonde, tm, ta, center, tune);
    if (user) {
        if (sc == 0 || (sc < 0 && (have_c || have_t || m >= 0 || sd >= 0 || tm))) scan_enable(0);
        else if (sc == 1) scan_enable(1);
        if (have_raz) rot_manual(raz);
        else if (ra >= 0) rot_auto(ra);
    }
}

/* ------------------------------------------------------------ for scan.c */

void scan_out_tune(uint32_t f, const char *type)
{
    pthread_mutex_lock(&ctl_lock);
    uint32_t c = ctl.center;
    pthread_mutex_unlock(&ctl_lock);
    double off = (double)f - c;
    if (fabs(off) > fs * 0.4 || fabs(off) < 30000) c = f + 300000;   /* away from DC and the edges */
    char q[160];
    snprintf(q, sizeof q, "c=%u&t=%u&m=nfm&d=1&T=%s", c, f, type);
    apply_ctl(q, 0);
    send_info();
}

/* the peak around f (±12 kHz: a dongle with an offset too) above the local noise: the median of ±100 kHz without the middle ±16 kHz
   (the tuner response is not flat, so it is not compared with the whole band), dB */
float scan_out_snr(uint32_t f)
{
    pthread_mutex_lock(&ctl_lock);
    uint32_t c = ctl.center;
    pthread_mutex_unlock(&ctl_lock);
    if (spec_center != c || spec_n < 5) return -1;
    float a[FFTN], nz[FFTN];
    memcpy(a, spec, sizeof a);
    double binw = (double)fs / FFTN;
    int k0 = (int)lround(((double)f - c) / binw) + FFTN / 2;
    int w = (int)ceil(12000 / binw), g = (int)ceil(16000 / binw), r = (int)ceil(100000 / binw);
    float peak = -1e9f;
    int nn = 0;
    for (int k = k0 - r; k <= k0 + r; k++) {
        if (k < FFTN / 20 || k >= FFTN - FFTN / 20 || k == FFTN / 2) continue;   /* the edges, DC */
        int d = abs(k - k0);
        if (d <= w && a[k] > peak) peak = a[k];
        if (d > g) nz[nn++] = a[k];
    }
    if (peak < -1e8f || nn < 10) return 0;
    qsort(nz, nn, sizeof nz[0], fcmp);
    float snr = peak - nz[nn / 2];
    return snr > 0 ? snr : 0;
}

void scan_out_info(void) { send_info(); }
void rot_out_info(void) { send_info(); }

/* ------------------------------------------------------------ HTTP */

static void send_all(int fd, const void *p, size_t n)
{
    const char *s = p;
    while (n) {
        ssize_t k = send(fd, s, n, MSG_NOSIGNAL);
        if (k < 0 && errno == EINTR) continue;
        if (k <= 0) return;
        s += k; n -= k;
    }
}

static void conn_close(conn_t *c)
{
    pthread_mutex_lock(&cl_lock);
    int was_stream = c->stream, streams = 0;
    close(c->fd);
    c->fd = -1;
    c->stream = 0;
    free(c->out);
    c->out = NULL;
    c->outlen = 0;
    for (int i = 0; i < MAXCL; i++)
        streams += conns[i].fd >= 0 && conns[i].stream;
    pthread_mutex_unlock(&cl_lock);
    if (was_stream && !streams) {          /* nobody is listening -> stop the audio */
        pthread_mutex_lock(&ctl_lock);
        ctl.audio = 0;
        pthread_mutex_unlock(&ctl_lock);
    }
}

static void reply(conn_t *c, const char *status)
{
    char h[256];
    int n = snprintf(h, sizeof h, "HTTP/1.1 %s\r\nContent-Length: 0\r\nConnection: close\r\n\r\n", status);
    send_all(c->fd, h, n);
    conn_close(c);
}

static void handle_request(conn_t *c)
{
    if (strncmp(c->req, "GET ", 4)) { reply(c, "405 Method Not Allowed"); return; }
    char *path = c->req + 4;
    char *sp = strchr(path, ' ');
    if (sp) *sp = 0;

    if (!strcmp(path, "/") || !strcmp(path, "/index.html")) {
        size_t len = _binary_index_html_end - _binary_index_html_start;
        char h[256];
        int n = snprintf(h, sizeof h,
            "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
            "Content-Length: %zu\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n", len);
        send_all(c->fd, h, n);
        send_all(c->fd, _binary_index_html_start, len);
        conn_close(c);
    } else if (!strcmp(path, "/stream")) {
        static const char h[] =
            "HTTP/1.1 200 OK\r\nContent-Type: application/octet-stream\r\n"
            "Cache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\n"
            "Connection: close\r\n\r\n";
        send_all(c->fd, h, sizeof h - 1);
        int one = 1;
        setsockopt(c->fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        fcntl(c->fd, F_SETFL, fcntl(c->fd, F_GETFL) | O_NONBLOCK);
        char info[INFOCAP];
        int n = make_info(info, sizeof info);
        pthread_mutex_lock(&cl_lock);
        c->out = malloc(OUTCAP);
        c->outlen = 0;
        c->stream = 1;
        push(c, PKT_INFO, info, n);
        const char *js;
        for (int i = 0, len; (js = sonde_last(i, &len)); i++)
            if (len) push(c, PKT_SONDE, js, len);
        pthread_mutex_unlock(&cl_lock);
    } else if (!strcmp(path, "/bookmarks")) {
        char h[256];
        int n = snprintf(h, sizeof h,
            "HTTP/1.1 200 OK\r\nContent-Type: application/json; charset=utf-8\r\n"
            "Content-Length: %d\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n", bm_len + 1);
        send_all(c->fd, h, n);
        send_all(c->fd, bm_json, bm_len);
        send_all(c->fd, "]", 1);
        conn_close(c);
    } else if (!strcmp(path, "/horizon")) {
        static char js[8192];
        int len = scan_horizon_json(js, sizeof js);
        char h[256];
        int n = snprintf(h, sizeof h,
            "HTTP/1.1 200 OK\r\nContent-Type: application/json; charset=utf-8\r\n"
            "Content-Length: %d\r\nCache-Control: no-cache\r\nConnection: close\r\n\r\n", len);
        send_all(c->fd, h, n);
        send_all(c->fd, js, len);
        conn_close(c);
    } else if (!strncmp(path, "/ctl?", 5)) {
        apply_ctl(path + 5, 1);
        reply(c, "204 No Content");
        send_info();
    } else {
        reply(c, "404 Not Found");
    }
}

static void usage(const char *p)
{
    fprintf(stderr,
        SONDESHOW_NAME " " SONDESHOW_VERSION "\n"
        "usage: %s [-c settings_file] [-p port] [-d device] [-f frequency_Hz]\n"
        "              [-s 1024000|2048000|2560000] [-g gain_dB|auto] [-P ppm]\n"
        "              [-w waterfall_rows_per_second] [-a 8000|16000|32000] [-R decoder_dir]\n"
        "              [-S 0|1] [-T auto|all|rs41,m10,dfm,imet54,lms6,meisei,mrz,mts01,cf06]\n"
        "              [-C callsign [-L lat,lon,alt_m] [-A antenna] [-U file]]\n"
        "  -c  settings (default: sondeshow.conf next to the program, if it exists; see\n"
        "      sondeshow.conf.example); command-line options take precedence\n"
        "  -S  1 = decode sondes from the start (in NFM)\n"
        "  -T  sonde decoders: auto (default) = detector, then only the detected type;\n"
        "      a list of several types = auto only among them; one type = only that one;\n"
        "      all = all at once (heavy for a slow CPU such as an Orange Pi)\n"
        "  -C  callsign for SondeHub; valid frames are written to the -U file (one JSON per line)\n"
        "      and, with sondehub = 1 in the settings file, uploaded to SondeHub\n", p);
    exit(1);
}

/* ------------------------------------------------------------ settings */

#define OPTSTR "c:p:d:f:s:g:P:w:a:R:S:T:C:L:A:U:h"

static struct {
    int port, devidx, ppm, sonde, decmask, decauto, scan;
    int sondehub;
    double sh_rate;
    const char *sh_email;
    double gain, scan_radius, scan_dwell, scan_age, scan_nosig, scan_pause, scan_hold, scan_max, scan_land, rot_tol, rot_travel, rot_speed, aprs_rate, aprs_beacon;
    const char *rotator, *aprs_user, *aprs_pass, *aprs_server;
    const char *hz_pos;              /* horizon_position */
    char *elev_t, *elev_b;           /* elev_terrain, elev_build (the lines are joined with commas) */
    double hz_k, scan_near, scan_far, scan_margin;
    const char *dec_dir, *up_cs, *up_pos, *up_ant, *up_log;
} opt = { .port = 8080, .gain = -1, .decauto = 1, .scan_pause = -1, .aprs_beacon = 30, .scan_margin = -1 };

/* the names in the settings file -> the option letter */
enum { O_SCAN = 256, O_SCAN_RADIUS, O_SCAN_DWELL, O_SCAN_AGE, O_SCAN_NOSIG, O_SCAN_PAUSE,
       O_SCAN_HOLD, O_SCAN_MAX, O_SCAN_LAND,
       O_ROTATOR, O_ROT_TOL, O_ROT_TRAVEL, O_ROT_SPEED, O_BOOKMARK,
       O_APRS_USER, O_APRS_PASS, O_APRS_SERVER, O_APRS_RATE, O_APRS_BEACON,
       O_HZ_POS, O_ELEV_T, O_ELEV_B, O_HZ_K, O_SCAN_NEAR, O_SCAN_FAR, O_SCAN_MARGIN,
       O_SONDEHUB, O_SH_RATE, O_SH_EMAIL, O_SH_COMPRESS };   /* file only */
static const struct { const char *name; int c; } opt_names[] = {
    { "port", 'p' }, { "device", 'd' }, { "freq", 'f' }, { "rate", 's' }, { "gain", 'g' },
    { "ppm", 'P' }, { "waterfall", 'w' }, { "audio", 'a' }, { "decoders", 'R' },
    { "sonde", 'S' }, { "types", 'T' }, { "callsign", 'C' }, { "position", 'L' },
    { "antenna", 'A' }, { "log", 'U' }, { "scan", O_SCAN }, { "scan_radius", O_SCAN_RADIUS },
    { "scan_dwell", O_SCAN_DWELL }, { "scan_age", O_SCAN_AGE }, { "scan_nosig", O_SCAN_NOSIG },
    { "scan_pause", O_SCAN_PAUSE }, { "scan_hold", O_SCAN_HOLD }, { "scan_max", O_SCAN_MAX },
    { "scan_land", O_SCAN_LAND }, { "rotator", O_ROTATOR }, { "rot_tolerance", O_ROT_TOL },
    { "rot_travel", O_ROT_TRAVEL }, { "rot_speed", O_ROT_SPEED }, { "bookmark", O_BOOKMARK },
    { "aprs_user", O_APRS_USER }, { "aprs_pass", O_APRS_PASS }, { "aprs_server", O_APRS_SERVER },
    { "aprs_rate", O_APRS_RATE }, { "aprs_beacon", O_APRS_BEACON },
    { "horizon_position", O_HZ_POS }, { "elev_terrain", O_ELEV_T }, { "elev_build", O_ELEV_B }, { "horizon_k", O_HZ_K },
    { "scan_near", O_SCAN_NEAR }, { "scan_far", O_SCAN_FAR }, { "scan_margin", O_SCAN_MARGIN },
    { "sondehub", O_SONDEHUB }, { "sondehub_rate", O_SH_RATE }, { "sondehub_email", O_SH_EMAIL },
    { "sondehub_compress", O_SH_COMPRESS },
};

/* bookmarks: "bookmark = <MHz> [wfm|nfm|am|usb|lsb] text" (may repeat), for GET /bookmarks */

static int add_bookmark(const char *v)
{
    char *e;
    double mhz = strtod(v, &e);
    if (e == v || !isfinite(mhz) || mhz < 0.01 || mhz > 6000 || (*e && *e != ' ' && *e != '\t')) return 0;
    e += strspn(e, " \t");
    const char *mode = "";
    for (int m = 0; m < M_COUNT; m++) {
        size_t l = strlen(mode_names[m]);
        if (!strncasecmp(e, mode_names[m], l) && (!e[l] || e[l] == ' ' || e[l] == '\t')) {
            mode = mode_names[m];
            e += l + strspn(e + l, " \t");
        }
    }
    char txt[600];
    int k = 0;
    for (const unsigned char *q = (const unsigned char *)e; *q && k < (int)sizeof txt - 7; q++) {
        if (*q == '"' || *q == '\\') { txt[k++] = '\\'; txt[k++] = *q; }
        else if (*q < 0x20) txt[k++] = ' ';
        else txt[k++] = *q;
    }
    txt[k] = 0;
    int n = snprintf(bm_json + bm_len, BMCAP - bm_len - 1, "%s[%.0f,\"%s\",\"%s\"]",
                     bm_n ? "," : "", mhz * 1e6, mode, txt);
    if (n >= BMCAP - bm_len - 1) return 0;           /* too many bookmarks */
    bm_len += n;
    bm_n++;
    return 1;
}

/* elev_terrain/elev_build may span several lines: each following one continues the list */
static int append_list(char **p, const char *v)
{
    size_t l = *p ? strlen(*p) : 0;
    char *n = realloc(*p, l + strlen(v) + 2);
    if (!n) return 0;
    sprintf(n + l, "%s%s", l ? "," : "", v);
    *p = n;
    return 1;
}

static int num(const char *v, double *d)
{
    char *e;
    *d = strtod(v, &e);
    return e != v && !*e && isfinite(*d);
}

/* one setting (from the command line or from the file); 0 on a bad value */
static int set_opt(int c, const char *v)
{
    double d = 0;
    switch (c) {
    case 'C': opt.up_cs = v; return 1;
    case 'L': opt.up_pos = v; return 1;
    case 'A': opt.up_ant = v; return 1;
    case 'U': opt.up_log = v; return 1;
    case 'R': opt.dec_dir = v; return 1;
    case O_ROTATOR: opt.rotator = v; return 1;
    case O_BOOKMARK: return add_bookmark(v);
    case O_HZ_POS: opt.hz_pos = v; return 1;
    case O_ELEV_T: return append_list(&opt.elev_t, v);
    case O_ELEV_B: return append_list(&opt.elev_b, v);
    case O_APRS_USER: opt.aprs_user = v; return 1;
    case O_APRS_PASS: opt.aprs_pass = v; return 1;
    case O_APRS_SERVER: opt.aprs_server = v; return 1;
    case O_SH_EMAIL: opt.sh_email = v; return 1;
    case O_SH_COMPRESS:
        if (!strcmp(v, "gzip")) upload_gzip = 1;
        else if (!strcmp(v, "plain")) upload_gzip = 0;
        else return 0;
        return 1;
    case 'T': return (opt.decmask = sonde_parse(v, &opt.decauto)) != 0;
    case 'g': if (!strcmp(v, "auto")) { opt.gain = -1; return 1; } break;
    }
    if (!num(v, &d)) return 0;
    switch (c) {
    case 'p': opt.port = (int)d; return d > 0 && d < 65536;
    case 'd': opt.devidx = (int)d; return d >= 0;
    case 'f': ctl.center = ctl.tune = (uint32_t)d; return d > 0;
    case 's': fs = (int)d; return 1;
    case 'g': opt.gain = d; return 1;
    case 'P': opt.ppm = (int)d; return 1;
    case 'w': wf_fps = (int)d; return 1;
    case 'a': ctl.arate = (int)d; return 1;
    case 'S': opt.sonde = d != 0; return 1;
    case O_SCAN: opt.scan = d != 0; return 1;
    case O_SCAN_RADIUS: opt.scan_radius = d; return d > 0 && d <= 1000;
    case O_SCAN_DWELL: opt.scan_dwell = d; return d >= 3 && d <= 120;
    case O_SCAN_AGE: opt.scan_age = d; return d > 0 && d <= 1440;
    case O_SCAN_NOSIG: opt.scan_nosig = d; return d >= 1 && d <= 300;
    case O_SCAN_PAUSE: opt.scan_pause = d; return d >= 0 && d <= 3600;
    case O_SCAN_HOLD: opt.scan_hold = d; return d >= 5 && d <= 600;
    case O_SCAN_MAX: opt.scan_max = d; return d == 0 || (d >= 10 && d <= 3600);
    case O_SCAN_LAND: opt.scan_land = d; return d >= 0 && d <= 40000;
    case O_ROT_TOL: opt.rot_tol = d; return d > 0 && d <= 90;
    case O_ROT_TRAVEL: opt.rot_travel = d; return d > 0 && d <= 600;
    case O_ROT_SPEED: opt.rot_speed = d; return d >= 0 && d <= 90;
    case O_APRS_RATE: opt.aprs_rate = d; return d >= 30 && d <= 3600;
    case O_APRS_BEACON: opt.aprs_beacon = d; return d >= 0 && d <= 1440;
    case O_HZ_K: opt.hz_k = d; return d >= 0.5 && d <= 4;
    case O_SCAN_NEAR: opt.scan_near = d; return d >= 0 && d <= 1000;
    case O_SCAN_FAR: opt.scan_far = d; return d >= 0 && d <= 1000;
    case O_SCAN_MARGIN: opt.scan_margin = d; return d >= 0 && d <= 30;
    case O_SONDEHUB: opt.sondehub = d != 0; return d == 0 || d == 1;
    case O_SH_RATE: opt.sh_rate = d; return d >= 10 && d <= 600;
    }
    return 0;
}

/* "name = value", # = comment. Relative paths (decoders, log) are relative to the file's folder.
   Returns 0 on error; a missing file is an error only if it was given explicitly. */
static int load_conf(const char *path, int must)
{
    FILE *f = fopen(path, "r");
    if (!f) {
        if (must) perror(path);
        return !must;
    }
    char dir[1024] = ".", line[8192];
    const char *sl = strrchr(path, '/');
    if (sl) snprintf(dir, sizeof dir, "%.*s", (int)(sl - path), path);
    int ln = 0, ok = 1;
    while (fgets(line, sizeof line, f)) {
        ln++;
        if (!strchr(line, '\n') && !feof(f)) {
            fprintf(stderr, "%s:%d: line too long (at most %d characters)\n", path, ln, (int)sizeof line - 2);
            ok = 0;
            int ch;
            while ((ch = fgetc(f)) != EOF && ch != '\n') {}
            continue;
        }
        char *h = strchr(line, '#');
        if (h) *h = 0;
        char *e = line + strlen(line);
        while (e > line && (e[-1] == ' ' || e[-1] == '\t' || e[-1] == '\n' || e[-1] == '\r')) *--e = 0;
        char *k = line + strspn(line, " \t");
        if (!*k) continue;
        char *eq = strchr(k, '=');
        if (!eq) { fprintf(stderr, "%s:%d: expected name = value\n", path, ln); ok = 0; continue; }
        char *v = eq + 1 + strspn(eq + 1, " \t");
        for (e = eq; e > k && (e[-1] == ' ' || e[-1] == '\t'); e--) {}
        *e = 0;
        int c = 0;
        for (size_t i = 0; i < sizeof opt_names / sizeof opt_names[0]; i++)
            if (!strcmp(k, opt_names[i].name)) c = opt_names[i].c;
        if (!c) { fprintf(stderr, "%s:%d: unknown setting \"%s\"\n", path, ln, k); ok = 0; continue; }
        char *val;
        if ((c == 'R' || c == 'U') && *v && *v != '/') {
            val = malloc(strlen(dir) + strlen(v) + 2);
            sprintf(val, "%s/%s", dir, v);
        } else val = strdup(v);
        if (!set_opt(c, val)) { fprintf(stderr, "%s:%d: bad value for %s: \"%s\"\n", path, ln, k, v); ok = 0; }
    }
    fclose(f);
    if (ok) fprintf(stderr, SONDESHOW_NAME " " SONDESHOW_VERSION ", settings: %s\n", path);
    return ok;
}

int main(int argc, char **argv)
{
    int o;
    const char *conf = NULL;
    char defconf[1024];

    opterr = 0;                            /* first pass: only -c */
    while ((o = getopt(argc, argv, OPTSTR)) != -1)
        if (o == 'c') conf = optarg;
    if (!conf) {                           /* sondeshow.conf next to the executable */
        ssize_t k = readlink("/proc/self/exe", defconf, sizeof defconf - 16);
        if (k <= 0) k = snprintf(defconf, sizeof defconf - 16, "%s", argv[0]);
        defconf[k] = 0;
        char *sl = strrchr(defconf, '/');
        char *base = sl ? sl + 1 : defconf;
        strcpy(base, "sondeshow.conf");
        if (access(defconf, F_OK)) {       /* the old name (the program used to be called sdrweb) */
            strcpy(base, "sdrweb.conf");
            if (access(defconf, F_OK)) strcpy(base, "sondeshow.conf");
            else fprintf(stderr, "using the old settings name, sdrweb.conf; rename it to sondeshow.conf\n");
        }
    }
    if (!load_conf(conf ? conf : defconf, conf != NULL)) return 1;

    opterr = 1;
    optind = 1;
    while ((o = getopt(argc, argv, OPTSTR)) != -1) {
        if (o == 'c') continue;
        if (o == '?' || o == 'h') usage(argv[0]);
        if (!set_opt(o, optarg)) {
            fprintf(stderr, "bad value for -%c: \"%s\"\n", o, optarg);
            return 1;
        }
    }
    int port = opt.port, devidx = opt.devidx, ppm = opt.ppm;
    double gain = opt.gain;
    if (fs % IF_FS || fs / IF_FS < 2 || fs > 3200000) {
        fprintf(stderr, "the sample rate must be a multiple of %d (e.g. 1024000, 2048000)\n", IF_FS);
        return 1;
    }
    if (wf_fps < 1 || wf_fps > 60) wf_fps = 15;
    if (ctl.arate != 8000 && ctl.arate != 16000 && ctl.arate != 32000) ctl.arate = 16000;

    signal(SIGPIPE, SIG_IGN);
    fft_init();
    if (opt.sondehub && !(opt.up_cs && opt.up_cs[0])) {
        fprintf(stderr, "sondehub = 1 needs a callsign (callsign = ... or -C)\n");
        return 1;
    }
    upload_sondehub = opt.sondehub;
    if (opt.sh_rate > 0) upload_rate = opt.sh_rate;
    upload_email = opt.sh_email;
    if (!upload_init(opt.up_cs, opt.up_pos, opt.up_ant, opt.up_log)) return 1;
    sonde_n = sonde_init(opt.dec_dir, argv[0]);
    if (opt.sonde && sonde_n) { ctl.sonde = 1; ctl.mode = M_NFM; }
    sonde_config(ctl.sonde, opt.decmask, opt.decauto, ctl.center, ctl.tune);
    if (!rot_init(opt.rotator, opt.up_pos, opt.rot_tol, opt.rot_travel, opt.rot_speed)) {
        fprintf(stderr, "rotator: expected host:port, e.g. localhost:4533\n");
        return 1;
    }
    if (!aprs_init(opt.aprs_user, opt.aprs_pass, opt.aprs_server, opt.aprs_rate, opt.aprs_beacon, opt.up_pos)) return 1;
    scan_init(opt.up_pos, opt.scan_radius, opt.scan_dwell, opt.scan_age, opt.scan_nosig, opt.scan_pause);
    scan_lock(opt.scan_hold, opt.scan_max, opt.scan_land);
    if (!scan_horizon(opt.hz_pos, opt.elev_t, opt.elev_b, opt.hz_k, opt.scan_near, opt.scan_far, opt.scan_margin)) {
        fprintf(stderr, "horizon: horizon_position = lat,lon,antenna altitude (m); elev_terrain/elev_build = "
                        "360 angles in degrees (-90…90) for azimuth 0°…359°, separated by commas\n");
        return 1;
    }
    if (opt.scan && !scan_enable(1)) {
        fprintf(stderr, "scan = 1 needs position (the station position)\n");
        return 1;
    }

    if (rtlsdr_open(&dev, devidx) < 0) {
        fprintf(stderr, "cannot open rtl-sdr device %d\n", devidx);
        return 1;
    }
    rtlsdr_set_sample_rate(dev, fs);
    rtlsdr_set_center_freq(dev, ctl.center);
    if (ppm) rtlsdr_set_freq_correction(dev, ppm);
    if (gain < 0) rtlsdr_set_tuner_gain_mode(dev, 0);
    else { rtlsdr_set_tuner_gain_mode(dev, 1); rtlsdr_set_tuner_gain(dev, (int)lround(gain * 10)); }
    ctl.gain = gain < 0 ? -1 : rtlsdr_get_tuner_gain(dev);

    int gl[64], ng = rtlsdr_get_tuner_gains(dev, NULL);
    if (ng > 0 && ng <= 64) {
        rtlsdr_get_tuner_gains(dev, gl);
        int p = snprintf(gains_json, sizeof gains_json, "[");
        for (int i = 0; i < ng; i++)
            p += snprintf(gains_json + p, sizeof gains_json - p, "%s%.1f", i ? "," : "", gl[i] / 10.0);
        snprintf(gains_json + p, sizeof gains_json - p, "]");
    }

    if (pipe2(wake_pipe, O_NONBLOCK) < 0) { perror("pipe"); return 1; }
    for (int i = 0; i < MAXCL; i++) conns[i].fd = -1;

    int one = 1, zero = 0, r, ls = socket(AF_INET6, SOCK_STREAM, 0);
    if (ls >= 0) {                     /* an IPv6 socket accepts IPv4 too */
        struct sockaddr_in6 sa = { .sin6_family = AF_INET6, .sin6_port = htons(port), .sin6_addr = in6addr_any };
        setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        setsockopt(ls, IPPROTO_IPV6, IPV6_V6ONLY, &zero, sizeof zero);
        r = bind(ls, (struct sockaddr *)&sa, sizeof sa);
    } else {                           /* no IPv6 */
        struct sockaddr_in sa = { .sin_family = AF_INET, .sin_port = htons(port), .sin_addr.s_addr = INADDR_ANY };
        ls = socket(AF_INET, SOCK_STREAM, 0);
        setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
        r = bind(ls, (struct sockaddr *)&sa, sizeof sa);
    }
    if (r < 0 || listen(ls, 16) < 0) {
        perror("bind/listen");
        return 1;
    }
    fprintf(stderr, "http://<address>:%d/   (fs=%d Hz, %.3f MHz)\n", port, fs, ctl.center / 1e6);

    pthread_t th;
    pthread_create(&th, NULL, reader, NULL);

    for (;;) {
        struct pollfd pfd[MAXCL + 2 + SONDE_MAXFD + SCAN_MAXFD];
        int idx[MAXCL + 2], np = 2;
        pfd[0] = (struct pollfd){ .fd = ls, .events = POLLIN };
        pfd[1] = (struct pollfd){ .fd = wake_pipe[0], .events = POLLIN };

        pthread_mutex_lock(&cl_lock);
        for (int i = 0; i < MAXCL; i++) {
            if (conns[i].fd < 0) continue;
            pfd[np].fd = conns[i].fd;
            pfd[np].events = POLLIN | (conns[i].stream && conns[i].outlen ? POLLOUT : 0);
            pfd[np].revents = 0;
            idx[np++] = i;
        }
        pthread_mutex_unlock(&cl_lock);
        int nconn = np;
        np += sonde_pollfds(pfd + np, SONDE_MAXFD);
        int nsc = np;
        np += scan_pollfds(pfd + np, SCAN_MAXFD);

        if (poll(pfd, np, 1000) < 0) {
            if (errno == EINTR) continue;
            perror("poll");
            return 1;
        }

        if (pfd[1].revents) {
            char tmp[256];
            while (read(wake_pipe[0], tmp, sizeof tmp) > 0) {}
        }

        if (pfd[0].revents & POLLIN) {
            int fd = accept(ls, NULL, NULL);
            if (fd >= 0) {
                struct timeval tv = { 5, 0 };
                setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof tv);
                int slot = -1;
                pthread_mutex_lock(&cl_lock);
                for (int i = 0; i < MAXCL && slot < 0; i++)
                    if (conns[i].fd < 0) slot = i;
                if (slot >= 0) {
                    conns[slot].fd = fd;
                    conns[slot].stream = 0;
                    conns[slot].reqlen = 0;
                }
                pthread_mutex_unlock(&cl_lock);
                if (slot < 0) close(fd);
            }
        }

        sonde_poll(pfd + nconn, nsc - nconn);
        scan_poll(pfd + nsc, np - nsc);
        sonde_tick();
        upload_tick();
        scan_tick();
        rot_tick();

        for (int k = 2; k < nconn; k++) {
            conn_t *c = &conns[idx[k]];
            short ev = pfd[k].revents;
            if (!ev || c->fd != pfd[k].fd) continue;

            if (ev & POLLIN) {
                if (c->stream) {
                    char tmp[512];
                    ssize_t r = recv(c->fd, tmp, sizeof tmp, 0);
                    if (r == 0 || (r < 0 && errno != EAGAIN)) { conn_close(c); continue; }
                } else {
                    ssize_t r = recv(c->fd, c->req + c->reqlen, sizeof c->req - 1 - c->reqlen, 0);
                    if (r <= 0) { conn_close(c); continue; }
                    c->reqlen += r;
                    c->req[c->reqlen] = 0;
                    if (strstr(c->req, "\r\n\r\n")) handle_request(c);
                    else if (c->reqlen >= (int)sizeof c->req - 1) conn_close(c);
                    continue;
                }
            }
            if (ev & (POLLERR | POLLHUP)) { conn_close(c); continue; }
            if (ev & POLLOUT) {
                pthread_mutex_lock(&cl_lock);
                ssize_t r = send(c->fd, c->out, c->outlen, MSG_NOSIGNAL | MSG_DONTWAIT);
                if (r > 0) {
                    memmove(c->out, c->out + r, c->outlen - r);
                    c->outlen -= r;
                }
                pthread_mutex_unlock(&cl_lock);
                if (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK) conn_close(c);
            }
        }
    }
}
