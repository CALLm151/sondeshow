/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * upload.c — sonde telemetry in the SondeHub format
 * (https://github.com/projecthorus/sondehub-infra/wiki/SondeHub-Telemetry-Format).
 *
 * Frames that pass the filter also go to APRS (aprs.c), if it is enabled. They are written to a log
 * file (one JSON object per line) and, with "sondehub = 1", uploaded: they are collected and sent
 * together every sondehub_rate seconds (PUT /sondes/telemetry, a JSON array, gzip-compressed unless
 * sondehub_compress = plain), as auto_rx does.
 * SondeHub accepts data only from software on its list; new software is added after its logs from
 * real flights have been compared for every type. Until then SondeHub answers that it does not know it.
 *
 * Only frames that can be trusted get through (the web interface shows everything locally):
 *   - supported type: RS41, M10/M20 and DFM (incl. PS-15; only once the serial is known);
 *   - no "nofix" and "encrypted", with id, time, position, altitude and frame number;
 *   - position within limits and not 0,0; altitude from -100 to 50000 m;
 *   - the sonde time is within upload_max_age of the clock (RS41 gives GPS time: +18 s);
 *   - RS41: at least 4 satellites (M10 does not report their number);
 *   - no jump over 300 m/s from the previous frame of the same sonde.
 * The conversion is as in radiosonde_auto_rx (autorx/sondehub.py), which uses the same decoders.
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>
#include <sys/time.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <signal.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include "upload.h"
#include "json.h"
#include "aprs.h"

double upload_max_age = 120;
int upload_sondehub;                  /* 1 = upload (sondehub = 1) */
double upload_rate = 30;              /* s between batches */
const char *upload_email;             /* sondehub_email: for the SondeHub admins, optional */
int upload_gzip = 1;                  /* sondehub_compress: 1 = gzip (as auto_rx), 0 = plain JSON */

static char callsign[32], antenna[128];
static double st_lat, st_lon, st_alt;
static int st_pos, enabled;
static FILE *up_log;

/* for strings in the output JSON: only safe characters */
static int clean(const char *s)
{
    for (const unsigned char *p = (const unsigned char *)s; *p; p++)   /* UTF-8 (>= 0x80) is allowed */
        if (*p < 0x20 || *p == '"' || *p == '\\' || *p == 0x7f) return 0;
    return 1;
}

/* callsign: Latin letters, digits and - _ / (as in APRS and SondeHub) */
static int callsign_ok(const char *s)
{
    if (!*s) return 0;
    for (; *s; s++)
        if (!((*s >= 'A' && *s <= 'Z') || (*s >= 'a' && *s <= 'z') || (*s >= '0' && *s <= '9') ||
              *s == '-' || *s == '_' || *s == '/')) return 0;
    return 1;
}

/* ------------------------------------------------------------ time */

/* "YYYY-MM-DDTHH:MM:SS[.fff]Z" -> seconds since 1970 (UTC) */
static int parse_time(const char *s, double *t)
{
    int Y, M, D, h, m;
    double sec;
    if (sscanf(s, "%d-%d-%dT%d:%d:%lfZ", &Y, &M, &D, &h, &m, &sec) != 6) return 0;
    if (Y < 2000 || M < 1 || M > 12 || D < 1 || D > 31 || h > 23 || m > 59 || sec < 0 || sec >= 61) return 0;
    struct tm tm = { .tm_year = Y - 1900, .tm_mon = M - 1, .tm_mday = D, .tm_hour = h, .tm_min = m };
    *t = timegm(&tm) + sec;
    return 1;
}

/* seconds since 1970 -> "YYYY-MM-DDTHH:MM:SS.ffffffZ" */
static void fmt_time(double t, char *out, size_t cap)
{
    time_t s = (time_t)floor(t);
    int us = (int)lround((t - s) * 1e6);
    if (us >= 1000000) { s++; us -= 1000000; }
    struct tm tm;
    gmtime_r(&s, &tm);
    size_t n = strftime(out, cap, "%Y-%m-%dT%H:%M:%S", &tm);
    snprintf(out + n, cap - n, ".%06dZ", us);
}

/* ------------------------------------------------------------ RS41 calibration */

/* rs41_calconf51x16 (hex from rs41mod --jsnsubfrm1) -> base64 as rs41_subframe in auto_rx;
   uploaded once per sonde. 0 = none or already uploaded. */
#define NCAL 32
static char cal_done[NCAL][40];
static int cal_next;

static int rs41_subframe(const char *js, const char *serial, char *out, size_t cap)
{
    static char hex[51 * 16 * 2 + 8];
    if (!js_str(js, "rs41_calconf51x16", hex, sizeof hex)) return 0;
    size_t n = strlen(hex) / 2;
    if (strlen(hex) != 51 * 16 * 2 || cap < (n + 2) / 3 * 4 + 1) return 0;
    for (int i = 0; i < NCAL; i++) if (!strcmp(cal_done[i], serial)) return 0;
    unsigned char b[51 * 16];
    for (size_t i = 0; i < n; i++) {
        unsigned v;
        if (sscanf(hex + 2 * i, "%2x", &v) != 1) return 0;
        b[i] = v;
    }
    static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    for (size_t i = 0; i < n; i += 3) {
        unsigned v = b[i] << 16 | (i + 1 < n ? b[i + 1] << 8 : 0) | (i + 2 < n ? b[i + 2] : 0);
        out[o++] = T[v >> 18 & 63];
        out[o++] = T[v >> 12 & 63];
        out[o++] = i + 1 < n ? T[v >> 6 & 63] : '=';
        out[o++] = i + 2 < n ? T[v & 63] : '=';
    }
    out[o] = 0;
    snprintf(cal_done[cal_next], sizeof cal_done[0], "%s", serial);
    cal_next = (cal_next + 1) % NCAL;
    return 1;
}

/* ------------------------------------------------------------ position jumps */

#define NTRACK 8
static struct { char serial[40]; double t, lat, lon, alt; } track[NTRACK];
static int track_next;

/* 1 if the position is consistent with the previous one of the same sonde (or there is none) */
static int track_ok(const char *serial, double t, double lat, double lon, double alt)
{
    int k = -1;
    for (int i = 0; i < NTRACK; i++)
        if (!strcmp(track[i].serial, serial)) k = i;
    int ok = 1;
    if (k >= 0) {
        double dt = fabs(t - track[k].t);
        if (dt < 1) dt = 1;                /* the same time (repeated frame) does not justify a jump */
        if (dt < 3 * 3600) {
            double kx = 111320 * cos(lat * M_PI / 180);
            double dx = (lon - track[k].lon) * kx, dy = (lat - track[k].lat) * 110540, dz = alt - track[k].alt;
            if (sqrt(dx * dx + dy * dy + dz * dz) / dt > 300) ok = 0;
        }
    } else {
        k = track_next;
        track_next = (track_next + 1) % NTRACK;
        snprintf(track[k].serial, sizeof track[k].serial, "%s", serial);
    }
    /* stored even on a jump: one bad frame loses itself and the next one, but does not block the sonde */
    track[k].t = t; track[k].lat = lat; track[k].lon = lon; track[k].alt = alt;
    return ok;
}

/* ------------------------------------------------------------ upload to SondeHub */

/* As in auto_rx (autorx/sondehub.py): the frames wait in a queue and every upload_rate seconds all of
   them go in one PUT as a JSON array (SondeHub checks the positions of a sonde within one batch, so
   several frames together are better than one at a time). The Date header lets SondeHub see if the
   clock is off. curl runs as a separate process (as for the list in scan.c); the body goes to its
   stdin and the answer comes from its stdout, both through memory files. One request at a time. */
#ifndef SH_TELEMETRY                  /* can be changed when building, for tests */
#define SH_TELEMETRY "https://api.v2.sondehub.org/sondes/telemetry"
#define SH_LISTENERS "https://api.v2.sondehub.org/listeners"
#endif
#define QCAP (4 << 20)               /* bytes of waiting frames (~1.5 h of one sonde); then the oldest go */
#define TRIES 5                      /* attempts for one batch on server errors */
#define LISTENER_EVERY (6 * 3600)    /* s: the station (position, antenna) for the map, as auto_rx */

static char *q, *fly;                /* waiting frames / the batch being sent: one frame per line */
static size_t qlen, qn, flylen, flyn;
static int fly_tries, fly_off, ok_reported = -1;   /* server errors / attempts without a connection */
static pid_t cpid;
static int cout = -1, ckind;         /* curl's answer; what it sends: 1 = frames, 2 = the station */
static double t_start, t_next, t_first, t_listener = -1e9;   /* t_first: the oldest waiting frame */
static long n_sent, n_dropped;

static double mono(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static void queue_add(const char *o, int n)
{
    if (!q && !(q = malloc(QCAP))) return;
    if ((size_t)n + 1 > QCAP) return;
    if (qlen + n + 1 > QCAP) {               /* no network for a long time: drop the oldest */
        size_t cut = 0, k = 0;
        while (cut < qlen && qlen - cut + n + 1 > QCAP) {
            char *nl = memchr(q + cut, '\n', qlen - cut);
            cut = nl ? (size_t)(nl - q) + 1 : qlen;
            k++;
        }
        memmove(q, q + cut, qlen - cut);
        qlen -= cut; qn -= k; n_dropped += k;
        fprintf(stderr, "sondehub: queue full, %zu old frames dropped\n", k);
    }
    if (!qn) t_first = mono();
    memcpy(q + qlen, o, n);
    q[qlen + n] = '\n';
    qlen += n + 1;
    qn++;
}

/* the memory file in -> a new memory file with it compressed by the gzip program (part of every
   Linux, so no library is needed); -1 if that fails. A batch takes milliseconds, so it is waited for. */
static int gzip_fd(int in)
{
    int out = memfd_create("sondehub-gz", MFD_CLOEXEC);
    if (out < 0) return -1;
    pid_t pid = fork();
    if (pid == 0) {
        dup2(in, 0);
        dup2(out, 1);
        int nul = open("/dev/null", O_WRONLY);
        if (nul >= 0) dup2(nul, 2);
        close_range(3, ~0U, 0);
        execlp("gzip", "gzip", "-c", "-n", (char *)NULL);
        _exit(127);
    }
    int st = -1;
    if (pid > 0) while (waitpid(pid, &st, 0) < 0 && errno == EINTR) {}
    if (pid < 0 || !WIFEXITED(st) || WEXITSTATUS(st) != 0 || lseek(out, 0, SEEK_SET) < 0) {
        static int told;
        if (!told++) fprintf(stderr, "sondehub: gzip %s, sending without compression\n",
                             pid > 0 && WIFEXITED(st) && WEXITSTATUS(st) == 127 ? "program not found" : "failed");
        close(out);
        return -1;
    }
    return out;
}

/* starts curl: PUT body to url (gz: compressed); 0 = could not */
static int curl_put(const char *url, const char *pre, const char *body, size_t len, const char *post, int kind, int gz)
{
    int in = memfd_create("sondehub-put", MFD_CLOEXEC), out = memfd_create("sondehub-answer", MFD_CLOEXEC);
    if (in < 0 || out < 0) { if (in >= 0) close(in); if (out >= 0) close(out); return 0; }
    int ok = write(in, pre, strlen(pre)) == (ssize_t)strlen(pre);
    for (size_t i = 0; ok && i < len; ) {    /* the lines become array elements: \n -> , */
        const char *nl = memchr(body + i, '\n', len - i);
        size_t m = nl ? (size_t)(nl - body - i) : len - i;
        ok = write(in, body + i, m) == (ssize_t)m;
        i += m + (nl != NULL);
        if (ok && nl && i < len) ok = write(in, ",", 1) == 1;
    }
    if (ok) ok = write(in, post, strlen(post)) == (ssize_t)strlen(post);
    if (!ok || lseek(in, 0, SEEK_SET) < 0) { close(in); close(out); return 0; }
    if (gz) {
        int z = gzip_fd(in);
        if (z >= 0) { close(in); in = z; }
        else { gz = 0; lseek(in, 0, SEEK_SET); }
    }

    char date[64], ua[64];
    time_t now = time(NULL);
    struct tm tm;
    gmtime_r(&now, &tm);
    static const char *wd[] = { "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat" };
    static const char *mo[] = { "Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec" };
    snprintf(date, sizeof date, "Date: %s, %02d %s %04d %02d:%02d:%02d GMT", wd[tm.tm_wday], tm.tm_mday,
             mo[tm.tm_mon], tm.tm_year + 1900, tm.tm_hour, tm.tm_min, tm.tm_sec);   /* RFC 7231, no locale */
    snprintf(ua, sizeof ua, "%s-%s", UPLOAD_SOFTWARE, UPLOAD_VERSION);
    pid_t pid = fork();
    if (pid == 0) {
        dup2(in, 0);
        dup2(out, 1);
        int nul = open("/dev/null", O_WRONLY);
        if (nul >= 0) dup2(nul, 2);
        close_range(3, ~0U, 0);
        char *av[] = { "curl", "-s", "-m", "30", "-X", "PUT", "-A", ua,
                       "-H", "Content-Type: application/json", "-H", date,
                       "--data-binary", "@-", "-w", "\n%{http_code}", (char *)url,
                       gz ? "-H" : NULL, "Content-Encoding: gzip", NULL };
        execvp("curl", av);
        _exit(127);
    }
    close(in);
    if (pid < 0) { close(out); return 0; }
    cpid = pid;
    cout = out;
    ckind = kind;
    t_start = mono();
    return 1;
}

/* the error/warning texts from a 202 answer, each once with its count */
static void report_202(const char *a, const char *key, const char *what, size_t batch)
{
    char msg[4][160];
    int cnt[4] = { 0 }, nm = 0, total = 0;
    char pat[40];
    snprintf(pat, sizeof pat, "\"%s\": \"", key);
    for (const char *p = strstr(a, pat); p; p = strstr(p, pat)) {
        p += strlen(pat);
        size_t m = 0;
        char t[160];
        while (p[m] && p[m] != '"' && m < sizeof t - 1) { t[m] = p[m]; m++; }
        t[m] = 0;
        total++;
        int k = 0;
        while (k < nm && strcmp(msg[k], t)) k++;
        if (k == nm && nm < 4) snprintf(msg[nm++], sizeof msg[0], "%s", t);
        if (k < nm) cnt[k]++;
    }
    if (!total) return;
    static char last[2][160];
    static double t_last[2];
    int w = key[0] == 'w';                     /* the same first message again: at most every 10 min */
    if (!strcmp(last[w], msg[0]) && mono() - t_last[w] < 600) return;
    snprintf(last[w], sizeof last[w], "%s", msg[0]);
    t_last[w] = mono();
    fprintf(stderr, "sondehub: %d of %zu frames %s:\n", total, batch, what);
    for (int k = 0; k < nm; k++) fprintf(stderr, "  %dx %s\n", cnt[k], msg[k]);
}

static void curl_done(int st)
{
    static char a[65536];
    ssize_t n = pread(cout, a, sizeof a - 1, 0);
    close(cout);
    cout = -1;
    a[n > 0 ? n : 0] = 0;
    char *nl = strrchr(a, '\n');
    int code = nl ? atoi(nl + 1) : 0;
    if (nl) *nl = 0;
    int curl_err = !WIFEXITED(st) || WEXITSTATUS(st) != 0;
    int retry = curl_err || code == 0 || code == 408 || code == 429 || code >= 500;
    if (!curl_err && code && ckind == 1) {
        if (fly_off) fprintf(stderr, "sondehub: connection is back\n");
        fly_off = 0;
    }

    if (ckind == 2) {                          /* the station */
        if (code == 200) { t_listener = mono(); fprintf(stderr, "sondehub: station information uploaded\n"); }
        else if (retry) {                      /* no network, server error: again in 5 min */
            t_listener = mono() - LISTENER_EVERY + 300;
            fprintf(stderr, "sondehub: station upload failed (%s %d)\n", curl_err ? "curl" : "HTTP", curl_err ? WEXITSTATUS(st) : code);
        } else {                               /* refused (e.g. 403: software not on the SondeHub list yet):
                                                  again in an hour, not every 5 min */
            t_listener = mono() - LISTENER_EVERY + 3600;
            fprintf(stderr, "sondehub: station upload refused, HTTP %d: %.200s\n", code, a);
        }
        return;
    }
    if (code == 200 || code == 201 || code == 202) {
        n_sent += flyn;
        if (code != 200) {
            report_202(a, "error_message", "rejected", flyn);
            report_202(a, "warning_message", "with a warning", flyn);
        }
        if (ok_reported != 1) fprintf(stderr, "sondehub: upload works (%zu frames, HTTP %d)\n", flyn, code);
        ok_reported = 1;
        flylen = flyn = 0;
        return;
    }
    ok_reported = 0;              /* "upload works" again after the next success */
    if (WIFEXITED(st) && WEXITSTATUS(st) == 127) fprintf(stderr, "sondehub: no curl program\n");
    else if (curl_err) {
        if (fly_off == 0) fprintf(stderr, "sondehub: no connection (curl %d), the frames wait\n", WIFEXITED(st) ? WEXITSTATUS(st) : -1);
    }
    else fprintf(stderr, "sondehub: HTTP %d: %.200s\n", code, a);
    /* no network: the batch waits (the new frames meanwhile collect in the queue, up to QCAP);
       server errors: at most TRIES attempts, as auto_rx; other answers: not repeated */
    if (curl_err || code == 0) {
        if (fly_off < 6) fly_off++;
        t_next = mono() + 10 * fly_off;        /* 10, 20 … 60 s */
        return;
    }
    if (retry && ++fly_tries < TRIES) { t_next = mono() + 10 * fly_tries; return; }
    fprintf(stderr, "sondehub: %zu frames not uploaded%s\n", flyn, retry ? " after 5 attempts" : "");
    n_dropped += flyn;
    flylen = flyn = 0;
}

/* the station for the SondeHub map: callsign, position (if given), antenna */
static void listener_put(void)
{
    char o[600];
    int n = snprintf(o, sizeof o, "{\"software_name\":\"%s\",\"software_version\":\"%s\",\"uploader_callsign\":\"%s\","
                     "\"uploader_radio\":\"RTL-SDR\",\"mobile\":false", UPLOAD_SOFTWARE, UPLOAD_VERSION, callsign);
    /* without a position the field is left out (SondeHub's check fails on null) */
    if (st_pos) n += snprintf(o + n, sizeof o - n, ",\"uploader_position\":[%.5f,%.5f,%.0f]", st_lat, st_lon, st_alt);
    if (antenna[0]) n += snprintf(o + n, sizeof o - n, ",\"uploader_antenna\":\"%s\"", antenna);
    if (upload_email && upload_email[0])
        n += snprintf(o + n, sizeof o - n, ",\"uploader_contact_email\":\"%s\"", upload_email);
    if (n >= (int)sizeof o - 2) return;
    if (!curl_put(SH_LISTENERS, "", o, n, "}", 2, 0)) t_listener = mono() - LISTENER_EVERY + 300;
}

void upload_tick(void)
{
    if (!enabled || !upload_sondehub) return;
    double t = mono();
    if (cpid > 0) {
        int st;
        pid_t r = waitpid(cpid, &st, WNOHANG);
        if (r == 0) {
            if (t - t_start > 60) kill(cpid, SIGKILL);     /* curl has its own 30 s limit */
            return;
        }
        cpid = 0;
        curl_done(r < 0 ? -1 : st);
        return;
    }
    if (t - t_listener >= LISTENER_EVERY) { listener_put(); return; }
    if (t < t_next) return;
    if (!flyn) {                              /* a new batch: everything that is waiting */
        if (!qn || t - t_first < upload_rate) return;    /* collect for upload_rate s */
        char *x = fly; fly = q; q = x;
        flylen = qlen; flyn = qn; qlen = qn = 0;
        fly_tries = fly_off = 0;
    }
    t_next = t + upload_rate;
    if (!curl_put(SH_TELEMETRY, "[", fly, flylen, "]", 1, upload_gzip)) {
        fprintf(stderr, "sondehub: cannot start curl\n");
        t_next = t + 30;
    }
}

/* ------------------------------------------------------------ */

static void reject(const char *id, const char *why)
{
    static char last[96];
    char msg[96];
    snprintf(msg, sizeof msg, "%s: %s", id, why);
    if (strcmp(msg, last)) {               /* without repeating it every second */
        fprintf(stderr, "sondehub: not uploading %s\n", msg);
        snprintf(last, sizeof last, "%s", msg);
    }
}

void upload_add(const char *js)
{
    if (!enabled && !aprs_enabled()) return;
    char type[16], id[40], dt[40], sub[32] = "", serial[40], model[16] = "", dfmcode[8] = "";
    double frame, lat, lon, alt, rx_time, t;
    if (!js_str(js, "type", type, sizeof type) || !js_str(js, "id", id, sizeof id) || !clean(id)) return;

    const char *manuf;
    if (!strcmp(type, "RS41")) {
        manuf = "Vaisala";
        snprintf(serial, sizeof serial, "%s", id);
        if (js_str(js, "subtype", sub, sizeof sub) && (strncmp(sub, "RS41-", 5) || !clean(sub))) sub[0] = 0;
    } else if (!strcmp(type, "M10") || !strcmp(type, "M20")) {
        manuf = "Meteomodem";
        if (strncmp(id, type, 3) || id[3] != '-' || !id[4]) { reject(id, "unknown id format"); return; }
        snprintf(serial, sizeof serial, "%s", id + 4);
    } else if (!strcmp(type, "DFM")) {
        /* as auto_rx (autorx/decode.py, sondehub.py): id "DFM-<serial>", subtype "0x<code>:<model>";
         * until the decoder has the whole serial, the id is "DFM-xxxxxxxx" */
        manuf = "Graw";
        size_t l = strlen(id + 4);
        if (strncmp(id, "DFM-", 4) || l < 6 || l > 8 || strspn(id + 4, "0123456789ABCDEF") != l) {
            reject(id, "serial not known yet");
            return;
        }
        snprintf(serial, sizeof serial, "%s", id + 4);
        char st[32], *c;
        if (js_str(js, "subtype", st, sizeof st) && (c = strchr(st, ':')) && clean(c + 1) && !strchr(c + 1, 'x')) {
            *c = 0;
            if (!strncmp(st, "0x", 2) && strlen(st) == 3 && clean(st)) snprintf(dfmcode, sizeof dfmcode, "%.3s", st);
            snprintf(model, sizeof model, "%s", c + 1);
        }
        if (!strcmp(model, "PS15")) { snprintf(type, sizeof type, "PS-15"); snprintf(sub, sizeof sub, "PS-15"); }
        else if (!strncmp(model, "DFM", 3)) snprintf(sub, sizeof sub, "%s", model);
        else model[0] = 0;
        if (!js_num(js, "frame", &frame) || frame < 256) { reject(id, "frame number from an old decoder"); return; }
    } else {
        reject(type, "type not supported yet");
        return;
    }

    if (js_true(js, "nofix")) { reject(id, "no GPS fix"); return; }
    if (js_true(js, "encrypted")) { reject(id, "encrypted"); return; }
    if (!js_num(js, "frame", &frame) || !js_str(js, "datetime", dt, sizeof dt) ||
        !js_num(js, "lat", &lat) || !js_num(js, "lon", &lon) || !js_num(js, "alt", &alt) ||
        !js_num(js, "rx_time", &rx_time)) { reject(id, "missing fields"); return; }
    if (!parse_time(dt, &t)) { reject(id, "invalid time"); return; }
    if (fabs(t - rx_time) > upload_max_age) { reject(id, "sonde time does not match the clock"); return; }
    if (fabs(lat) >= 90 || fabs(lon) > 180 || (fabs(lat) < 1e-6 && fabs(lon) < 1e-6)) { reject(id, "invalid position"); return; }
    if (alt < -100 || alt > 50000) { reject(id, "invalid altitude"); return; }
    double sats = -1;
    js_num(js, "sats", &sats);
    if (!strcmp(type, "RS41") && sats < 4) { reject(id, "fewer than 4 satellites"); return; }
    if (!track_ok(serial, t, lat, lon, alt)) { reject(id, "position jump"); return; }
    if (!strcmp(type, "DFM") || !strcmp(type, "PS-15")) aprs_add(js, "DFM", id, model);   /* auto_rx: Type=DFM17, PS15 */
    else aprs_add(js, type, id, sub);
    if (!enabled) return;

    struct timeval now;
    gettimeofday(&now, NULL);
    char trx[40], tdt[40], o[4096], ref[8];
    fmt_time(now.tv_sec + now.tv_usec * 1e-6, trx, sizeof trx);
    fmt_time(t, tdt, sizeof tdt);
    int n = snprintf(o, sizeof o,
        "{\"software_name\":\"%s\",\"software_version\":\"%s\",\"uploader_callsign\":\"%s\","
        "\"time_received\":\"%s\",\"manufacturer\":\"%s\",\"type\":\"%s\",\"serial\":\"%s\","
        "\"frame\":%.0f,\"datetime\":\"%s\",\"lat\":%.5f,\"lon\":%.5f,\"alt\":%.1f",
        UPLOAD_SOFTWARE, UPLOAD_VERSION, callsign, trx, manuf, type, serial, frame, tdt, lat, lon, alt);
    double v, f, afc;
#define ADD(...) do { if (n < (int)sizeof o) n += snprintf(o + n, sizeof o - n, __VA_ARGS__); } while (0)
    if (sub[0]) ADD(",\"subtype\":\"%s\"", sub);
    if (dfmcode[0]) ADD(",\"dfmcode\":\"%s\"", dfmcode);
    if (js_num(js, "vel_h", &v)) ADD(",\"vel_h\":%.1f", v);
    if (js_num(js, "vel_v", &v)) ADD(",\"vel_v\":%.1f", v);
    if (js_num(js, "heading", &v)) ADD(",\"heading\":%.1f", v);
    if (sats >= 0) ADD(",\"sats\":%.0f", sats);   /* M10 too (always 0 there) — as auto_rx does */
    if (js_num(js, "temp", &v) && v > -273) ADD(",\"temp\":%.1f", v);
    if (js_num(js, "humidity", &v) && v >= 0 && v <= 100) ADD(",\"humidity\":%.1f", v);
    if (js_num(js, "pressure", &v) && v >= 0) ADD(",\"pressure\":%.2f", v);
    if (js_num(js, "batt", &v) && v >= 0) ADD(",\"batt\":%.2f", v);
    if (js_num(js, "bt", &v) && v >= 0 && v <= 65535) ADD(",\"burst_timer\":%.0f", v);
    if (js_num(js, "tx_frequency", &v) && v > 0) ADD(",\"tx_frequency\":%.3f", v / 1e3);
    if (js_num(js, "rx_freq", &f) && js_num(js, "afc", &afc)) ADD(",\"frequency\":%.4f", (f + afc) / 1e6);
    if (js_num(js, "snr", &v)) ADD(",\"snr\":%.1f", v);
    /* GPS or UTC — this tells SondeHub what the time is (RS41/M20: GPS, M10/DFM: UTC) */
    if (js_str(js, "ref_datetime", ref, sizeof ref) && (!strcmp(ref, "GPS") || !strcmp(ref, "UTC")))
        ADD(",\"ref_datetime\":\"%s\"", ref);
    if (js_str(js, "ref_position", ref, sizeof ref) && (!strcmp(ref, "GPS") || !strcmp(ref, "MSL")))
        ADD(",\"ref_position\":\"%s\"", ref);
    {
        char b64[1200];
        if (!strcmp(type, "RS41") && rs41_subframe(js, serial, b64, sizeof b64)) ADD(",\"rs41_subframe\":\"%s\"", b64);
    }
    if (st_pos) ADD(",\"uploader_position\":[%.5f,%.5f,%.0f]", st_lat, st_lon, st_alt);
    if (antenna[0]) ADD(",\"uploader_antenna\":\"%s\"", antenna);
    ADD("}");
#undef ADD
    if (n >= (int)sizeof o) return;
    if (up_log) { fprintf(up_log, "%s\n", o); fflush(up_log); }
    if (upload_sondehub) queue_add(o, n);
}

int upload_init(const char *cs, const char *pos, const char *ant, const char *log)
{
    if (!cs || !cs[0]) return 1;           /* disabled */
    if (strlen(cs) >= sizeof callsign || !callsign_ok(cs)) {
        fprintf(stderr, "-C %s: the callsign must be Latin letters and digits (- _ / too), up to %d characters\n",
                cs, (int)sizeof callsign - 1);
        return 0;
    }
    snprintf(callsign, sizeof callsign, "%s", cs);
    if (ant) {
        if (strlen(ant) >= sizeof antenna || !clean(ant)) {
            fprintf(stderr, "-A: up to %d bytes, no \" and \\\n", (int)sizeof antenna - 1);
            return 0;
        }
        snprintf(antenna, sizeof antenna, "%s", ant);
    }
    if (pos) {
        char end;
        if (sscanf(pos, "%lf,%lf,%lf%c", &st_lat, &st_lon, &st_alt, &end) != 3 ||
            fabs(st_lat) > 90 || fabs(st_lon) > 180) {
            fprintf(stderr, "-L %s: expected lat,lon,alt_m in degrees, e.g. 42.0,23.0,600\n", pos);
            return 0;
        }
        st_pos = 1;
    }
    if (log && !(up_log = fopen(log, "a"))) { perror(log); return 0; }
    if (upload_email && (strlen(upload_email) > 100 || !clean(upload_email))) {
        fprintf(stderr, "sondehub_email: up to 100 bytes, no \" and \\\n");
        return 0;
    }
    enabled = 1;
    if (upload_sondehub)
        fprintf(stderr, "sondehub: %s, uploading every %.0f s%s%s\n", callsign, upload_rate,
                log ? ", log: " : "", log ? log : "");
    else fprintf(stderr, "sondehub: %s, only logging to %s (no upload; sondehub = 1 turns it on)\n",
                 callsign, log ? log : "nowhere");
    return 1;
}
