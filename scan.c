/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * scan.c — cycling through the sondes flying nearby.
 *
 * Every 5 minutes (SondeHub asks not to query more often) the list of sondes heard by other
 * receivers in the last age minutes within a radius around the station is fetched:
 *   GET https://api.v2.sondehub.org/sondes?lat=..&lon=..&distance=<m>&last=<s>
 * (with the curl program as a separate process; the position is rounded to 0.1°).
 *
 * The frequencies are visited in turn — by frequency, or with a rotator by azimuth (from the biggest gap
 * between the sondes, alternately in one and the other direction: the antenna does not jump from end to end):
 *   - tuning, sondes in NFM, only the decoder for the type from SondeHub (no detector);
 *     with a rotator — the antenna towards the last known position of the sonde;
 *   - the times are counted after the rotator arrives (see rot_arrived);
 *   - nosig s with nothing above the noise around the frequency -> the next one;
 *   - there is a signal: waits for a frame up to dwell s, and while the signal is there — up to EXTEND s;
 *   - frame -> stays while frames keep coming (the rotator tracks the sonde); hold s without a frame -> moves on;
 *     with maxlock > 0 — at most maxlock s after the first frame (so that more sondes are heard),
 *     unless the sonde is falling and is below land m above the station: then it stays to the end (the landing);
 *   - with a rotator: a whole round without any received sonde -> rest s pause (so it does not turn all the time).
 * Horizon: a sonde whose last position is below it does not get into the list (the angle to it — with
 * the effective Earth radius k·R, as the horizon was computed):
 *   - closer than near km — always scanned;
 *   - up to far km — only the terrain is checked (elev_terrain; without it — the ideal horizon 0°),
 *     because from close by the signal passes through the buildings;
 *   - farther — terrain and buildings (elev_build);
 *   - margin degrees below the limit are allowed (inaccuracy, old data from SondeHub, diffraction).
 * Manually changing the frequency/mode from the web interface stops scanning (see sondeshow.c).
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <signal.h>
#include <time.h>
#include <sys/wait.h>
#include "scan.h"
#include "json.h"
#include "rot.h"

#define SETTLE   2.5                 /* s after tuning before the spectrum is looked at */
#define EXTEND   30.0                /* s at most on a frequency with a signal but no frame */
#define SNR_MIN  6.0f                /* dB above the noise = there is a signal */
#define REFRESH  300.0               /* s between requests to SondeHub */
#define RETRY    60.0                /* s after a failed request */
#define MAXRESP  (2 << 20)
#define MAXC     64

static double st_lat, st_lon, st_alt, radius = 300, dwell = 10, age = 30, nosig = 3.5, rest = 120;
static double hold = 30;             /* s without a frame after which reception counts as lost */
static double maxlock;               /* s at most after the first frame; 0 = no limit */
static double land;                  /* m above the station: falling and below it -> stays to the end; 0 = no */
static int have_pos, on;
static float tmask[360], bmask[360]; /* terrain / buildings angle by azimuth, ° */
static int have_t, have_b;
static double kfac = 4.0 / 3, near_km, far_km, margin = 1;
static double hz_lat, hz_lon, hz_alt;  /* the exact antenna position for the horizon (otherwise = position) */
static int have_hzpos;

static struct cand {
    uint32_t freq;
    char type[8];                    /* short decoder name (as in sonde.c) */
    char stype[16], serial[24];      /* as SondeHub gives them */
    double dist, lat, lon, az;       /* km; last position; azimuth from the station */
    double alt, el;                  /* m (NAN = none); elevation angle, ° */
    double hd, haz;                  /* distance and azimuth from the horizon position */
} cand[MAXC], hid[MAXC];             /* hid = below the horizon (only for the picture) */
static int ncand, nhid, cur = -1;
static char heard[MAXC][24];         /* received sondes (serial number), for the picture */
static int nheard;

enum { S_IDLE, S_WAIT, S_LOCK, S_PAUSE };
static int state = S_IDLE;
static double t_tune, t_arr, t_frame, t_fetch = -1e9, t_pause;
static int dir = 1;                  /* scanning direction (with a rotator) */
static int hit;                      /* has a sonde been received in the current round */
static int after_pause;
static int got_list, fetch_err;
static float snr_last = -1;
static int seen;                     /* has there been a signal on the current frequency */
static double t_first;               /* the first frame from the current sonde */
static int landing;                  /* the current sonde is landing -> no maxlock */
static double alt_last = NAN;

/* curl */
static pid_t cpid;
static int cfd = -1;
static char *resp;
static int resp_len;

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* type from SondeHub -> short decoder name or NULL (not supported) */
static const char *map_type(const char *t)
{
    if (!strcmp(t, "RS41")) return "rs41";
    if (!strcmp(t, "M10") || !strcmp(t, "M20")) return "m10";
    if (!strncmp(t, "DFM", 3) || !strcmp(t, "PS-15")) return "dfm";
    if (!strncmp(t, "iMet-5", 6)) return "imet54";
    if (!strcmp(t, "LMS6-403") || !strcmp(t, "LMS6")) return "lms6";
    if (!strcmp(t, "iMS-100") || !strcmp(t, "RS-11G")) return "meisei";
    if (!strncmp(t, "MRZ", 3)) return "mrz";
    if (!strcmp(t, "MTS01")) return "mts01";
    if (!strncmp(t, "CF-06", 5)) return "cf06";
    return NULL;
}

static double dist_km(double la1, double lo1, double la2, double lo2)
{
    double r = M_PI / 180, a = sin((la2 - la1) * r / 2), b = sin((lo2 - lo1) * r / 2);
    double h = a * a + cos(la1 * r) * cos(la2 * r) * b * b;
    return 2 * 6371 * asin(sqrt(h < 1 ? h : 1));
}

/* elevation angle (°) of a point d km away and alt m high from the station; Earth radius k·R */
static double elev_deg(double d, double alt)
{
    double re = kfac * 6371000, t = d * 1000 / re;
    return atan2((re + alt) * cos(t) - (re + hz_alt), (re + alt) * sin(t)) * 180 / M_PI;
}

static double bearing(double la1, double lo1, double la2, double lo2)
{
    double r = M_PI / 180, f1 = la1 * r, f2 = la2 * r, dl = (lo2 - lo1) * r;
    return fmod(atan2(sin(dl) * cos(f2), cos(f1) * sin(f2) - sin(f1) * cos(f2) * cos(dl)) / r + 360, 360);
}

/* distance, azimuth and elevation angle from the antenna (the horizon position) */
static void sky_pos(struct cand *c)
{
    double la = have_hzpos ? hz_lat : st_lat, lo = have_hzpos ? hz_lon : st_lon;
    c->hd = dist_km(la, lo, c->lat, c->lon);
    c->haz = bearing(la, lo, c->lat, c->lon);
    c->el = isfinite(c->alt) ? elev_deg(c->hd, c->alt) : NAN;
}

/* sonde at d km, azimuth az, angle el: is it above the horizon (with the margin) */
static int visible(double d, double az, double el)
{
    if (d < near_km) return 1;
    int i = (int)lround(az) % 360;
    double lim = have_t ? tmask[i] : 0;
    if (have_b && d >= far_km && bmask[i] > lim) lim = bmask[i];
    return el >= lim - margin;
}

static int parse360(const char *s, float *m)
{
    int n = 0;
    for (const char *p = s;; ) {
        char *e;
        p += strspn(p, " \t");
        double v = strtod(p, &e);
        if (e == p || !isfinite(v) || v < -90 || v > 90 || n >= 360) return 0;
        m[n++] = (float)v;
        p = e + strspn(e, " \t");
        if (!*p) break;
        if (*p++ != ',') return 0;
    }
    return n == 360;
}

int scan_horizon(const char *pos, const char *terrain, const char *build, double k, double near, double far, double marg)
{
    if (pos && sscanf(pos, "%lf,%lf,%lf", &hz_lat, &hz_lon, &hz_alt) != 3) return 0;
    if (pos && (fabs(hz_lat) > 90 || fabs(hz_lon) > 180 || hz_alt < -500 || hz_alt > 9000)) return 0;
    if (pos) have_hzpos = 1;
    else hz_alt = st_alt;
    if (terrain && !(have_t = parse360(terrain, tmask))) return 0;
    if (build && !(have_b = parse360(build, bmask))) return 0;
    if (k > 0) kfac = k;
    if (near > 0) near_km = near;
    if (far > 0) far_km = far;
    if (marg >= 0) margin = marg;
    return kfac >= 0.5 && kfac <= 4 && near_km <= 1000 && far_km <= 1000 && margin <= 30;
}

static int was_heard(const char *ser)
{
    for (int i = 0; i < nheard && i < MAXC; i++)
        if (!strcmp(heard[i], ser)) return 1;
    return 0;
}

int scan_init(const char *pos, double radius_km, double dwell_s, double age_min, double nosig_s, double pause_s)
{
    if (radius_km > 0) radius = radius_km;
    if (dwell_s > 0) dwell = dwell_s;
    if (age_min > 0) age = age_min;
    if (nosig_s > 0) nosig = nosig_s;
    if (pause_s >= 0) rest = pause_s;
    if (radius > 1000 || dwell < 3 || dwell > 120 || age > 24 * 60 || nosig < 1 || nosig > 300 || rest > 3600) return 0;
    if (pos && sscanf(pos, "%lf,%lf", &st_lat, &st_lon) == 2) have_pos = 1;
    if (pos && sscanf(pos, "%*f,%*f,%lf", &st_alt) != 1) st_alt = 0;
    return 1;
}

int scan_lock(double hold_s, double max_s, double land_m)
{
    if (hold_s > 0) hold = hold_s;
    if (max_s > 0) maxlock = max_s;
    if (land_m > 0) land = land_m;
    return hold >= 5 && hold <= 600 && (!maxlock || (maxlock >= 10 && maxlock <= 3600)) && land <= 40000;
}

int scan_enabled(void) { return on; }

static void tune_cur(void)
{
    if (cur < 0 || cur >= ncand) { state = S_IDLE; return; }
    rot_point(cand[cur].lat, cand[cur].lon);
    scan_out_tune(cand[cur].freq, cand[cur].type);
    state = S_WAIT;
    t_tune = t_arr = now_s();
    snr_last = -1;
    seen = 0;
    scan_out_info();
}

static void next(void)
{
    if (!ncand) { cur = -1; state = S_IDLE; scan_out_info(); return; }
    int c, wrap = 0, d = dir, rot = rot_enabled();
    if (cur < 0 || cur >= ncand) { c = 0; d = 1; }
    else if (rot) {                        /* back and forth by azimuth */
        c = cur + d;
        if (c < 0 || c >= ncand) { d = -d; c = ncand > 1 ? cur + d : cur; wrap = 1; }
    } else {
        c = cur + 1;
        if (c >= ncand) { c = 0; wrap = 1; }
    }
    if (wrap && rot && !hit && rest > 0 && !after_pause) {
        state = S_PAUSE;                   /* stays on the last frequency while pausing */
        t_pause = now_s();
        scan_out_info();
        return;
    }
    if (wrap) hit = 0;
    cur = c;
    dir = d;
    tune_cur();
}

int scan_enable(int en)
{
    if (en && !have_pos) return 0;
    if (en == on) return 1;
    on = en;
    if (on) {
        state = S_IDLE;
        cur = -1;
        if (now_s() - t_fetch > REFRESH) t_fetch = -1e9;   /* when started: a new list if it is old */
        else next();
    } else state = S_IDLE;
    scan_out_info();
    return 1;
}

void scan_frame(const char *js)
{
    if (!on || state == S_IDLE) return;
    double t = now_s();
    if (t - t_tune < 2) return;            /* may be from the buffer of the previous frequency */
    t_frame = t;
    hit = 1;
    int ch = 0;
    struct cand *c = &cand[cur];
    if (state != S_LOCK) {
        state = S_LOCK;
        t_first = t;
        landing = 0;
        alt_last = NAN;
        ch = 1;
        if (!was_heard(c->serial)) snprintf(heard[nheard++ % MAXC], sizeof heard[0], "%s", c->serial);
    }
    double alt, v, la, lo;
    if (!js_true(js, "nofix") && js_num(js, "lat", &la) && js_num(js, "lon", &lo) && js_num(js, "alt", &alt)
        && fabs(la) <= 90 && fabs(lo) <= 180 && (la || lo) && alt > -500 && alt < 60000) {
        c->lat = la;                       /* for the picture: the current position */
        c->lon = lo;
        c->alt = alt;
        c->dist = dist_km(st_lat, st_lon, la, lo);
        c->az = rot_bearing(la, lo);
        sky_pos(c);
    }
    if (land > 0 && !landing && !js_true(js, "nofix") && js_num(js, "alt", &alt) && alt > -500 && alt < 60000) {
        /* falling: vel_v from the decoder, otherwise by the change in altitude between frames */
        int down = js_num(js, "vel_v", &v) ? v < -1 : isfinite(alt_last) && alt < alt_last - 2;
        if (down && alt - st_alt < land) {
            landing = 1;
            ch = 1;
            fprintf(stderr, "scan: %s is falling, %.0f m above the station — staying to the end\n", c->serial, alt - st_alt);
        }
        alt_last = alt;
    }
    if (ch) scan_out_info();
}

/* ------------------------------------------------------------ list from SondeHub */

static void fetch_start(void)
{
    char url[256];
    snprintf(url, sizeof url, "https://api.v2.sondehub.org/sondes?lat=%.1f&lon=%.1f&distance=%.0f&last=%.0f",
             st_lat, st_lon, radius * 1000, age * 60);
    int p[2];
    if (pipe2(p, O_CLOEXEC) < 0) return;
    pid_t pid = fork();
    if (pid == 0) {
        dup2(p[1], 1);
        int nul = open("/dev/null", O_WRONLY);
        if (nul >= 0) dup2(nul, 2);
        close_range(3, ~0U, 0);
        execlp("curl", "curl", "-s", "-f", "--compressed", "-m", "30", "-A", "sondeshow", url, (char *)NULL);
        _exit(127);
    }
    close(p[1]);
    if (pid < 0) { close(p[0]); return; }
    fcntl(p[0], F_SETFL, O_NONBLOCK);
    cpid = pid;
    cfd = p[0];
    resp_len = 0;
    if (!resp) resp = malloc(MAXRESP + 1);
}

static int cand_cmp(const void *a, const void *b)
{
    const struct cand *x = a, *y = b;
    if (rot_enabled() && x->az != y->az) return x->az < y->az ? -1 : 1;
    return x->freq < y->freq ? -1 : x->freq > y->freq;
}

static void parse_list(void)
{
    struct cand nc[MAXC], nh[MAXC];
    int n = 0, below = 0;
    resp[resp_len] = 0;
    const char *end, *dict = js_next_obj(resp, &end);
    if (!dict) { fetch_err = 1; return; }
    char obj[8192];
    for (const char *p = dict + 1, *o; n < MAXC && (o = js_next_obj(p, &end)); p = end) {
        size_t len = end - o;
        if (len >= sizeof obj) continue;
        memcpy(obj, o, len);
        obj[len] = 0;
        char t[16], ser[24];
        double f = 0, la, lo;
        if (!js_str(obj, "type", t, sizeof t) || !js_str(obj, "serial", ser, sizeof ser)) continue;
        if (!js_num(obj, "tx_frequency", &f) && !js_num(obj, "frequency", &f)) continue;
        if (!js_num(obj, "lat", &la) || !js_num(obj, "lon", &lo)) continue;
        const char *ty = map_type(t);
        if (!ty || f < 24 || f > 1700) continue;
        struct cand c = { .freq = (uint32_t)(lround(f * 1000) * 1000), .dist = dist_km(st_lat, st_lon, la, lo),
                          .lat = la, .lon = lo, .az = rot_bearing(la, lo) };
        if (c.dist > radius) continue;
        double alt;
        c.alt = js_num(obj, "alt", &alt) && alt > -500 && alt < 60000 ? alt : NAN;
        sky_pos(&c);
        snprintf(c.type, sizeof c.type, "%s", ty);
        snprintf(c.stype, sizeof c.stype, "%s", t);
        snprintf(c.serial, sizeof c.serial, "%s", ser);
        if (isfinite(c.el) && !visible(c.hd, c.haz, c.el)) { nh[below++] = c; continue; }
        int dup = 0;                       /* the same frequency (±3 kHz): the closer sonde */
        for (int i = 0; i < n; i++)
            if (labs((long)nc[i].freq - (long)c.freq) <= 3000) {
                if (c.dist < nc[i].dist) nc[i] = c;
                dup = 1;
            }
        if (!dup) nc[n++] = c;
    }
    fprintf(stderr, "scan: %d sondes within %.0f km, %d below the horizon\n", n, radius, below);
    int had = cur >= 0 && cur < ncand;
    struct cand was = had ? cand[cur] : (struct cand){ 0 };
    int keep = had && on && state != S_IDLE;
    if (keep) {                            /* the current one stays, even if it is not in the new list */
        int found = 0;
        for (int i = 0; i < n; i++) found |= nc[i].freq == was.freq;
        if (!found && n < MAXC) nc[n++] = was;
        for (int i = 0; i < below; i++)    /* the one being received is not "below the horizon" in the picture */
            if (nh[i].freq == was.freq) nh[i--] = nh[--below];
    }
    memcpy(hid, nh, below * sizeof nh[0]);
    nhid = below;
    qsort(nc, n, sizeof nc[0], cand_cmp);
    if (rot_enabled() && n > 1) {          /* by azimuth: start after the biggest gap, so as
                                              not to go through it (e.g. north with 350° and 10°) */
        int g = 0;
        double best = -1;
        for (int i = 0; i < n; i++) {
            double gap = i ? nc[i].az - nc[i - 1].az : nc[0].az + 360 - nc[n - 1].az;
            if (gap > best) { best = gap; g = i; }
        }
        for (int i = 0; i < n; i++) cand[i] = nc[(g + i) % n];
    } else
    memcpy(cand, nc, n * sizeof nc[0]);
    ncand = n;
    got_list = 1;
    fetch_err = 0;
    cur = -1;
    for (int i = 0; keep && i < n; i++)
        if (cand[i].freq == was.freq) cur = i;
    if (on && cur < 0) next();             /* otherwise it continues with the current one */
    else scan_out_info();
}

static void fetch_done(int ok)
{
    close(cfd);
    cfd = -1;
    int st = 0;
    if (cpid > 0) { kill(cpid, SIGKILL); waitpid(cpid, &st, 0); }
    cpid = 0;
    if (ok && WIFEXITED(st) && WEXITSTATUS(st) == 0) parse_list();
    else {
        fetch_err = 1;
        t_fetch = now_s() - REFRESH + RETRY;
        fprintf(stderr, "scan: request to SondeHub failed%s\n",
                WIFEXITED(st) && WEXITSTATUS(st) == 127 ? " (no curl program)" : "");
        scan_out_info();
    }
}

int scan_pollfds(struct pollfd *p, int max)
{
    if (cfd < 0 || max < 1) return 0;
    p[0] = (struct pollfd){ .fd = cfd, .events = POLLIN };
    return 1;
}

void scan_poll(const struct pollfd *p, int n)
{
    for (int k = 0; k < n; k++) {
        if (cfd < 0 || p[k].fd != cfd || !p[k].revents) continue;
        for (;;) {
            ssize_t r = read(cfd, resp + resp_len, MAXRESP - resp_len);
            if (r < 0 && errno == EINTR) continue;
            if (r < 0) break;                                  /* EAGAIN */
            if (r == 0) { fetch_done(1); break; }
            resp_len += r;
            if (resp_len >= MAXRESP) { fetch_done(0); break; }
        }
    }
}

/* ------------------------------------------------------------ */

void scan_tick(void)
{
    if (!on) return;
    double t = now_s();
    if (cfd >= 0 && t - t_fetch > 45) fetch_done(0);       /* curl is hanging */
    if (cfd < 0 && t - t_fetch > REFRESH) { t_fetch = t; fetch_start(); }

    if (state == S_PAUSE) {
        if (t - t_pause > rest) { after_pause = 1; next(); after_pause = 0; }
    } else if (state == S_WAIT) {
        if (!rot_arrived()) {                               /* the antenna is still turning */
            if (t - t_arr > 1) scan_out_info();
            t_arr = t;
            return;
        }
        double dt = t - t_arr;
        if (t - t_tune < SETTLE) return;
        float snr = scan_out_snr(cand[cur].freq);
        if (snr < 0) return;                                /* the spectrum is still from the old frequency */
        int changed = (snr >= SNR_MIN) != (snr_last >= SNR_MIN);
        snr_last = snr;
        if (snr >= SNR_MIN) seen = 1;
        /* no signal at all -> quickly on; there was one -> at least dwell, and while it is there — up to EXTEND */
        if ((!seen && dt > nosig) || (seen && dt > dwell && snr < SNR_MIN) || dt > EXTEND) next();
        else if (changed) scan_out_info();
    } else if (state == S_LOCK) {
        if (t - t_frame > hold) {
            fprintf(stderr, "scan: lost %s on %.3f MHz\n", cand[cur].serial, cand[cur].freq / 1e6);
            next();
        } else if (maxlock > 0 && !landing && ncand > 1 && t - t_first > maxlock) {
            fprintf(stderr, "scan: %.0f s on %s, to the next one\n", maxlock, cand[cur].serial);
            next();
        }
    } else if (got_list && ncand) next();
}

int scan_info(char *s, int cap)
{
    char st[160];
    if (!on) st[0] = 0;
    else if (!got_list) snprintf(st, sizeof st, fetch_err ? "SondeHub not answering" : "waiting for the list from SondeHub");
    else if (!ncand && nhid) snprintf(st, sizeof st, "no sondes above the horizon (%d below it)%s", nhid, fetch_err ? " (SondeHub not answering)" : "");
    else if (!ncand) snprintf(st, sizeof st, "no sondes within %.0f km%s", radius, fetch_err ? " (SondeHub not answering)" : "");
    else if (cur < 0 || state == S_IDLE) snprintf(st, sizeof st, nhid ? "%d sondes (%d below the horizon)" : "%d sondes", ncand, nhid);
    else if (state == S_PAUSE)
        snprintf(st, sizeof st, "round finished without a sonde, pause %.0f s", rest - (now_s() - t_pause) > 0 ? rest - (now_s() - t_pause) : 0);
    else {
        struct cand *c = &cand[cur];
        snprintf(st, sizeof st, "%d/%d %.3f %s %s, %.0f km: %s", cur + 1, ncand, c->freq / 1e6, c->stype, c->serial,
                 c->dist, state == S_LOCK ? (landing ? "receiving until landing" : "receiving") : !rot_arrived() ? "turning the antenna" : snr_last < 0 ? "listening" :
                 snr_last >= SNR_MIN ? "signal, waiting for a frame" : "no signal");
    }
    int n = snprintf(s, cap, "\"scan\":%d,\"scanok\":%d,\"scanst\":\"%s\",\"scanlist\":[", on, have_pos, st);
    for (int i = 0; i < ncand && n < cap; i++)
        n += snprintf(s + n, cap - n, "%s[%u,\"%s\",\"%s\",%.0f]", i ? "," : "", cand[i].freq,
                      cand[i].stype, cand[i].serial, cand[i].dist);
    /* for the picture: [azimuth, angle, flags (1 = received, 2 = below the horizon, 4 = current), serial] */
    if (n < cap) n += snprintf(s + n, cap - n, "],\"scansky\":[");
    int k = 0;
    for (int i = 0; i < ncand + nhid && n < cap; i++) {
        struct cand *c = i < ncand ? &cand[i] : &hid[i - ncand];
        if (!isfinite(c->el)) continue;
        int f = (was_heard(c->serial) ? 1 : 0) | (i >= ncand ? 2 : 0) | (i == cur && on && state != S_IDLE ? 4 : 0);
        n += snprintf(s + n, cap - n, "%s[%.1f,%.2f,%d,\"%s\"]", k++ ? "," : "", c->haz, c->el, f, c->serial);
    }
    if (n < cap) n += snprintf(s + n, cap - n, "]");
    return n < cap ? n : cap - 1;
}

int scan_sky(const char *js, double *az, double *el)
{
    double la, lo, alt;
    if (!have_hzpos && !have_pos) return 0;
    if (js_true(js, "nofix") || !js_num(js, "lat", &la) || !js_num(js, "lon", &lo) || !js_num(js, "alt", &alt)
        || fabs(la) > 90 || fabs(lo) > 180 || (!la && !lo) || alt < -500 || alt > 60000) return 0;
    struct cand c = { .lat = la, .lon = lo, .alt = alt };
    sky_pos(&c);
    *az = c.haz;
    *el = c.el;
    return 1;
}

int scan_horizon_json(char *s, int cap)
{
    int n = snprintf(s, cap, "{\"pos\":%d,\"k\":%.3f,\"near\":%.1f,\"far\":%.1f,\"margin\":%.2f",
                     have_hzpos || have_pos, kfac, near_km, far_km, margin);
    for (int w = 0; w < 2 && n < cap; w++) {
        const float *m = w ? bmask : tmask;
        if (!(w ? have_b : have_t)) { n += snprintf(s + n, cap - n, ",\"%c\":null", w ? 'b' : 't'); continue; }
        n += snprintf(s + n, cap - n, ",\"%c\":[", w ? 'b' : 't');
        for (int i = 0; i < 360 && n < cap; i++) n += snprintf(s + n, cap - n, "%s%.2f", i ? "," : "", m[i]);
        if (n < cap) n += snprintf(s + n, cap - n, "]");
    }
    if (n < cap) n += snprintf(s + n, cap - n, "}");
    return n < cap ? n : cap - 1;
}
