/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * rot.c — antenna rotator (azimuth only) over the hamlib rotctld protocol,
 * the way radiosonde_auto_rx uses it (autorx/rotator.py):
 *   a new TCP connection for every command;
 *   "p\n"            -> "<azimuth>\n<elevation>\n"   (the current position)
 *   "P <az> 0.0\n"   -> "RPRT 0\n"                   (turn; elevation always 0)
 *
 * Networking is in a separate thread, so a rotator that does not answer cannot stop the audio and the waterfall.
 * A new target is accepted only if it is more than tol degrees from the current target (no small moves).
 *
 * Rotator without feedback (p returns the last value from P): with speed > 0 (degrees/s) the turn time
 * is computed from the angle along the shortest way, and the shown position is approximate. Starting
 * position — whatever p says at start (the last command); without it the worst case is assumed: 180°.
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <time.h>
#include <pthread.h>
#include <netdb.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include "rot.h"
#include "json.h"

#define TIMEOUT_MS 3000              /* for connecting and for the answer */
#define RESEND     30.0              /* s: repeats P if the target is not reached yet */

static char host[256], port[16];
static double st_lat, st_lon, tol = 10, travel = 90, speed;
static int enabled, have_pos;

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
/* under lock: */
static int automode = 1, have_tgt, tgt_seq, force;
static double tgt, t_tgt;
static int ok, have_az;              /* the rotator answers; the position is known */
static double az;
/* approximate position with speed > 0: moving from est_from to tgt from t_start to t_end */
static int est_known;
static double est_from, t_start, t_end;

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* the shortest difference between two azimuths, 0..180 */
static double adiff(double a, double b)
{
    double d = fmod(fabs(a - b), 360);
    return d > 180 ? 360 - d : d;
}

/* under lock: the approximate azimuth now (speed > 0); -1 = unknown */
static double est_now(void)
{
    if (!est_known) return -1;
    if (!have_tgt) return est_from;
    double t = now_s();
    if (t >= t_end) return tgt;
    double d = fmod(tgt - est_from + 540, 360) - 180;      /* -180..180, the shortest way */
    double m = (t - t_start) * speed;
    if (m > fabs(d)) m = fabs(d);
    return fmod(est_from + (d < 0 ? -m : m) + 360, 360);
}

/* under lock: new target */
static void set_target(double b)
{
    double t = now_s();
    if (speed > 0) {
        double from = est_now(), d = from < 0 ? 180 : adiff(from, b);
        est_from = from < 0 ? b : from;
        t_start = t;
        t_end = t + d / speed + 1;           /* +1 s: the command reaches the rotator within 1 s */
        est_known = 1;
    }
    tgt = b;
    have_tgt = 1;
    tgt_seq++;
    t_tgt = t;
}

double rot_bearing(double lat, double lon)
{
    double r = M_PI / 180, f1 = st_lat * r, f2 = lat * r, dl = (lon - st_lon) * r;
    double b = atan2(sin(dl) * cos(f2), cos(f1) * sin(f2) - sin(f1) * cos(f2) * cos(dl)) / r;
    return fmod(b + 360, 360);
}

/* ------------------------------------------------------------ rotctld */

/* sends cmd, reads the answer up to want lines (or RPRT); returns the length or -1 */
static int rotctld(const char *cmd, char *rep, int cap, int want)
{
    struct addrinfo hints = { .ai_socktype = SOCK_STREAM }, *ai;
    if (getaddrinfo(host, port, &hints, &ai)) return -1;
    int fd = socket(ai->ai_family, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
    if (fd < 0) { freeaddrinfo(ai); return -1; }
    int r = connect(fd, ai->ai_addr, ai->ai_addrlen);
    freeaddrinfo(ai);
    struct pollfd p = { .fd = fd, .events = POLLOUT };
    if (r < 0 && errno != EINPROGRESS) goto fail;
    if (r < 0) {
        int e = 0;
        socklen_t l = sizeof e;
        if (poll(&p, 1, TIMEOUT_MS) != 1 || getsockopt(fd, SOL_SOCKET, SO_ERROR, &e, &l) || e) goto fail;
    }
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
    if (send(fd, cmd, strlen(cmd), MSG_NOSIGNAL) != (ssize_t)strlen(cmd)) goto fail;
    int n = 0;
    double t0 = now_s();
    p.events = POLLIN;
    while (n < cap - 1) {
        int left = TIMEOUT_MS - (int)((now_s() - t0) * 1000);
        if (left <= 0 || poll(&p, 1, left) != 1) break;
        ssize_t k = recv(fd, rep + n, cap - 1 - n, 0);
        if (k <= 0) break;
        n += k;
        rep[n] = 0;
        int lines = 0;
        for (char *q = rep; (q = strchr(q, '\n')); q++) lines++;
        if (lines >= want || strstr(rep, "RPRT")) break;
    }
    close(fd);
    rep[n] = 0;
    return n;
fail:
    close(fd);
    return -1;
}

static void *rot_thread(void *arg)
{
    (void)arg;
    int sent_seq = -1;
    double t_sent = 0;
    for (;;) {
        char rep[256];
        double a = 0;
        int got = rotctld("p\n", rep, sizeof rep, 2) > 0, known = 0;
        if (got && !strstr(rep, "RPRT")) {
            char *e;
            a = strtod(rep, &e);
            known = e != rep && isfinite(a);
        }
        pthread_mutex_lock(&lock);
        ok = got;
        have_az = known;
        if (known) az = fmod(a + 360, 360);
        if (known && speed > 0 && !est_known && !have_tgt) { est_from = az; est_known = 1; }
        int send_it = 0, seq = tgt_seq;
        double target = tgt;
        if (have_tgt && got) {
            int there = known && adiff(az, tgt) <= tol;
            if (seq != sent_seq) send_it = force || !there;
            else if (!there && now_s() - t_sent > RESEND) send_it = 1;
            if (seq != sent_seq && !send_it) sent_seq = seq;   /* already there */
        }
        force = 0;
        pthread_mutex_unlock(&lock);
        if (send_it && !isfinite(target)) send_it = 0;     /* never P nan */
        if (send_it) {
            char cmd[64];
            snprintf(cmd, sizeof cmd, "P %.1f 0.0\n", target);
            int r = rotctld(cmd, rep, sizeof rep, 1);
            if (r > 0 && strstr(rep, "RPRT 0")) { sent_seq = seq; t_sent = now_s(); }
            else fprintf(stderr, "rotator: P %.1f -> %s\n", target, r < 0 ? "no connection" : rep);
        }
        usleep(1000000);
    }
    return NULL;
}

/* ------------------------------------------------------------ */

int rot_init(const char *hp, const char *pos, double t, double tr, double sp)
{
    if (t > 0) tol = t;
    if (tr > 0) travel = tr;
    if (sp > 0) speed = sp;
    if (tol > 90 || travel > 600 || speed > 90) return 0;
    if (pos && sscanf(pos, "%lf,%lf", &st_lat, &st_lon) == 2) have_pos = 1;
    if (!hp || !hp[0]) return 1;
    const char *c = strrchr(hp, ':');
    if (!c || c == hp || (size_t)(c - hp) >= sizeof host || !c[1] || strlen(c + 1) >= sizeof port) return 0;
    snprintf(host, sizeof host, "%.*s", (int)(c - hp), hp);
    snprintf(port, sizeof port, "%s", c + 1);
    enabled = 1;
    pthread_t th;
    pthread_create(&th, NULL, rot_thread, NULL);
    pthread_detach(th);
    if (speed > 0) fprintf(stderr, "rotator: rotctld at %s:%s, threshold %.0f°, no feedback: %.1f°/s\n", host, port, tol, speed);
    else fprintf(stderr, "rotator: rotctld at %s:%s, threshold %.0f°\n", host, port, tol);
    return 1;
}

int rot_enabled(void) { return enabled; }

void rot_auto(int on)
{
    pthread_mutex_lock(&lock);
    automode = on;
    pthread_mutex_unlock(&lock);
    rot_out_info();
}

void rot_manual(double a)
{
    if (!enabled || !isfinite(a)) return;
    pthread_mutex_lock(&lock);
    automode = 0;
    set_target(fmod(fmod(a, 360) + 360, 360));
    force = 1;
    pthread_mutex_unlock(&lock);
    rot_out_info();
}

void rot_point(double lat, double lon)
{
    if (!enabled || !have_pos) return;
    double b = rot_bearing(lat, lon);
    if (!isfinite(b)) return;
    pthread_mutex_lock(&lock);
    int set = automode && (!have_tgt || adiff(b, tgt) > tol);
    if (set) set_target(b);
    pthread_mutex_unlock(&lock);
    if (set) rot_out_info();
}

int rot_arrived(void)
{
    if (!enabled) return 1;
    pthread_mutex_lock(&lock);
    int there = speed > 0 ? now_s() >= t_end : have_az && adiff(az, tgt) <= tol;
    int r = !have_tgt || there || now_s() - t_tgt > travel || !ok;
    pthread_mutex_unlock(&lock);
    return r;
}

void rot_frame(const char *js)
{
    double lat, lon;
    if (!enabled || js_true(js, "nofix") || !js_num(js, "lat", &lat) || !js_num(js, "lon", &lon)) return;
    if (fabs(lat) >= 90 || fabs(lon) > 180 || (fabs(lat) < 1e-6 && fabs(lon) < 1e-6)) return;
    rot_point(lat, lon);
}

/* under lock: the shown position (approximate with speed > 0); -1 = unknown */
static double shown_az(void)
{
    if (speed > 0 && est_known) return est_now();
    return have_az ? az : -1;
}

void rot_tick(void)
{
    static int last_ok = -1;
    static double last_az = -999, last_t;
    if (!enabled) return;
    double t = now_s();
    if (t - last_t < 0.5) return;            /* while turning: up to 2 updates a second */
    pthread_mutex_lock(&lock);
    double a = shown_az();
    int ch = ok != last_ok || (a < 0) != (last_az < 0) || (a >= 0 && adiff(a, last_az) >= 1);
    last_ok = ok; last_az = a;
    pthread_mutex_unlock(&lock);
    if (ch) { last_t = t; rot_out_info(); }
}

int rot_info(char *s, int cap)
{
    pthread_mutex_lock(&lock);
    int n = snprintf(s, cap, "\"rot\":%d,\"rotok\":%d,\"rotauto\":%d,\"rotaz\":", enabled, ok, automode);
    double a = shown_az();
    n += a >= 0 ? snprintf(s + n, n < cap ? cap - n : 0, "%.1f", a) : snprintf(s + n, n < cap ? cap - n : 0, "null");
    n += snprintf(s + n, n < cap ? cap - n : 0, ",\"rottgt\":");
    n += have_tgt ? snprintf(s + n, n < cap ? cap - n : 0, "%.1f", tgt) : snprintf(s + n, n < cap ? cap - n : 0, "null");
    pthread_mutex_unlock(&lock);
    return n < cap ? n : cap - 1;
}
