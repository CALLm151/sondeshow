/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * aprs.c — sondes to radiosondy.info over APRS-IS, the way radiosonde_auto_rx does it
 * (autorx/aprs.py; since auto_rx 1.5.10 only radiosondy.info and only a port that does not
 * forward to the general APRS-IS network):
 *   login:   "user <callsign> pass <passcode> vers sondeshow <version>"
 *   sonde:   APRS object named after the sonde (RS41 — the serial number, M10/M20 — as in auto_rx),
 *            comment in the form radiosondy.info parses:
 *            "Clb=<vel_v> t=<temp> h=<RH> p=<pressure> <MHz> Type=<type> ser=<serial> Radiosonde"
 *   station: position with the /` icon (without it the station is not in the radiosondy.info list)
 * The packets are "iGated" by us: <callsign>>APRARX,SONDEGATE,TCPIP,qAR,<callsign>:...
 *
 * Only frames that passed the filter in upload.c are uploaded. A sonde is uploaded after it has been
 * heard at least MINSEEN times, and at most once every rate s (radiosondy.info asks not to send more
 * often) — its last frame. Networking is in a separate thread: a slow server does not stop the audio.
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <errno.h>
#include <unistd.h>
#include <poll.h>
#include <time.h>
#include <pthread.h>
#include <netdb.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include "aprs.h"
#include "upload.h"
#include "json.h"

#define MINSEEN   5                  /* frames before the sonde is uploaded (as in auto_rx) */
#define NSLOT     16
#define RECONNECT 60.0               /* s until a new attempt after a failed connection */
#define IDLE      300.0              /* s with nothing from the server (it sends # every ~20 s) -> new connection */
#define LOGIN_TO  10000              /* ms */

static char user[16], pass[8], host[256], port[16] = "14580";
static double rate = 30, beacon, st_lat, st_lon;
static int enabled, have_pos;

static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
/* under lock: */
static struct slot {
    char obj[10];                    /* object name, padded with spaces to 9 characters */
    char pkt[320];                   /* the last packet (without source and path) */
    int seen, fresh;
    double t_add, t_sent;
} slot[NSLOT];
static int ok, sent;                 /* connected and login accepted; objects uploaded */

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

/* ------------------------------------------------------------ format */

/* "DDMM.MMN" / "DDDMM.MME" and the extra precision character (http://www.aprs.org/datum.txt) */
static void coord(double v, int lon, char *out, size_t cap, char *prec)
{
    double a = fabs(v), m = (a - (int)a) * 60;
    char ms[16];
    snprintf(ms, sizeof ms, "%07.4f", m);        /* "05.1234": 05.12 is shown, 34 -> precision */
    *prec = (char)(lround(atof(ms + 5) / 1.10) + 33);
    snprintf(out, cap, lon ? "%03d%.5s%c" : "%02d%.5s%c", (int)a, ms, lon ? (v < 0 ? 'W' : 'E') : (v > 0 ? 'N' : 'S'));
}

/* the object name as in auto_rx (utils.py generate_aprs_id); 0 = not possible */
static int object_name(const char *js, const char *type, const char *id, char *out)
{
    char n[16] = "";
    if (!strcmp(type, "RS41")) snprintf(n, sizeof n, "%s", id);
    else if (!strcmp(type, "M10")) js_str(js, "aprsid", n, sizeof n);            /* from m10m20mod */
    else if (!strcmp(type, "M20")) {
        char raw[24];
        const char *u, *d = strrchr(id, '-');
        if (!js_str(js, "rawid", raw, sizeof raw) || !(u = strchr(raw, '_')) || strlen(u) < 3 || !d) return 0;
        snprintf(n, sizeof n, "ME%.2s%s", u + 1, d + 1);
    } else if (!strcmp(type, "DFM")) {                   /* "D" + the serial as a number (DFM-06: hex → none) */
        const char *s = id + 4;
        if (strncmp(id, "DFM-", 4) || !*s || strspn(s, "0123456789") != strlen(s)) return 0;
        snprintf(n, sizeof n, "D%ld", strtol(s, NULL, 10));
    }
    size_t l = strlen(n);
    if (!l || l > 9) return 0;
    for (size_t i = 0; i < l; i++)
        if (!((n[i] >= 'A' && n[i] <= 'Z') || (n[i] >= 'a' && n[i] <= 'z') || (n[i] >= '0' && n[i] <= '9'))) return 0;
    memset(out, ' ', 9);
    memcpy(out, n, l);
    out[9] = 0;
    return 1;
}

void aprs_add(const char *js, const char *type, const char *id, const char *sub)
{
    if (!enabled) return;
    char obj[10], dt[40], la[24], lo[24], pa, po;
    double lat, lon, alt, v;
    if (!object_name(js, type, id, obj) || !js_str(js, "datetime", dt, sizeof dt) || strlen(dt) < 19 ||
        !js_num(js, "lat", &lat) || !js_num(js, "lon", &lon) || !js_num(js, "alt", &alt)) return;
    coord(lat, 0, la, sizeof la, &pa);
    coord(lon, 1, lo, sizeof lo, &po);

    char cs[16] = "000/000";         /* course/speed: degrees / knots */
    double hd, vh;
    if (js_num(js, "heading", &hd) && js_num(js, "vel_h", &vh) && hd >= 0 && vh >= 0)
        snprintf(cs, sizeof cs, "%03d/%03d", (int)hd % 1000, (int)(vh * 1.944) % 1000);

    /* the comment: the defaults are as in auto_rx for a missing field */
    double vv = js_num(js, "vel_v", &v) ? v : 0, temp = js_num(js, "temp", &v) && v > -273 ? v : -273,
           rh = js_num(js, "humidity", &v) && v >= 0 ? v : -1, pr = js_num(js, "pressure", &v) && v > 0 ? v : -1;
    char freq[24] = "";
    double f, afc;
    if (js_num(js, "rx_freq", &f) && js_num(js, "afc", &afc)) snprintf(freq, sizeof freq, "%.3f MHz", round((f + afc) / 1e3) / 1e3);
    const char *ser = strncmp(id, type, strlen(type)) || id[strlen(type)] != '-' ? id : id + strlen(type) + 1;

    char pkt[320];
    int n = snprintf(pkt, sizeof pkt, ";%s*%.2s%.2s%.2sh%s/%sO%s/A=%06d Clb=%.1fm/s t=%.1fC h=%.1f%% p=%.1fhPa %s Type=%s ser=%s Radiosonde !w%c%c!",
                     obj, dt + 11, dt + 14, dt + 17, la, lo, cs, (int)(alt / 0.3048), vv, temp, rh, pr, freq,
                     sub && sub[0] ? sub : type, ser, pa, po);   /* auto_rx: Type=RS41-SGP etc. */
    if (n >= (int)sizeof pkt) return;

    pthread_mutex_lock(&lock);
    struct slot *s = NULL, *old = &slot[0];
    for (int i = 0; i < NSLOT && !s; i++)
        if (!strcmp(slot[i].obj, obj)) s = &slot[i];
    if (!s) {                        /* new sonde: in place of the one heard longest ago */
        for (int i = 1; i < NSLOT; i++)
            if (slot[i].t_add < old->t_add) old = &slot[i];
        s = old;
        memset(s, 0, sizeof *s);
        memcpy(s->obj, obj, sizeof obj);
    }
    memcpy(s->pkt, pkt, n + 1);
    s->seen++;
    s->fresh = 1;
    s->t_add = now_s();
    pthread_mutex_unlock(&lock);
}

/* ------------------------------------------------------------ network */

static int sock = -1;
static double t_rx;                  /* last received from the server */

static void drop(const char *why)
{
    if (sock >= 0) { close(sock); sock = -1; }
    pthread_mutex_lock(&lock);
    int was = ok;
    ok = 0;
    pthread_mutex_unlock(&lock);
    if (was) fprintf(stderr, "APRS: connection to %s lost (%s)\n", host, why);
}

static int send_line(const char *s)
{
    size_t n = strlen(s), d = 0;
    while (d < n) {
        struct pollfd p = { .fd = sock, .events = POLLOUT };
        if (poll(&p, 1, 5000) != 1) return 0;
        ssize_t k = send(sock, s + d, n - d, MSG_NOSIGNAL);
        if (k < 0 && (errno == EAGAIN || errno == EINTR)) continue;
        if (k <= 0) return 0;
        d += k;
    }
    return 1;
}

/* reads what is available from the server; 0 = connection closed */
static int drain(char *buf, int cap, int *len)
{
    for (;;) {
        ssize_t k = recv(sock, buf + *len, cap - 1 - *len, MSG_DONTWAIT);
        if (k < 0) return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
        if (k == 0) return 0;
        *len += k;
        buf[*len] = 0;
        t_rx = now_s();
        if (*len >= cap - 1) *len = 0;        /* only server comments — we do not need them */
    }
}

static int connect_login(void)
{
    struct addrinfo hints = { .ai_socktype = SOCK_STREAM }, *ai, *a;
    if (getaddrinfo(host, port, &hints, &ai)) { fprintf(stderr, "APRS: cannot resolve %s\n", host); return 0; }
    for (a = ai; a && sock < 0; a = a->ai_next) {
        sock = socket(a->ai_family, SOCK_STREAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        if (sock < 0) continue;
        int r = connect(sock, a->ai_addr, a->ai_addrlen), e = 0;
        socklen_t l = sizeof e;
        struct pollfd p = { .fd = sock, .events = POLLOUT };
        if (r < 0 && (errno != EINPROGRESS || poll(&p, 1, 10000) != 1 ||
                      getsockopt(sock, SOL_SOCKET, SO_ERROR, &e, &l) || e)) { close(sock); sock = -1; }
    }
    freeaddrinfo(ai);
    if (sock < 0) { fprintf(stderr, "APRS: no connection to %s:%s\n", host, port); return 0; }
    int one = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);

    char l[160], buf[2048] = "";
    snprintf(l, sizeof l, "user %s pass %s vers sondeshow %s\r\n", user, pass, UPLOAD_VERSION);
    if (!send_line(l) || !send_line("#filter p/ZZ\r\n") || !send_line("#filter -t/po\r\n")) { drop("login"); return 0; }
    /* answer: "# logresp <callsign> verified|unverified, server ..." */
    int len = 0;
    double t0 = now_s();
    char *r = NULL;
    while (!r && now_s() - t0 < LOGIN_TO / 1000.0) {
        struct pollfd p = { .fd = sock, .events = POLLIN };
        poll(&p, 1, 500);
        if (!drain(buf, sizeof buf, &len)) break;
        r = strstr(buf, "# logresp");
        if (r && !strchr(r, '\n')) r = NULL;               /* the whole line has not arrived yet */
    }
    if (!r) { fprintf(stderr, "APRS: %s did not answer the login\n", host); close(sock); sock = -1; return 0; }
    if (strstr(r, "unverified")) {
        fprintf(stderr, "APRS: %s did not accept the passcode for %s — packets will be dropped; check aprs_pass\n", host, user);
        close(sock); sock = -1;
        return 0;
    }
    fprintf(stderr, "APRS: connected to %s:%s as %s\n", host, port, user);
    t_rx = now_s();
    pthread_mutex_lock(&lock);
    ok = 1;
    pthread_mutex_unlock(&lock);
    return 1;
}

static int send_pkt(const char *body)
{
    char l[400];
    snprintf(l, sizeof l, "%s>APRARX,SONDEGATE,TCPIP,qAR,%s:%s\r\n", user, user, body);
    if (send_line(l)) return 1;
    drop("sending");
    return 0;
}

static void *aprs_thread(void *arg)
{
    (void)arg;
    double t_try = -1e9, t_beacon = -1e9;
    char buf[2048];
    int len = 0;
    for (;;) {
        double t = now_s();
        if (sock < 0) {
            if (t - t_try < RECONNECT) { usleep(500000); continue; }
            t_try = t;
            if (!connect_login()) continue;
            len = 0;
        }
        struct pollfd p = { .fd = sock, .events = POLLIN };
        poll(&p, 1, 1000);
        if (!drain(buf, sizeof buf, &len)) { drop("server closed"); continue; }
        len = 0;
        t = now_s();
        if (t - t_rx > IDLE) { drop("silent"); continue; }

        if (beacon > 0 && have_pos && t - t_beacon > beacon * 60) {
            char la[24], lo[24], pa, po, b[200];
            coord(st_lat, 0, la, sizeof la, &pa);
            coord(st_lon, 1, lo, sizeof lo, &po);
            snprintf(b, sizeof b, "!%s/%s`sondeshow %s SondeGate !w%c%c!", la, lo, UPLOAD_VERSION, pa, po);
            if (!send_pkt(b)) continue;
            t_beacon = t;
        }
        for (int i = 0; i < NSLOT; i++) {
            char pkt[320];
            pthread_mutex_lock(&lock);
            struct slot *s = &slot[i];
            int go = s->obj[0] && s->fresh && s->seen >= MINSEEN && t - s->t_sent >= rate;
            if (go) { memcpy(pkt, s->pkt, sizeof pkt); s->fresh = 0; s->t_sent = t; }
            pthread_mutex_unlock(&lock);
            if (!go) continue;
            if (!send_pkt(pkt)) break;
            pthread_mutex_lock(&lock);
            sent++;
            pthread_mutex_unlock(&lock);
        }
    }
    return NULL;
}

/* ------------------------------------------------------------ */

int aprs_init(const char *u, const char *pw, const char *server, double r, double b, const char *pos)
{
    if (!u || !u[0]) return 1;
    size_t ul = strlen(u);
    int bad = ul >= sizeof user || ul < 3;
    for (size_t i = 0; i < ul; i++)
        if (!((u[i] >= 'A' && u[i] <= 'Z') || (u[i] >= 'a' && u[i] <= 'z') || (u[i] >= '0' && u[i] <= '9') || u[i] == '-')) bad = 1;
    if (bad) { fprintf(stderr, "aprs_user: callsign of Latin letters and digits, optionally -SSID (e.g. LZ1ABC-4)\n"); return 0; }
    char *e;
    long pc = pw ? strtol(pw, &e, 10) : -1;
    if (!pw || e == pw || *e || pc < 0 || pc > 32767) { fprintf(stderr, "aprs_pass: APRS-IS passcode (a number) for the callsign without SSID\n"); return 0; }
    if (r > 0 && r < 30) { fprintf(stderr, "aprs_rate: at least 30 s (as radiosondy.info asks)\n"); return 0; }
    if (r > 0) rate = r;
    if (b < 0 || b > 1440) { fprintf(stderr, "aprs_beacon: minutes, 0 = no beacon\n"); return 0; }
    beacon = b;
    if (server && server[0]) {
        const char *c = strrchr(server, ':');
        if (!c || c == server || (size_t)(c - server) >= sizeof host || !c[1] || strlen(c + 1) >= sizeof port) {
            fprintf(stderr, "aprs_server: host:port, e.g. radiosondy.info:14580\n");
            return 0;
        }
        snprintf(host, sizeof host, "%.*s", (int)(c - server), server);
        snprintf(port, sizeof port, "%s", c + 1);
    } else snprintf(host, sizeof host, "radiosondy.info");
    if (pos && sscanf(pos, "%lf,%lf", &st_lat, &st_lon) == 2 && fabs(st_lat) <= 90 && fabs(st_lon) <= 180 &&
        !(st_lat == 0 && st_lon == 0)) have_pos = 1;
    if (beacon > 0 && !have_pos) fprintf(stderr, "APRS: no station beacon without position\n");
    snprintf(user, sizeof user, "%s", u);
    for (char *q = user; *q; q++) if (*q >= 'a' && *q <= 'z') *q -= 32;
    snprintf(pass, sizeof pass, "%ld", pc);
    enabled = 1;
    pthread_t th;
    pthread_create(&th, NULL, aprs_thread, NULL);
    pthread_detach(th);
    fprintf(stderr, "APRS: to %s:%s as %s, object every %.0f s%s\n", host, port, user, rate,
            beacon > 0 && have_pos ? ", station beacon" : "");
    return 1;
}

int aprs_enabled(void) { return enabled; }

int aprs_info(char *s, int cap)
{
    pthread_mutex_lock(&lock);
    int n = snprintf(s, cap, "\"aprs\":%d,\"aprsok\":%d,\"aprsn\":%d", enabled, ok, sent);
    pthread_mutex_unlock(&lock);
    return n < cap ? n : cap - 1;
}
