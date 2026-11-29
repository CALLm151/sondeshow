/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * upload.c — sonde telemetry in the SondeHub format
 * (https://github.com/projecthorus/sondehub-infra/wiki/SondeHub-Telemetry-Format).
 *
 * Frames that pass the filter also go to APRS (aprs.c), if it is enabled.
 * For now they are only written to a log file (one JSON object per line), no network: SondeHub accepts
 * uploads from new software only after comparing such logs from real flights for every type.
 *
 * Only frames that can be trusted get through (the web interface shows everything locally):
 *   - supported type: RS41 and M10/M20 for now (the others once there are samples from real flights);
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
#include "upload.h"
#include "json.h"
#include "aprs.h"

double upload_max_age = 120;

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
    char type[16], id[40], dt[40], sub[32] = "", serial[40];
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
    aprs_add(js, type, id, sub);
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
    /* GPS or UTC — this tells SondeHub what the time is (RS41/M20: GPS, M10: UTC) */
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
    enabled = 1;
    fprintf(stderr, "sondehub: %s, only logging to %s (no upload)\n", callsign, log ? log : "nowhere");
    return 1;
}
