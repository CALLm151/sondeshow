/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * scan.h — cycling through the sondes flying nearby, from the SondeHub list (see scan.c).
 * Everything is called from the main thread.
 */
#ifndef SCAN_H
#define SCAN_H

#include <stdint.h>
#include <poll.h>

#define SCAN_MAXFD 1

/* pos = "lat,lon[,alt]" of the station (scanning does not work without it); radius km; time on a
   frequency with a signal but no frame, s; how recently the sonde must have been heard, min; time on a
   frequency with no signal at all, s (after the rotator arrives); pause after an empty round with a rotator, s.
   0 (or < 0 for pause) = default. Returns 0 on bad arguments. */
int scan_init(const char *pos, double radius_km, double dwell_s, double age_min, double nosig_s, double pause_s);

/* received sonde: hold s without a frame -> lost (30); at most max s after the first frame (0 = no
   limit); land m above the station: falling and below it -> stays until the end (0 = no).
   0 = default. Returns 0 on error. */
int scan_lock(double hold_s, double max_s, double land_m);

/* horizon: pos = "lat,lon,alt" of the antenna (exact, separate from position; NULL = position);
   terrain, build = 360 angles in ° (azimuth 0°…359°, 0 = north, clockwise; NULL = none);
   k = effective Earth radius k·R (as the angles were computed); up to near km — always; up to far km —
   terrain only; farther — buildings too; margin = ° below the limit that are still allowed.
   0 (or < 0 for margin) = default. Returns 0 on error. */
int scan_horizon(const char *pos, const char *terrain, const char *build, double k, double near, double far, double margin);
int scan_horizon_json(char *s, int cap);   /* for GET /horizon */
/* azimuth and elevation angle (°) from the antenna to the position in the decoder frame; 0 = none */
int scan_sky(const char *json, double *az, double *el);

int scan_enable(int on);             /* 0 if not possible (no position) */
int scan_enabled(void);
void scan_frame(const char *json);   /* decoded frame (from sonde.c) */
int scan_info(char *s, int cap);     /* "scan":..,"scanst":"..","scanlist":[..] for /stream info */

int scan_pollfds(struct pollfd *p, int max);
void scan_poll(const struct pollfd *p, int n);
void scan_tick(void);

/* provided by sondeshow.c */
void scan_out_tune(uint32_t freq, const char *type);   /* NFM, sondes, only decoder type */
float scan_out_snr(uint32_t freq);   /* dB above the noise around freq; < 0 = no spectrum yet */
void scan_out_info(void);

#endif
