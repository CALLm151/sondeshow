/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * rot.h — antenna rotator (azimuth only) over the hamlib rotctld protocol (see rot.c).
 * Everything except the internal thread is called from the main thread.
 */
#ifndef ROT_H
#define ROT_H

/* host:port of rotctld (NULL/"" = no rotator); pos = "lat,lon[,alt]" of the station;
   tol = threshold in degrees (no turning below it); travel = max s for a turn;
   speed = degrees/s for a rotator without feedback (0 = trust the position from p).
   0 = default. Returns 0 on bad arguments. */
int rot_init(const char *hostport, const char *pos, double tol, double travel, double speed);

int rot_enabled(void);
void rot_auto(int on);               /* pointing by scanning/tracking */
void rot_manual(double az);          /* manual; turns automatic pointing off */
void rot_point(double lat, double lon);  /* automatically towards a point (if enabled) */
int rot_arrived(void);               /* has it reached the target (or no rotator, or travel has passed) */
void rot_frame(const char *json);    /* frame from a sonde: tracking by its position */
double rot_bearing(double lat, double lon);   /* azimuth from the station, degrees */
void rot_tick(void);                 /* main loop: state change -> rot_out_info */
int rot_info(char *s, int cap);      /* "rot":..,"rotok":..,"rotaz":..,"rottgt":..,"rotauto":.. */

void rot_out_info(void);             /* provided by sondeshow.c */

#endif
