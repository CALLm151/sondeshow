/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * aprs.h — sondes to radiosondy.info over APRS-IS (see aprs.c).
 * Everything except the internal thread is called from the main thread.
 */
#ifndef APRS_H
#define APRS_H

/* user = callsign (may have an SSID, e.g. LZ1ABC-4), pass = APRS-IS passcode for the callsign without SSID;
   server = host:port (NULL = radiosondy.info:14580); rate = s between objects of one sonde
   (min. 30); beacon = min between station beacons (0 = no beacon; needs pos = "lat,lon").
   user NULL/"" = disabled. Returns 0 on bad arguments. */
int aprs_init(const char *user, const char *pass, const char *server, double rate, double beacon, const char *pos);

int aprs_enabled(void);

/* valid frame (already passed the filter in upload.c); type = RS41/M10/M20, id = as from the decoder */
void aprs_add(const char *json, const char *type, const char *id, const char *subtype);

int aprs_info(char *s, int cap);     /* "aprs":..,"aprsok":..,"aprsn":.. */

#endif
