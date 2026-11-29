/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * upload.h — sonde telemetry in the SondeHub format (see upload.c).
 */
#ifndef UPLOAD_H
#define UPLOAD_H

#include "version.h"
#define UPLOAD_SOFTWARE  SONDESHOW_NAME
#define UPLOAD_VERSION   SONDESHOW_VERSION

/* the station; without a callsign uploading is disabled. pos == NULL = no position. log: file for
   the lines that would be uploaded (NULL = nowhere). Returns 0 on bad arguments. */
int upload_init(const char *callsign, const char *pos, const char *antenna, const char *log);

/* JSON line from sonde.c (with rx_freq, afc, rx_time in front); only valid frames go on */
void upload_add(const char *json);

extern double upload_max_age;        /* s: how much the frame's GPS time may differ from the clock */

#endif
