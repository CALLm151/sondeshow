/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * sonde.h — radiosonde decoding for sondeshow (see sonde.c).
 *
 * Everything except sonde_feed is called from the main thread.
 */
#ifndef SONDE_H
#define SONDE_H

#include <stdint.h>
#include <poll.h>

#define SONDE_FS     64000           /* sample rate of the channel that sonde_feed receives */
#define SONDE_MAXFD  10              /* sonde_pollfds adds at most this many fds */

/* finds the decoders in dir (NULL or "" = rs1729/ next to the executable); returns how many */
int sonde_init(const char *dir, const char *argv0);

/* "auto", "all" or short names separated by commas -> mask (0 = nothing known); *autom = auto mode */
int sonde_parse(const char *s, int *autom);

/* state: enabled or not, which types (mask 0 = unchanged), frequencies; starts/stops the processes.
   Changing the frequency or the types puts auto mode back to searching. */
void sonde_config(int enabled, int mask, int autom, uint32_t center, uint32_t tune);

/* IQ channel at SONDE_FS, centred on the tuned frequency (rtl-sdr thread) */
void sonde_feed(const float *iq, int n, uint32_t tune);

/* JSON fields for /stream info, without braces: "decs":...,"dectypes":[...]; returns the length */
int sonde_info(char *s, int cap);

/* the last JSON of decoder i (for new clients); NULL after the last slot */
const char *sonde_last(int i, int *len);

float sonde_afc(void);               /* current RS41 AFC, Hz */
float sonde_offset(void);            /* how far the sonde is from the tuned frequency, Hz (any type; 0 = not known) */

/* main loop: the process fds into poll, then handling the ready ones, then tick once a second */
int sonde_pollfds(struct pollfd *p, int max);
void sonde_poll(const struct pollfd *p, int n);
void sonde_tick(void);

/* provided by sondeshow.c */
void sonde_out_json(const char *s, int n);   /* JSON line to all clients */
void sonde_out_info(void);                   /* state changed -> new info */
float sonde_out_snr(void);                   /* signal-to-noise ratio in the channel, dB; <= -100 = not known */
int sonde_out_sky(const char *s, double *az, double *el);   /* azimuth and elevation from the station; 0 = none */

#endif
