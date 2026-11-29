/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * json.h — minimal JSON reading (flat objects from the decoders and SondeHub). No memory allocation.
 */
#ifndef JSON_H
#define JSON_H

#include <stddef.h>

/* pointer to the value of "key" (first occurrence, at any level) or NULL */
const char *js_val(const char *js, const char *key);
int js_num(const char *js, const char *key, double *out);
int js_str(const char *js, const char *key, char *out, size_t cap);   /* no escape sequences */
int js_true(const char *js, const char *key);

/* the next object {...} from p on (with those nested in it); *end = past the closing brace.
   NULL if there is none or it is incomplete. */
const char *js_next_obj(const char *p, const char **end);

#endif
