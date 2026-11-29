/*
 * SPDX-License-Identifier: GPL-3.0-or-later
 * Copyright (C) 2026 Momchil Uzunov
 *
 * json.c — minimal JSON reading (see json.h).
 */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "json.h"

/* p points at the opening quote; returns past the closing one (or the end of the string) */
static const char *skip_str(const char *p)
{
    for (p++; *p && *p != '"'; p++)
        if (*p == '\\' && p[1]) p++;
    return *p ? p + 1 : p;
}

const char *js_val(const char *js, const char *key)
{
    size_t n = strlen(key);
    for (const char *p = js; (p = strchr(p, '"')); ) {
        const char *e = skip_str(p);
        if ((size_t)(e - p) == n + 2 && !strncmp(p + 1, key, n)) {
            const char *v = e;
            while (*v == ' ') v++;
            if (*v == ':') {
                v++;
                while (*v == ' ') v++;
                return v;
            }
        }
        p = e;
    }
    return NULL;
}

int js_num(const char *js, const char *key, double *out)
{
    const char *v = js_val(js, key);
    if (!v) return 0;
    char *e;
    double d = strtod(v, &e);
    if (e == v || !isfinite(d)) return 0;
    *out = d;
    return 1;
}

int js_str(const char *js, const char *key, char *out, size_t cap)
{
    const char *v = js_val(js, key);
    if (!v || *v != '"') return 0;
    v++;
    size_t n = strcspn(v, "\"\\");
    if (v[n] != '"' || n >= cap) return 0;
    memcpy(out, v, n);
    out[n] = 0;
    return 1;
}

int js_true(const char *js, const char *key)
{
    const char *v = js_val(js, key);
    return v && !strncmp(v, "true", 4);
}

const char *js_next_obj(const char *p, const char **end)
{
    while (*p && *p != '{') p = *p == '"' ? skip_str(p) : p + 1;
    if (!*p) return NULL;
    const char *s = p;
    int depth = 0;
    while (*p) {
        if (*p == '"') { p = skip_str(p); continue; }
        if (*p == '{') depth++;
        else if (*p == '}' && --depth == 0) { *end = p + 1; return s; }
        p++;
    }
    return NULL;
}
