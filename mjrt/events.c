/*
 * mjrt event log: an in-memory ring (served as /dev/mujoco/<scene>/events and
 * inside the state JSON) mirrored to the QNX system logger (slog2info).
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <pthread.h>
#include <sys/slog2.h>

#include "mjrt.h"

static struct {
    uint32_t seq;
    double   sim_time;
    double   wall;
    char     text[MJRT_EVENT_LEN];
} ring[MJRT_EVENTS];

static uint32_t        next_seq = 1;
static pthread_mutex_t ev_lock = PTHREAD_MUTEX_INITIALIZER;
static slog2_buffer_t  slog;
static struct timespec t_start;

void events_init(const char *scene)
{
    static char set_name[64];
    slog2_buffer_set_config_t cfg;

    clock_gettime(CLOCK_MONOTONIC, &t_start);
    snprintf(set_name, sizeof set_name, "mjrt-%s", scene);
    memset(&cfg, 0, sizeof cfg);
    cfg.num_buffers = 1;
    cfg.buffer_set_name = set_name;
    cfg.verbosity_level = SLOG2_INFO;
    cfg.buffer_config[0].buffer_name = "events";
    cfg.buffer_config[0].num_pages = 4;
    if (slog2_register(&cfg, &slog, 0) == -1) {
        slog = NULL;
    }
}

void event(const char *fmt, ...)
{
    char text[MJRT_EVENT_LEN];
    struct timespec now;
    va_list ap;

    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    clock_gettime(CLOCK_MONOTONIC, &now);

    pthread_mutex_lock(&ev_lock);
    uint32_t seq = next_seq++;
    int i = (int)(seq % MJRT_EVENTS);
    ring[i].seq = seq;
    ring[i].sim_time = g.time;
    ring[i].wall = (double)(now.tv_sec - t_start.tv_sec) + 1e-9 * (double)(now.tv_nsec - t_start.tv_nsec);
    memcpy(ring[i].text, text, sizeof text);
    pthread_mutex_unlock(&ev_lock);

    if (slog) {
        slog2f(slog, 0, SLOG2_INFO, "%s", text);
    }
    trace_logf(MJRT_TR_EVENT, "%s", text);
    if (g.cfg.verbose) {
        fprintf(stderr, "mjrt[%s] t=%.3f %s\n", g.cfg.scene, g.time, text);
    }
}

/* Collect the newest <max> events, oldest first. Caller holds ev_lock. */
static int collect(int max, int *idx)
{
    int n = 0;
    uint32_t last = next_seq - 1;
    for (uint32_t s = last; s >= 1 && n < max && n < MJRT_EVENTS; s--) {
        int i = (int)(s % MJRT_EVENTS);
        if (ring[i].seq != s) {
            break;
        }
        idx[n++] = i;
    }
    for (int a = 0, b = n - 1; a < b; a++, b--) {
        int t = idx[a]; idx[a] = idx[b]; idx[b] = t;
    }
    return n;
}

char *events_text(size_t *len)
{
    int idx[MJRT_EVENTS];
    sbuf_t s = {0};
    pthread_mutex_lock(&ev_lock);
    int n = collect(MJRT_EVENTS, idx);
    for (int k = 0; k < n; k++) {
        sb_printf(&s, "#%-5u sim %8.3f s  wall %8.3f s  %s\n",
                  (unsigned)ring[idx[k]].seq, ring[idx[k]].sim_time, ring[idx[k]].wall, ring[idx[k]].text);
    }
    pthread_mutex_unlock(&ev_lock);
    if (!s.p) {
        sb_printf(&s, "(no events)\n");
    }
    *len = s.len;
    return s.p;
}

static void json_escape(char *dst, size_t cap, const char *src)
{
    size_t o = 0;
    for (; *src && o + 7 < cap; src++) {
        unsigned char c = (unsigned char)*src;
        if (c == '"' || c == '\\') {
            dst[o++] = '\\';
            dst[o++] = (char)c;
        } else if (c < 0x20) {
            o += (size_t)snprintf(dst + o, cap - o, "\\u%04x", c);
        } else {
            dst[o++] = (char)c;
        }
    }
    dst[o] = 0;
}

int events_json(char *buf, size_t cap, int max)
{
    int idx[MJRT_EVENTS];
    char esc[2 * MJRT_EVENT_LEN];
    size_t o = 0;

    if (max > MJRT_EVENTS) {
        max = MJRT_EVENTS;
    }
    o += (size_t)snprintf(buf + o, cap - o, "[");
    pthread_mutex_lock(&ev_lock);
    int n = collect(max, idx);
    for (int k = 0; k < n && o < cap; k++) {
        json_escape(esc, sizeof esc, ring[idx[k]].text);
        o += (size_t)snprintf(buf + o, cap - o, "%s{\"seq\":%u,\"t\":%.3f,\"msg\":\"%s\"}",
                              k ? "," : "", (unsigned)ring[idx[k]].seq, ring[idx[k]].sim_time, esc);
    }
    pthread_mutex_unlock(&ev_lock);
    if (o < cap) {
        o += (size_t)snprintf(buf + o, cap - o, "]");
    }
    return (int)(o < cap ? o : cap - 1);
}
