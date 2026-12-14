/*
 * ctl_lua: runs a controller written in Lua, the language of the mjrt Playground.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 * The code comes from the viewer (mjweb saves it as /data/mjrt/play/controller.lua),
 * so this process treats it as untrusted:
 *   - each load gets a fresh Lua state with only the base, coroutine, math, string
 *     and table libraries: no io, os, package, require, load, loadfile, dofile,
 *     and source text only (no precompiled bytecode);
 *   - at most 16 MB of memory, and a budget of Lua instructions per call, so an
 *     endless loop becomes an error instead of a hang;
 *   - underneath, the same isolation as every mjrt controller: an unprivileged
 *     user, and on images with a security policy the run type with no network
 *     (ctl_common.c).
 * An error stops the code, not the robot: the controller logs the message with its
 * line number to mjrt's event log and sends MJRT_REQ_HOLD, which makes mjrt apply
 * the scene's safe action, until the file changes or the scene is reset.
 *
 * The code defines
 *
 *     function control(s)       -- once per physics tick
 *       -- s.t, s.dt, s.tick, s.safe, s.resets, s.qpos[i], s.qvel[i], s.sensor[i]
 *       return { u1, u2, ... }  -- one number per actuator (a plain number if there is one)
 *     end
 *
 * and optionally init(model), called after each load. model (also a global) holds
 * nq, nv, nu, nsensordata, timestep, ctrl_min[i], ctrl_max[i], and name maps that
 * give 1-based indices: model.qpos[joint], model.qvel[joint], model.actuator[name],
 * model.sensor[name], model.body[name]. print(...) writes to mjrt's event log, at
 * most 5 lines a second.
 *
 * Code that sets the global drives = true can be driven: mjrt then accepts "walk" on the
 * scene's cmd file, the viewer shows its Drive pad, and s.drive holds what is asked for:
 * forward and left (m/s) and turn (rad/s).
 *
 * The file is checked for changes twice a second; new code that fails to load
 * leaves the running code in place.
 */
#include <errno.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/stat.h>
#include <mujoco/mujoco.h>

#include "lua.h"
#include "lauxlib.h"
#include "lualib.h"

#include "ctl_common.h"

#define MEM_LIMIT     (16u << 20)     /* bytes per Lua state */
#define TICK_BUDGET   2000000L        /* Lua instructions per control() call */
#define INIT_BUDGET   50000000L       /* ... for the file itself and init() */
#define HOOK_EVERY    1000            /* instructions between budget checks */
#define CODE_MAX      (64 * 1024)
#define PRINTS_PER_S  5

typedef struct {
    size_t used;
    long   budget, limit;             /* instructions left in this call, and the call's limit */
} sandbox_t;

typedef struct {                      /* heap-allocated: its Lua state points at sb */
    lua_State *L;
    sandbox_t  sb;
    int        state_ref;             /* registry: the table passed to control() */
    int        drives;                /* the code follows s.drive */
} code_t;

static mjrt_client_t c;
static const mjModel *m;
static const char *code_path = "/data/mjrt/play/controller.lua";

/* ------------------------------------------------------------------ event log notes */

/* Queue a line for mjrt's event log; lines from the same tick are joined. */
static void note(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void note(const char *fmt, ...)
{
    char text[MJRT_NOTE_LEN];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    fprintf(stderr, "ctl_lua: %s\n", text);
    if (c.has_note) {
        size_t n = strlen(c.note);
        snprintf(c.note + n, sizeof c.note - n, " | %s", text);
    } else {
        ctl_note(&c, "%s", text);
    }
}

/* ------------------------------------------------------------------ sandbox */

static void *l_alloc(void *ud, void *ptr, size_t osize, size_t nsize)
{
    sandbox_t *sb = ud;
    if (!ptr) {
        osize = 0;                    /* for new blocks osize is a type tag */
    }
    if (nsize == 0) {
        free(ptr);
        sb->used -= osize;
        return NULL;
    }
    if (nsize > osize && sb->used + (nsize - osize) > MEM_LIMIT) {
        return NULL;                  /* Lua raises "not enough memory" */
    }
    void *p = realloc(ptr, nsize);
    if (p) {
        sb->used = sb->used - osize + nsize;
    }
    return p;
}

static void l_hook(lua_State *L, lua_Debug *ar)
{
    (void)ar;
    void *ud;
    lua_getallocf(L, &ud);
    sandbox_t *sb = ud;
    sb->budget -= HOOK_EVERY;
    if (sb->budget < 0) {
        luaL_error(L, "ran too long (over %d million Lua instructions in one call)",
                   (int)(sb->limit / 1000000));
    }
}

static int l_print(lua_State *L)
{
    static struct timespec window;
    static int count, dropped;
    struct timespec now;
    luaL_Buffer b;
    int n = lua_gettop(L);

    luaL_buffinit(L, &b);
    for (int i = 1; i <= n; i++) {
        if (i > 1) {
            luaL_addchar(&b, '\t');
        }
        luaL_tolstring(L, i, NULL);
        luaL_addvalue(&b);
    }
    luaL_pushresult(&b);
    const char *text = lua_tostring(L, -1);

    clock_gettime(CLOCK_MONOTONIC, &now);
    if (now.tv_sec != window.tv_sec) {
        if (dropped) {
            note("lua: (%d more print lines dropped)", dropped);
        }
        window = now;
        count = dropped = 0;
    }
    if (count++ < PRINTS_PER_S) {
        note("lua: %s", text);
    } else {
        dropped++;
    }
    return 0;
}

static void set_index(lua_State *L, const char *field, mjtObj type, int count, const int *adr)
{
    lua_newtable(L);
    for (int i = 0; i < count; i++) {
        const char *name = mj_id2name(m, type, i);
        if (name && *name) {
            lua_pushinteger(L, (adr ? adr[i] : i) + 1);
            lua_setfield(L, -2, name);
        }
    }
    lua_setfield(L, -2, field);
}

static void push_model(lua_State *L)
{
    lua_newtable(L);
    lua_pushinteger(L, m->nq);          lua_setfield(L, -2, "nq");
    lua_pushinteger(L, m->nv);          lua_setfield(L, -2, "nv");
    lua_pushinteger(L, m->nu);          lua_setfield(L, -2, "nu");
    lua_pushinteger(L, m->nsensordata); lua_setfield(L, -2, "nsensordata");
    lua_pushnumber(L, m->opt.timestep); lua_setfield(L, -2, "timestep");
    lua_pushstring(L, m->names);        lua_setfield(L, -2, "name");
    set_index(L, "qpos", mjOBJ_JOINT, (int)m->njnt, m->jnt_qposadr);
    set_index(L, "qvel", mjOBJ_JOINT, (int)m->njnt, m->jnt_dofadr);
    set_index(L, "actuator", mjOBJ_ACTUATOR, (int)m->nu, NULL);
    set_index(L, "sensor", mjOBJ_SENSOR, (int)m->nsensor, m->sensor_adr);
    set_index(L, "body", mjOBJ_BODY, (int)m->nbody, NULL);
    lua_newtable(L);
    lua_newtable(L);
    for (int i = 0; i < m->nu; i++) {
        int limited = m->actuator_ctrllimited[i];
        lua_pushnumber(L, limited ? m->actuator_ctrlrange[2 * i] : -HUGE_VAL);
        lua_rawseti(L, -3, i + 1);
        lua_pushnumber(L, limited ? m->actuator_ctrlrange[2 * i + 1] : HUGE_VAL);
        lua_rawseti(L, -2, i + 1);
    }
    lua_setfield(L, -3, "ctrl_max");
    lua_setfield(L, -2, "ctrl_min");
}

/* Error value on the stack top -> why (the message carries "controller.lua:<line>:"). */
static void take_error(lua_State *L, char *why, size_t n)
{
    snprintf(why, n, "%s", luaL_tolstring(L, -1, NULL));
    lua_settop(L, 0);
}

static void code_free(code_t *code)
{
    if (code) {
        if (code->L) {
            lua_close(code->L);
        }
        free(code);
    }
}

static void budget(code_t *code, long limit)
{
    code->sb.budget = code->sb.limit = limit;
}

static char *read_code(size_t *len, char *why, size_t n)
{
    FILE *f = fopen(code_path, "rb");
    if (!f) {
        snprintf(why, n, "cannot read %s: %s", code_path, strerror(errno));
        return NULL;
    }
    char *text = malloc(CODE_MAX + 1);
    size_t got = text ? fread(text, 1, CODE_MAX + 1, f) : 0;
    fclose(f);
    if (!text || got > CODE_MAX) {
        snprintf(why, n, text ? "controller.lua is larger than 64 KB" : "out of memory");
        free(text);
        return NULL;
    }
    *len = got;
    return text;
}

/* Load the file into a fresh sandbox and run it and init(): the new code, or NULL with why. */
static code_t *code_load(char *why, size_t n)
{
    size_t len = 0;
    char *text = read_code(&len, why, n);
    code_t *code = text ? calloc(1, sizeof *code) : NULL;
    lua_State *L = code ? lua_newstate(l_alloc, &code->sb) : NULL;
    if (!L) {
        if (text) {
            snprintf(why, n, "cannot create a Lua state");
        }
        free(text);
        free(code);
        return NULL;
    }
    code->L = L;
    static const luaL_Reg libs[] = {
        {LUA_GNAME, luaopen_base},     {LUA_COLIBNAME, luaopen_coroutine},
        {LUA_MATHLIBNAME, luaopen_math}, {LUA_STRLIBNAME, luaopen_string},
        {LUA_TABLIBNAME, luaopen_table}, {NULL, NULL},
    };
    for (const luaL_Reg *lib = libs; lib->func; lib++) {
        luaL_requiref(L, lib->name, lib->func, 1);
        lua_pop(L, 1);
    }
    static const char *const removed[] = {"dofile", "loadfile", "load", "require", NULL};
    for (int i = 0; removed[i]; i++) {
        lua_pushnil(L);
        lua_setglobal(L, removed[i]);
    }
    lua_getglobal(L, "string");
    lua_pushnil(L);
    lua_setfield(L, -2, "dump");
    lua_pop(L, 1);
    lua_pushcfunction(L, l_print);
    lua_setglobal(L, "print");
    push_model(L);
    lua_setglobal(L, "model");
    lua_gc(L, LUA_GCGEN, 0, 0);       /* short collections: it runs at 500 Hz */

    /* the table handed to control(): reused every tick */
    lua_newtable(L);
    lua_newtable(L); lua_setfield(L, -2, "qpos");
    lua_newtable(L); lua_setfield(L, -2, "qvel");
    lua_newtable(L); lua_setfield(L, -2, "sensor");
    lua_newtable(L); lua_setfield(L, -2, "drive");
    code->state_ref = luaL_ref(L, LUA_REGISTRYINDEX);

    budget(code, INIT_BUDGET);
    lua_sethook(L, l_hook, LUA_MASKCOUNT, HOOK_EVERY);
    int rc = luaL_loadbufferx(L, text, len, "=controller.lua", "t");
    free(text);
    if (rc != LUA_OK || lua_pcall(L, 0, 0, 0) != LUA_OK) {
        take_error(L, why, n);
        code_free(code);
        return NULL;
    }
    if (lua_getglobal(L, "control") != LUA_TFUNCTION) {
        snprintf(why, n, "controller.lua defines no function control(s)");
        code_free(code);
        return NULL;
    }
    lua_pop(L, 1);
    if (lua_getglobal(L, "init") == LUA_TFUNCTION) {
        budget(code, INIT_BUDGET);
        lua_getglobal(L, "model");
        if (lua_pcall(L, 1, 0, 0) != LUA_OK) {
            take_error(L, why, n);
            code_free(code);
            return NULL;
        }
    } else {
        lua_pop(L, 1);
    }
    lua_getglobal(L, "drives");
    code->drives = lua_toboolean(L, -1);
    lua_pop(L, 1);
    return code;
}

static void fill_array(lua_State *L, const char *field, const double *v, int count)
{
    if (lua_getfield(L, -1, field) != LUA_TTABLE) {   /* the code replaced it: start over */
        lua_pop(L, 1);
        lua_newtable(L);
        lua_pushvalue(L, -1);
        lua_setfield(L, -3, field);
    }
    for (int i = 0; i < count; i++) {
        lua_pushnumber(L, v[i]);
        lua_rawseti(L, -2, i + 1);
    }
    lua_pop(L, 1);
}

/* One call of control(s). 0 with u[] filled, or -1 with why. */
static int code_control(code_t *code, double *u, char *why, size_t n)
{
    lua_State *L = code->L;
    const mjrt_step_rep_t *r = &c.rep;

    budget(code, TICK_BUDGET);
    lua_settop(L, 0);
    lua_getglobal(L, "control");
    lua_rawgeti(L, LUA_REGISTRYINDEX, code->state_ref);
    lua_pushnumber(L, r->time);                 lua_setfield(L, -2, "t");
    lua_pushnumber(L, m->opt.timestep);         lua_setfield(L, -2, "dt");
    lua_pushinteger(L, (lua_Integer)r->tick);   lua_setfield(L, -2, "tick");
    lua_pushinteger(L, (lua_Integer)r->epoch);  lua_setfield(L, -2, "resets");
    lua_pushboolean(L, (r->status & MJRT_ST_SAFE) != 0); lua_setfield(L, -2, "safe");
    fill_array(L, "qpos", r->qpos, (int)r->nq);
    fill_array(L, "qvel", r->qvel, (int)r->nv);
    fill_array(L, "sensor", r->sensordata, (int)r->nsensordata);
    fill_array(L, "drive", r->drive, 3);

    if (lua_pcall(L, 1, 1, 0) != LUA_OK) {
        take_error(L, why, n);
        return -1;
    }
    int nu = (int)m->nu;
    if (lua_type(L, -1) == LUA_TNUMBER && nu == 1) {
        u[0] = lua_tonumber(L, -1);
    } else if (lua_type(L, -1) == LUA_TTABLE) {
        for (int i = 0; i < nu; i++) {
            if (lua_rawgeti(L, -1, i + 1) != LUA_TNUMBER) {
                snprintf(why, n, "control() returned a table with no number at [%d] (the model has %d actuator%s)",
                         i + 1, nu, nu == 1 ? "" : "s");
                lua_settop(L, 0);
                return -1;
            }
            u[i] = lua_tonumber(L, -1);
            lua_pop(L, 1);
        }
    } else if (nu > 0) {
        snprintf(why, n, "control() must return a table of %d number%s, not %s",
                 nu, nu == 1 ? "" : "s", luaL_typename(L, -1));
        lua_settop(L, 0);
        return -1;
    }
    lua_settop(L, 0);
    return 0;
}

/* ------------------------------------------------------------------ main loop */

static int file_changed(struct stat *last)
{
    struct stat st;
    if (stat(code_path, &st) == -1) {
        return 0;
    }
    int changed = st.st_ino != last->st_ino || st.st_mtime != last->st_mtime || st.st_size != last->st_size;
    *last = st;
    return changed;
}

int main(int argc, char **argv)
{
    const char *scene = "playground";
    const char *model_path = "/data/mjrt/play/model.xml";
    int prio = 30, cpu = -1, wait_ms = 0, opt;
    char err[1024] = "", why[MJRT_NOTE_LEN] = "";

    while ((opt = getopt(argc, argv, "n:m:f:p:c:w:")) != -1) {
        switch (opt) {
        case 'n': scene = optarg; break;
        case 'm': model_path = optarg; break;
        case 'f': code_path = optarg; break;
        case 'p': prio = atoi(optarg); break;
        case 'c': cpu = atoi(optarg); break;
        case 'w': wait_ms = atoi(optarg); break;
        default:
            fprintf(stderr, "usage: ctl_lua [-n scene] [-m model.xml] [-f controller.lua] [-p prio] [-c cpu] [-w settle_ms]\n");
            return EXIT_FAILURE;
        }
    }
    mjLogConfig log_cfg = mju_getLogConfig();
    log_cfg.logto_file = 0;
    mju_setLogConfig(log_cfg);

    /* The model mjrt runs, for the names the code can use. mjrt only ever puts a model
     * there that MuJoCo compiled (mjrt_reload in mjrt/main.c). */
    m = mj_loadXML(model_path, NULL, err, sizeof err);
    if (!m) {
        fprintf(stderr, "ctl_lua: cannot load %s: %s\n", model_path, err);
        return EXIT_FAILURE;
    }
    double *u = calloc((size_t)(m->nu ? m->nu : 1), sizeof(double));

    struct stat seen;
    memset(&seen, 0, sizeof seen);
    file_changed(&seen);
    code_t *code = code_load(why, sizeof why);
    int ok = code != NULL;

    ctl_rt_setup("ctl_lua", prio, cpu);
    ctl_settle("ctl_lua", wait_ms);
    if (ctl_open(&c, scene) != 0) {
        return EXIT_FAILURE;
    }
    if (c.rep.nq != (uint32_t)m->nq || c.rep.nv != (uint32_t)m->nv || c.rep.nu != (uint32_t)m->nu) {
        fprintf(stderr, "ctl_lua: mjrt serves a different model than %s\n", model_path);
        return EXIT_FAILURE;
    }
    if (ok) {
        note("ctl_lua up: %s, running controller.lua", LUA_RELEASE);
    } else {
        note("lua error: %s", why);
    }
    uint32_t epoch = c.rep.epoch;
    unsigned long loops = 0;

    for (;;) {
        ctl_handle_faults(&c, "ctl_lua");

        /* new code: about twice a second; after an error, a reset retries the file */
        int retry = !ok && c.rep.epoch != epoch;
        epoch = c.rep.epoch;
        if ((++loops % 250 == 0 && file_changed(&seen)) || retry) {
            code_t *fresh = code_load(why, sizeof why);
            if (fresh) {
                code_free(code);
                code = fresh;
                ok = 1;
                note("lua: new code loaded");
            } else {
                note("lua error: %s%s", why, ok ? " (still running the previous code)" : "");
            }
        }

        int rc;
        if (ok) {
            ctl_compute_begin(&c);
            int crc = code_control(code, u, why, sizeof why);
            ctl_compute_end(&c);
            if (crc != 0) {
                ok = 0;
                note("lua error: %s", why);
                rc = ctl_hold(&c);
            } else {
                c.drives = code->drives;
                rc = ctl_step(&c, u, (int)m->nu);
            }
        } else {
            rc = ctl_hold(&c);
        }
        if (rc != 0) {
            fprintf(stderr, "ctl_lua: step failed: %s\n", strerror(errno));
            return EXIT_FAILURE;
        }
    }
}
