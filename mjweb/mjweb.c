/*
 * mjweb: serves the mjrt viewer and bridges browsers to /dev/mujoco.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 *
 * Deliberately boring: one thread, poll(), plain POSIX file I/O on the
 * /dev/mujoco files. It runs at normal priority; the physics thread never
 * waits for it (readers get a snapshot copied under a short lock).
 *
 *   GET  /                              viewer (static files from -r root)
 *   GET  /api/scenes                    ["cartpole","quadruped"]
 *   GET  /api/s/<scene>/<file>          contents of /dev/mujoco/<scene>/<file>
 *   GET  /api/s/<scene>/stream[?hz=30]  server-sent events, one "state" per frame
 *   POST /api/s/<scene>/cmd             body written to /dev/mujoco/<scene>/cmd
 *   POST /api/s/<scene>/push/<body>     body written to /dev/mujoco/<scene>/push/<body>
 *   GET  /api/play/model.xml            the Playground's model, as mjrt runs it
 *   PUT  /api/play/model.xml            saved as model.next.xml: "reload" on the playground's
 *                                       cmd file makes mjrt check it and switch to it
 *   GET  /api/play/controller.lua       the Playground's controller code
 *   PUT  /api/play/controller.lua       saved; ctl_lua picks it up within half a second
 *
 * The two PUTs place code that runs on this target, so they are accepted only from
 * 127.0.0.1: through the SSH tunnel the README uses (ssh -L 8080:127.0.0.1:8080), or
 * from the target itself. From anywhere else they get 403 (docs/SECURITY.md).
 */
#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/utsname.h>

#define MAX_CONN      64
#define IN_MAX        (48 * 1024)      /* request line, headers and body */
#define PLAY_MAX      (32 * 1024)      /* a Playground file */
#define OUT_BACKLOG   (512 * 1024)     /* drop SSE frames for clients this far behind */

static const char *web_root = "/data/mjrt/web";
static const char *mj_root = "/dev/mujoco";
static const char *play_dir = "/data/mjrt/play";

typedef struct {
    int    fd;
    char   in[IN_MAX];
    size_t in_len;
    char  *out;
    size_t out_len, out_off, out_cap;
    int    close_when_done;
    int    sse;                 /* streaming state frames */
    char   scene[64];
    int    hz;
    double next_frame;
} conn_t;

static conn_t conns[MAX_CONN];

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + 1e-9 * (double)ts.tv_nsec;
}

static void out_append(conn_t *c, const void *data, size_t n)
{
    if (c->out_len + n > c->out_cap) {
        size_t cap = c->out_cap ? c->out_cap : 4096;
        while (cap < c->out_len + n) cap *= 2;
        char *p = realloc(c->out, cap);
        if (!p) {
            c->close_when_done = 1;
            return;
        }
        c->out = p;
        c->out_cap = cap;
    }
    memcpy(c->out + c->out_len, data, n);
    c->out_len += n;
}

static void out_printf(conn_t *c, const char *fmt, ...)
{
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n > 0) out_append(c, buf, (size_t)n < sizeof buf ? (size_t)n : sizeof buf - 1);
}

static void respond(conn_t *c, int code, const char *reason, const char *type, const void *body, size_t len)
{
    out_printf(c, "HTTP/1.1 %d %s\r\nContent-Type: %s\r\nContent-Length: %zu\r\n"
                  "Cache-Control: no-store\r\nConnection: close\r\n\r\n", code, reason, type, len);
    if (len) out_append(c, body, len);
    c->close_when_done = 1;
}

static void respond_text(conn_t *c, int code, const char *reason, const char *text)
{
    respond(c, code, reason, "text/plain; charset=utf-8", text, strlen(text));
}

static void respond_errno(conn_t *c, int e)
{
    char msg[160];
    snprintf(msg, sizeof msg, "%s\n", strerror(e));
    switch (e) {
    case ENOENT: respond_text(c, 404, "Not Found", msg); break;
    case EINVAL: respond_text(c, 400, "Bad Request", msg); break;
    case EACCES:
    case EPERM:  respond_text(c, 403, "Forbidden", msg); break;
    case EBUSY:
    case EAGAIN:
    case ESRCH:  respond_text(c, 409, "Conflict", msg); break;
    case ENOTSUP: respond_text(c, 501, "Not Implemented", msg); break;
    default:     respond_text(c, 500, "Internal Server Error", msg); break;
    }
}

static int valid_name(const char *s)
{
    if (!*s || strlen(s) > 63 || s[0] == '.') return 0;
    for (; *s; s++) {
        if (!isalnum((unsigned char)*s) && *s != '_' && *s != '-' && *s != '.') return 0;
    }
    return 1;
}

/* Read a whole file (or /dev/mujoco node) into a malloc'd buffer. */
static char *slurp(const char *path, size_t *len, int *err)
{
    int fd = open(path, O_RDONLY);
    if (fd == -1) {
        *err = errno;
        return NULL;
    }
    size_t cap = 8192, n = 0;
    char *buf = malloc(cap);
    for (;;) {
        if (!buf) {
            *err = ENOMEM;
            close(fd);
            return NULL;
        }
        ssize_t r = read(fd, buf + n, cap - n);
        if (r < 0) {
            *err = errno;
            free(buf);
            close(fd);
            return NULL;
        }
        if (r == 0) break;
        n += (size_t)r;
        if (n == cap) {
            cap *= 2;
            char *p = realloc(buf, cap);
            if (!p) free(buf);
            buf = p;
        }
    }
    close(fd);
    *len = n;
    return buf;
}

static const char *mime(const char *path)
{
    const char *dot = strrchr(path, '.');
    if (!dot) return "application/octet-stream";
    if (!strcmp(dot, ".html")) return "text/html; charset=utf-8";
    if (!strcmp(dot, ".js"))   return "text/javascript; charset=utf-8";
    if (!strcmp(dot, ".css"))  return "text/css; charset=utf-8";
    if (!strcmp(dot, ".json")) return "application/json";
    if (!strcmp(dot, ".svg"))  return "image/svg+xml";
    if (!strcmp(dot, ".png"))  return "image/png";
    if (!strcmp(dot, ".ico"))  return "image/x-icon";
    if (!strcmp(dot, ".woff2"))return "font/woff2";
    if (!strcmp(dot, ".txt"))  return "text/plain; charset=utf-8";
    return "application/octet-stream";
}

static void serve_static(conn_t *c, const char *url)
{
    char path[512];
    if (strstr(url, "..")) {
        respond_text(c, 400, "Bad Request", "bad path\n");
        return;
    }
    snprintf(path, sizeof path, "%s%s", web_root, strcmp(url, "/") ? url : "/index.html");
    size_t len = 0;
    int err = 0;
    char *body = slurp(path, &len, &err);
    if (!body) {
        respond_errno(c, err);
        return;
    }
    respond(c, 200, "OK", mime(path), body, len);
    free(body);
}

static void api_scenes(conn_t *c)
{
    char json[2048];
    size_t o = 0;
    DIR *dir = opendir(mj_root);
    o += (size_t)snprintf(json + o, sizeof json - o, "[");
    if (dir) {
        struct dirent *de;
        int first = 1;
        while ((de = readdir(dir)) != NULL && o < sizeof json - 80) {
            if (de->d_name[0] == '.' || !valid_name(de->d_name)) continue;
            o += (size_t)snprintf(json + o, sizeof json - o, "%s\"%s\"", first ? "" : ",", de->d_name);
            first = 0;
        }
        closedir(dir);
    }
    o += (size_t)snprintf(json + o, sizeof json - o, "]");
    respond(c, 200, "OK", "application/json", json, o);
}

/* What the viewer shows in its header: the OS that is actually serving it. */
static void api_system(conn_t *c)
{
    struct utsname u;
    char json[512];
    if (uname(&u) == -1) {
        respond_errno(c, errno);
        return;
    }
    int n = snprintf(json, sizeof json,
                     "{\"sysname\":\"%s\",\"release\":\"%s\",\"version\":\"%s\",\"machine\":\"%s\",\"nodename\":\"%s\",\"mock\":false}",
                     u.sysname, u.release, u.version, u.machine, u.nodename);
    respond(c, 200, "OK", "application/json", json, (size_t)n < sizeof json ? (size_t)n : sizeof json - 1);
}

static void api_read(conn_t *c, const char *scene, const char *file)
{
    static const char *allowed[] = {"info", "model.json", "state", "qpos", "qvel", "ctrl",
                                    "sensordata", "stats", "events", "bodies", "env", "ctl", NULL};
    int ok = 0;
    for (int i = 0; allowed[i]; i++) ok |= !strcmp(file, allowed[i]);
    if (!ok) {
        respond_text(c, 404, "Not Found", "no such file\n");
        return;
    }
    char path[256];
    snprintf(path, sizeof path, "%s/%.63s/%.63s", mj_root, scene, file);
    size_t len = 0;
    int err = 0;
    char *body = slurp(path, &len, &err);
    if (!body) {
        respond_errno(c, err);
        return;
    }
    int json = !strcmp(file, "state") || !strcmp(file, "model.json");
    respond(c, 200, "OK", json ? "application/json" : "text/plain; charset=utf-8", body, len);
    free(body);
}

static void api_write(conn_t *c, const char *path, const char *body, size_t len)
{
    int fd = open(path, O_WRONLY);
    if (fd == -1) {
        respond_errno(c, errno);
        return;
    }
    ssize_t w = write(fd, body, len);
    int e = errno;
    close(fd);
    if (w < 0) {
        respond_errno(c, e);
        return;
    }
    out_printf(c, "HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n");
    c->close_when_done = 1;
}

static int from_loopback(const conn_t *c)
{
    struct sockaddr_in peer;
    socklen_t len = sizeof peer;
    return getpeername(c->fd, (struct sockaddr *)&peer, &len) == 0 && peer.sin_family == AF_INET &&
           ntohl(peer.sin_addr.s_addr) == INADDR_LOOPBACK;
}

/* The Playground's two files, in play_dir (-P). Fixed names only. */
static void api_play(conn_t *c, const char *method, const char *name, const char *body, size_t len)
{
    int is_model = !strcmp(name, "model.xml");
    if (!is_model && strcmp(name, "controller.lua") != 0) {
        respond_text(c, 404, "Not Found", "the Playground has model.xml and controller.lua\n");
        return;
    }
    char path[512], tmp[512];
    if (!strcmp(method, "GET")) {
        snprintf(path, sizeof path, "%s/%s", play_dir, name);
        size_t n = 0;
        int err = 0;
        char *text = slurp(path, &n, &err);
        if (!text) {
            respond_errno(c, err);
            return;
        }
        respond(c, 200, "OK", "text/plain; charset=utf-8", text, n);
        free(text);
        return;
    }
    if (strcmp(method, "PUT") != 0) {
        respond_text(c, 405, "Method Not Allowed", "GET or PUT\n");
        return;
    }
    if (!from_loopback(c)) {
        respond_text(c, 403, "Forbidden",
                     "the Playground takes code only from 127.0.0.1 (open the viewer through the SSH tunnel)\n");
        return;
    }
    if (len > PLAY_MAX) {
        respond_text(c, 413, "Payload Too Large", "a Playground file may be at most 32 KB\n");
        return;
    }
    /* write a temporary file, then rename: readers never see half a file */
    snprintf(path, sizeof path, "%s/%s", play_dir, is_model ? "model.next.xml" : "controller.lua");
    snprintf(tmp, sizeof tmp, "%s/.%s.tmp", play_dir, name);
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd == -1) {
        respond_errno(c, errno);
        return;
    }
    ssize_t w = write(fd, body, len);
    int e = errno;
    if (close(fd) == -1 && w >= 0) {
        w = -1;
        e = errno;
    }
    if (w != (ssize_t)len || rename(tmp, path) == -1) {
        e = w != (ssize_t)len ? (w < 0 ? e : EIO) : errno;
        unlink(tmp);
        respond_errno(c, e);
        return;
    }
    out_printf(c, "HTTP/1.1 204 No Content\r\nConnection: close\r\n\r\n");
    c->close_when_done = 1;
}

static void start_sse(conn_t *c, const char *scene, const char *query)
{
    int hz = 30;
    const char *q = query ? strstr(query, "hz=") : NULL;
    if (q) hz = atoi(q + 3);
    if (hz < 1) hz = 1;
    if (hz > 120) hz = 120;
    snprintf(c->scene, sizeof c->scene, "%.63s", scene);
    c->sse = 1;
    c->hz = hz;
    c->next_frame = now_s();
    out_printf(c, "HTTP/1.1 200 OK\r\nContent-Type: text/event-stream\r\nCache-Control: no-store\r\n"
                  "Connection: keep-alive\r\nX-Accel-Buffering: no\r\n\r\nretry: 1000\n\n");
}

static void handle_request(conn_t *c, char *method, char *url, const char *body, size_t body_len)
{
    char *query = strchr(url, '?');
    if (query) *query++ = '\0';

    if (strncmp(url, "/api/", 5) != 0) {
        if (strcmp(method, "GET")) respond_text(c, 405, "Method Not Allowed", "GET only\n");
        else serve_static(c, url);
        return;
    }
    if (!strcmp(url, "/api/scenes")) {
        api_scenes(c);
        return;
    }
    if (!strcmp(url, "/api/system")) {
        api_system(c);
        return;
    }
    if (!strncmp(url, "/api/play/", 10)) {
        api_play(c, method, url + 10, body, body_len);
        return;
    }
    /* /api/s/<scene>/<rest> */
    if (strncmp(url, "/api/s/", 7) != 0) {
        respond_text(c, 404, "Not Found", "unknown endpoint\n");
        return;
    }
    char *scene = url + 7;
    char *rest = strchr(scene, '/');
    if (!rest) {
        respond_text(c, 404, "Not Found", "missing file\n");
        return;
    }
    *rest++ = '\0';
    if (!valid_name(scene)) {
        respond_text(c, 400, "Bad Request", "bad scene name\n");
        return;
    }
    char path[256];
    if (!strcmp(method, "GET")) {
        if (!strcmp(rest, "stream")) start_sse(c, scene, query);
        else if (valid_name(rest)) api_read(c, scene, rest);
        else respond_text(c, 400, "Bad Request", "bad file name\n");
    } else if (!strcmp(method, "POST")) {
        if (!strcmp(rest, "cmd")) {
            snprintf(path, sizeof path, "%s/%.63s/cmd", mj_root, scene);
            api_write(c, path, body, body_len);
        } else if (!strncmp(rest, "push/", 5) && valid_name(rest + 5)) {
            snprintf(path, sizeof path, "%s/%.63s/push/%.63s", mj_root, scene, rest + 5);
            api_write(c, path, body, body_len);
        } else {
            respond_text(c, 404, "Not Found", "unknown endpoint\n");
        }
    } else {
        respond_text(c, 405, "Method Not Allowed", "GET or POST\n");
    }
}

/* Returns 1 when a full request was handled. */
static int try_parse(conn_t *c)
{
    c->in[c->in_len] = '\0';
    char *end = strstr(c->in, "\r\n\r\n");
    if (!end) {
        if (c->in_len >= IN_MAX - 1) respond_text(c, 413, "Payload Too Large", "request too large\n");
        return c->in_len >= IN_MAX - 1;
    }
    size_t header_len = (size_t)(end - c->in) + 4;
    size_t content_length = 0;
    for (char *h = strstr(c->in, "\r\n"); h && h < end; h = strstr(h + 2, "\r\n")) {
        if (!strncasecmp(h + 2, "Content-Length:", 15)) {
            content_length = (size_t)strtoul(h + 17, NULL, 10);
            break;
        }
    }
    if (content_length > IN_MAX - 1 - header_len) {
        respond_text(c, 413, "Payload Too Large", "body too large\n");
        return 1;
    }
    if (c->in_len < header_len + content_length) return 0;

    char method[8] = "", url[512] = "";
    if (sscanf(c->in, "%7s %511s", method, url) != 2) {
        respond_text(c, 400, "Bad Request", "bad request line\n");
        return 1;
    }
    char *body = c->in + header_len;
    body[content_length] = '\0';           /* in[] has room: in_len < IN_MAX */
    handle_request(c, method, url, body, content_length);
    return 1;
}

static void close_conn(conn_t *c)
{
    close(c->fd);
    free(c->out);
    memset(c, 0, sizeof *c);
    c->fd = -1;
}

static void send_frames(double t)
{
    /* One snapshot per scene per round, shared by every client watching it. */
    char last_scene[64] = "";
    char *frame = NULL;
    size_t frame_len = 0;

    for (int i = 0; i < MAX_CONN; i++) {
        conn_t *c = &conns[i];
        if (c->fd < 0 || !c->sse || t < c->next_frame) continue;
        c->next_frame += 1.0 / c->hz;
        if (c->next_frame < t) c->next_frame = t + 1.0 / c->hz;
        if (c->out_len - c->out_off > OUT_BACKLOG) continue;          /* slow client: skip */
        if (strcmp(last_scene, c->scene) != 0) {
            char path[256];
            int err = 0;
            free(frame);
            snprintf(path, sizeof path, "%s/%s/state", mj_root, c->scene);
            frame = slurp(path, &frame_len, &err);
            snprintf(last_scene, sizeof last_scene, "%s", c->scene);
            while (frame && frame_len && (frame[frame_len - 1] == '\n' || frame[frame_len - 1] == '\r')) frame_len--;
        }
        if (frame) {
            out_append(c, "data: ", 6);
            out_append(c, frame, frame_len);
            out_append(c, "\n\n", 2);
        } else {
            out_printf(c, "event: gone\ndata: {}\n\n");
        }
    }
    free(frame);
}

int main(int argc, char **argv)
{
    int port = 8080, opt;
    while ((opt = getopt(argc, argv, "p:r:d:P:")) != -1) {
        switch (opt) {
        case 'p': port = atoi(optarg); break;
        case 'r': web_root = optarg; break;
        case 'd': mj_root = optarg; break;
        case 'P': play_dir = optarg; break;
        default:
            fprintf(stderr, "usage: mjweb [-p port] [-r web_root] [-d /dev/mujoco] [-P play_dir]\n");
            return EXIT_FAILURE;
        }
    }
    signal(SIGPIPE, SIG_IGN);

    int ls = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof sa);
    sa.sin_family = AF_INET;
    sa.sin_port = htons((uint16_t)port);
    sa.sin_addr.s_addr = htonl(INADDR_ANY);
    if (ls < 0 || bind(ls, (struct sockaddr *)&sa, sizeof sa) < 0 || listen(ls, 16) < 0) {
        perror("mjweb: listen");
        return EXIT_FAILURE;
    }
    fcntl(ls, F_SETFL, fcntl(ls, F_GETFL) | O_NONBLOCK);
    for (int i = 0; i < MAX_CONN; i++) conns[i].fd = -1;
    fprintf(stderr, "mjweb: http://0.0.0.0:%d  (web root %s, scenes in %s)\n", port, web_root, mj_root);

    struct pollfd pfd[MAX_CONN + 1];
    int map[MAX_CONN + 1];
    for (;;) {
        int n = 0;
        pfd[n].fd = ls;
        pfd[n].events = POLLIN;
        map[n++] = -1;
        double t = now_s(), wake = t + 1.0;
        for (int i = 0; i < MAX_CONN; i++) {
            conn_t *c = &conns[i];
            if (c->fd < 0) continue;
            pfd[n].fd = c->fd;
            pfd[n].events = POLLIN | (c->out_len > c->out_off ? POLLOUT : 0);
            map[n++] = i;
            if (c->sse && c->next_frame < wake) wake = c->next_frame;
        }
        int timeout = (int)((wake - t) * 1000.0);
        if (timeout < 0) timeout = 0;
        if (poll(pfd, (nfds_t)n, timeout) < 0 && errno != EINTR) {
            perror("mjweb: poll");
            return EXIT_FAILURE;
        }

        for (int k = 0; k < n; k++) {
            if (map[k] == -1) {
                if (!(pfd[k].revents & POLLIN)) continue;
                for (;;) {
                    int fd = accept(ls, NULL, NULL);
                    if (fd < 0) break;
                    int slot = -1;
                    for (int i = 0; i < MAX_CONN; i++) if (conns[i].fd < 0) { slot = i; break; }
                    if (slot < 0) { close(fd); continue; }
                    fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
                    memset(&conns[slot], 0, sizeof conns[slot]);
                    conns[slot].fd = fd;
                }
                continue;
            }
            conn_t *c = &conns[map[k]];
            if (c->fd < 0) continue;
            if (pfd[k].revents & (POLLERR | POLLHUP | POLLNVAL)) {
                close_conn(c);
                continue;
            }
            if ((pfd[k].revents & POLLIN) && !c->sse && !c->close_when_done) {
                ssize_t r = read(c->fd, c->in + c->in_len, IN_MAX - 1 - c->in_len);
                if (r <= 0) {
                    close_conn(c);
                    continue;
                }
                c->in_len += (size_t)r;
                try_parse(c);
            } else if ((pfd[k].revents & POLLIN) && c->sse) {
                char sink[256];
                if (read(c->fd, sink, sizeof sink) <= 0) {      /* browser went away */
                    close_conn(c);
                    continue;
                }
            }
            if ((pfd[k].revents & POLLOUT) && c->out_len > c->out_off) {
                ssize_t w = write(c->fd, c->out + c->out_off, c->out_len - c->out_off);
                if (w < 0 && errno != EAGAIN) {
                    close_conn(c);
                    continue;
                }
                if (w > 0) c->out_off += (size_t)w;
                if (c->out_off == c->out_len) {
                    c->out_off = c->out_len = 0;
                    if (c->close_when_done) close_conn(c);
                }
            }
        }
        send_frames(now_s());
    }
}
