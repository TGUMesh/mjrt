/* Stub of QNX <sys/trace.h>: user trace events. */
#ifndef STUB_TRACE_H
#define STUB_TRACE_H
#define _NTO_TRACE_USERFIRST 0
#define _NTO_TRACE_USERLAST  1023
int trace_logi(int code, unsigned d1, unsigned d2);
int trace_logf(int code, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#endif
