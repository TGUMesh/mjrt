/* Stub of QNX <sys/siginfo.h>: SIGEV_PULSE_INIT. */
#ifndef STUB_SIGINFO_H
#define STUB_SIGINFO_H
#include <signal.h>
#define SIGEV_PULSE_INIT(e, coid, prio, code, val) \
    ((e)->sigev_notify = SIGEV_SIGNAL, (void)(coid), (void)(prio), (void)(code), (void)(val))
#endif
