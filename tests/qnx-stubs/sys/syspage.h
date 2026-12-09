/* Stub of QNX <sys/syspage.h>: SYSPAGE_ENTRY(qtime)->cycles_per_sec. */
#ifndef STUB_SYSPAGE_H
#define STUB_SYSPAGE_H
#include <stdint.h>
struct qtime_entry { uint64_t cycles_per_sec; };
extern struct qtime_entry *stub_syspage_qtime;
#define SYSPAGE_ENTRY(e) (stub_syspage_##e)
#endif
