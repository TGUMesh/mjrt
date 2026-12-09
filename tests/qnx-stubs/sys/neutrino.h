/* Stub of QNX <sys/neutrino.h>: declarations only, for a host syntax check. */
#ifndef STUB_NEUTRINO_H
#define STUB_NEUTRINO_H
#include <stdint.h>
#include <stddef.h>
#include <sys/types.h>
#include <sys/siginfo.h>
typedef long rcvid_t;
struct _msg_info { uint32_t nd, srcnd; pid_t pid; int32_t tid, chid, scoid, coid; size_t msglen; };
struct _pulse { uint16_t type, subtype; int8_t code; uint8_t zero[3]; union sigval value; int32_t scoid; };
#define _PULSE_CODE_MINAVAIL 0
#define _PULSE_CODE_MAXAVAIL 127
#define _NTO_SIDE_CHANNEL 0x40000000
#define _NTO_TCTL_RUNMASK 4
#define _NTO_CHF_UNBLOCK 0x0002
int  ChannelCreate(unsigned flags);
int  ChannelDestroy(int chid);
int  ConnectAttach(uint32_t nd, pid_t pid, int chid, unsigned index, int flags);
int  ConnectDetach(int coid);
long MsgSend(int coid, const void *smsg, size_t sbytes, void *rmsg, size_t rbytes);
int  MsgReply(rcvid_t rcvid, long status, const void *msg, size_t bytes);
int  MsgError(rcvid_t rcvid, int err);
int  MsgReceivePulse(int chid, void *pulse, size_t bytes, struct _msg_info *info);
int  ThreadCtl(int cmd, void *data);
uint64_t ClockCycles(void);
#endif
