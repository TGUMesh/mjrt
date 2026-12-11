/* Stub of QNX <sys/iomsg.h>: the messages used by mjrt. */
#ifndef STUB_IOMSG_H
#define STUB_IOMSG_H
#include <stdint.h>
#include <sys/types.h>
#include <sys/neutrino.h>
#define _IO_MSG              0x112
#define _IOMGR_PRIVATE_BASE  0xf000
#define _IO_CONNECT_OPEN     1
#define _IO_FLAG_RD          0x00000001
#define _IO_FLAG_WR          0x00000002
#define _IO_XTYPE_NONE       0x00000000
#define _IO_XTYPE_READDIR    0x00000009   /* QNX 8.0: enum _io_msg_xtypes */
#define _IO_XTYPE_MASK       0x000000ff
struct _io_msg     { uint16_t type, combine_len, mgrid, subtype; };
struct _io_read    { uint16_t type, combine_len; uint32_t nbytes; uint32_t xtype; uint32_t zero; };
struct _io_write   { uint16_t type, combine_len; uint32_t nbytes; uint32_t xtype; uint32_t zero; };
struct _io_connect { uint16_t type, subtype; uint32_t file_type; uint16_t reply_max, entry_max;
                     uint32_t key, handle, ioflag, mode; uint16_t sflag, access, zero, path_len;
                     uint8_t eflag, extra_type; uint16_t extra_len; char path[1]; };
typedef union { struct _io_msg i; } io_msg_t;
typedef union { struct _io_read i; } io_read_t;
typedef union { struct _io_write i; } io_write_t;
typedef union { struct _io_connect connect; } io_open_t;
typedef struct _pulse io_pulse_t;
#endif
