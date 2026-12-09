/* Stub of QNX <sys/iofunc.h>. */
#ifndef STUB_IOFUNC_H
#define STUB_IOFUNC_H
#include <sys/types.h>
#include <sys/stat.h>
struct _iofunc_attr;
struct _iofunc_ocb;
#ifndef IOFUNC_ATTR_T
#define IOFUNC_ATTR_T struct _iofunc_attr
#endif
#ifndef IOFUNC_OCB_T
#define IOFUNC_OCB_T struct _iofunc_ocb
#endif
#define RESMGR_HANDLE_T IOFUNC_ATTR_T
#define RESMGR_OCB_T IOFUNC_OCB_T
#include <sys/dispatch.h>
typedef struct _iofunc_attr { mode_t mode; uid_t uid; gid_t gid; off_t nbytes; ino_t inode; } iofunc_attr_t;
typedef struct _iofunc_ocb { IOFUNC_ATTR_T *attr; int32_t ioflag; off_t offset; uint16_t sflag, flags; } iofunc_ocb_t;
void iofunc_func_init(unsigned nconnect, resmgr_connect_funcs_t *connect, unsigned nio, resmgr_io_funcs_t *io);
void iofunc_attr_init(iofunc_attr_t *attr, mode_t mode, iofunc_attr_t *dattr, void *info);
int  iofunc_open(resmgr_context_t *ctp, io_open_t *msg, iofunc_attr_t *attr, iofunc_attr_t *dattr, void *info);
int  iofunc_ocb_attach(resmgr_context_t *ctp, io_open_t *msg, IOFUNC_OCB_T *ocb, IOFUNC_ATTR_T *attr,
                       const resmgr_io_funcs_t *io_funcs);
int  iofunc_ocb_detach(resmgr_context_t *ctp, IOFUNC_OCB_T *ocb);
int  iofunc_read_verify(resmgr_context_t *ctp, io_read_t *msg, IOFUNC_OCB_T *ocb, int *nonblock);
int  iofunc_write_verify(resmgr_context_t *ctp, io_write_t *msg, IOFUNC_OCB_T *ocb, int *nonblock);
int  iofunc_unblock_default(resmgr_context_t *ctp, io_pulse_t *msg, IOFUNC_OCB_T *ocb);
#endif
