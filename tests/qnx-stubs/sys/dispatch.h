/* Stub of QNX <sys/dispatch.h> and <sys/resmgr.h>. */
#ifndef STUB_DISPATCH_H
#define STUB_DISPATCH_H
#include <limits.h>
#include <sys/uio.h>
#include <sys/iomsg.h>
typedef struct iovec iov_t;
#define SETIOV(iov, addr, len) ((iov)->iov_base = (void *)(addr), (iov)->iov_len = (len))
typedef struct _dispatch dispatch_t;
typedef struct _resmgr_context {
    rcvid_t rcvid; struct _msg_info info; void *msg; dispatch_t *dpp;
    int id; unsigned tid, msg_max_size; long status; size_t offset, size; iov_t iov[1];
} resmgr_context_t;
typedef union _dispatch_context { resmgr_context_t resmgr_context; } dispatch_context_t;
typedef struct _resmgr_attr { unsigned flags; unsigned nparts_max; unsigned msg_max_size; } resmgr_attr_t;
enum _file_type { _FTYPE_ANY = 0, _FTYPE_FILE = 1 };
#define _RESMGR_FLAG_DIR      0x0100
#define DISPATCH_FLAG_NOLOCK  0x00000001
#define _RESMGR_NOREPLY       ((int)(~0u >> 1) * -1)
#define _RESMGR_NPARTS(n)     (-(n))
#define _IO_SET_READ_NBYTES(c, n)  ((c)->status = (long)(n))
#define _IO_SET_WRITE_NBYTES(c, n) ((c)->status = (long)(n))
#define _RESMGR_CONNECT_NFUNCS 8
#define _RESMGR_IO_NFUNCS      32
#ifndef RESMGR_HANDLE_T
#define RESMGR_HANDLE_T void
#endif
#ifndef RESMGR_OCB_T
#define RESMGR_OCB_T void
#endif
typedef struct _resmgr_connect_funcs {
    unsigned nfuncs;
    int (*open)(resmgr_context_t *ctp, io_open_t *msg, RESMGR_HANDLE_T *handle, void *extra);
} resmgr_connect_funcs_t;
typedef struct _resmgr_io_funcs {
    unsigned nfuncs;
    int (*read)(resmgr_context_t *ctp, io_read_t *msg, RESMGR_OCB_T *ocb);
    int (*write)(resmgr_context_t *ctp, io_write_t *msg, RESMGR_OCB_T *ocb);
    int (*close_ocb)(resmgr_context_t *ctp, void *reserved, RESMGR_OCB_T *ocb);
    int (*unblock)(resmgr_context_t *ctp, io_pulse_t *msg, RESMGR_OCB_T *ocb);
    int (*msg)(resmgr_context_t *ctp, io_msg_t *msg, RESMGR_OCB_T *ocb);
} resmgr_io_funcs_t;
dispatch_t *dispatch_create_channel(int chid, unsigned flags);
int resmgr_attach(dispatch_t *dpp, resmgr_attr_t *attr, const char *path, enum _file_type file_type,
                  unsigned flags, const resmgr_connect_funcs_t *connect_funcs,
                  const resmgr_io_funcs_t *io_funcs, RESMGR_HANDLE_T *handle);
ssize_t resmgr_msgget(resmgr_context_t *ctp, void *msg, size_t size, size_t offset);
#ifndef THREAD_POOL_PARAM_T
#define THREAD_POOL_PARAM_T void
#endif
typedef struct _thread_pool thread_pool_t;
typedef struct _thread_pool_attr {
    dispatch_t *handle;
    THREAD_POOL_PARAM_T *(*block_func)(THREAD_POOL_PARAM_T *ctp);
    void (*unblock_func)(THREAD_POOL_PARAM_T *ctp);
    int (*handler_func)(THREAD_POOL_PARAM_T *ctp);
    THREAD_POOL_PARAM_T *(*context_alloc)(dispatch_t *handle);
    void (*context_free)(THREAD_POOL_PARAM_T *ctp);
    void *attr; unsigned short lo_water, increment, hi_water, maximum;
} thread_pool_attr_t;
thread_pool_t *thread_pool_create(thread_pool_attr_t *attr, unsigned flags);
int thread_pool_start(void *pool);
dispatch_context_t *dispatch_context_alloc(dispatch_t *dpp);
void dispatch_context_free(dispatch_context_t *ctp);
dispatch_context_t *dispatch_block(dispatch_context_t *ctp);
void dispatch_unblock(dispatch_context_t *ctp);
int dispatch_handler(dispatch_context_t *ctp);
#endif
