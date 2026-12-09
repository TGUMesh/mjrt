/* Stub of QNX <secpol/secpol.h>: secpol_resmgr_attach() as documented for SDP 8.0. */
#ifndef STUB_SECPOL_H
#define STUB_SECPOL_H
#include <stdbool.h>
#include <stdint.h>
#include <sys/iofunc.h>
typedef struct secpol_file secpol_file_t;
int secpol_resmgr_attach(secpol_file_t *handle, struct _dispatch *dpp, struct _resmgr_attr *attr,
                         const char *path, enum _file_type file_type, unsigned flags,
                         const struct _resmgr_connect_funcs *connect_funcs,
                         const struct _resmgr_io_funcs *io_funcs, iofunc_attr_t *iofunc_attr,
                         bool *perms_set);
int secpol_transition_type(secpol_file_t *handle, const char *name, uint32_t flags);
#endif
