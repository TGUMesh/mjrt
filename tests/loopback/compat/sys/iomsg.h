/*
 * Minimal stand-in for QNX's <sys/iomsg.h>, used only when the loopback tests are
 * built on a non-QNX host: mjrt_proto.h needs the message header type and the
 * private manager-ID base, nothing else. QNX builds use the real header.
 * Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
 */
#ifndef MJRT_LOOPBACK_COMPAT_IOMSG_H
#define MJRT_LOOPBACK_COMPAT_IOMSG_H

#include <stdint.h>

#define _IOMGR_PRIVATE_BASE 0xf000

struct _io_msg {
    uint16_t type;
    uint16_t combine_len;
    uint16_t mgrid;
    uint16_t subtype;
};

#endif
