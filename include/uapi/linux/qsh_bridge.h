/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef _LINUX_QSH_BRIDGE_H
#define _LINUX_QSH_BRIDGE_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define QSH_BRIDGE_DEVICE_NAME "qsh_bridge"
#define QSH_BRIDGE_RAIL_NAME_MAX 64

#define QSH_BRIDGE_FEATURE_POWER_RAIL 1U

#define QSH_BRIDGE_POWER_RAIL_OP_LOOKUP 1U
#define QSH_BRIDGE_POWER_RAIL_OP_VOTE   2U
#define QSH_BRIDGE_POWER_RAIL_OP_STATUS 3U

#define QSH_BRIDGE_POWER_RAIL_MODE_OFF 0U
#define QSH_BRIDGE_POWER_RAIL_MODE_LPM 1U
#define QSH_BRIDGE_POWER_RAIL_MODE_NPM 2U
#define QSH_BRIDGE_POWER_RAIL_MODE_RM  3U

struct qsh_bridge_rail_lookup {
	char rail_name[QSH_BRIDGE_RAIL_NAME_MAX];
	__u32 rail_id;
};

struct qsh_bridge_rail_vote {
	__u32 rail_id;
	__u32 mode;
};

struct qsh_bridge_rail_status {
	__u32 rail_id;
	__u32 mode;
	__s32 enabled;
};

struct qsh_bridge_request {
	__u32 feature;
	__u32 operation;
	union {
		struct qsh_bridge_rail_lookup rail_lookup;
		struct qsh_bridge_rail_vote rail_vote;
		struct qsh_bridge_rail_status rail_status;
	} payload;
};

#define QSH_BRIDGE_IOC_MAGIC 'U'
#define QSH_BRIDGE_IOC_REQUEST \
	_IOWR(QSH_BRIDGE_IOC_MAGIC, 0, struct qsh_bridge_request)

#endif /* _LINUX_QSH_BRIDGE_H */
