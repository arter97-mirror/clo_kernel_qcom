/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __QCOM_QSH_BRIDGE_H
#define __QCOM_QSH_BRIDGE_H

#include <linux/device.h>
#include <linux/list.h>
#include <linux/types.h>
#include <uapi/linux/qsh_bridge.h>

#define QSH_BRIDGE_RAIL_MAX 8

struct qsh_bridge_device;

/* Per-open-file state. */
struct qsh_bridge_file {
	struct qsh_bridge_device *qsh;
	struct list_head node;
	void **feature_data;
};

struct qsh_bridge_feature_ops {
	u32 feature;
	const char *name;
	int (*init)(struct device *dev, void **data);
	/* open_client and release_client form a per-open resource pair. */
	int (*open_client)(struct device *dev, void *data, void **client_data);
	void (*exit)(struct device *dev, void *data);
	void (*release_client)(struct device *dev, void *data,
			       void **client_data);
	long (*ioctl)(struct device *dev, void *data, void *client_data,
		      struct qsh_bridge_request *request, bool *copy_back);
};

extern const struct qsh_bridge_feature_ops qsh_bridge_regulator_feature_ops;

#endif /* __QCOM_QSH_BRIDGE_H */
