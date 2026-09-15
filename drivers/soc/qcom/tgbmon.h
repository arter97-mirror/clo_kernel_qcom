/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * All rights reserved.
 */


#ifndef _TGBMON_H
#define _TGBMON_H

#include <linux/types.h>

/*
 * tgbmon_event - Telemetry event for rail monitoring
 *
 * Rail ID Mapping:
 *   0 : GFX0
 *   1 : NSP0
 *   2 : NSP1
 *   3 : NSP2
 *   4 : NSP3
 *
 * irq_type:
 *   1 : Margin (M)
 *   2 : Zero Margin (ZM)
 *
 * dcvs_mode:
 *   Represents the current DCVS / Operating Level mode.
 *
 * voltage_mv:
 *   Rail voltage in millivolts.
 *
 * temperature:
 *   Rail temperature in degrees Celsius.
 *
 * timestamp_ns:
 *   Event timestamp in nanoseconds.
 */
struct tgbmon_event {
	__u32 rail_id;
	__u32 irq_type;
	__u32 dcvs_mode;
	__u32 voltage_mv;
	__u32 temperature;
	__u32 reserved;
	__u64 timestamp_ns;
};

#endif
