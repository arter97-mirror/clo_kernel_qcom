/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#ifndef __PTP_QCOM_TSC_H__
#define __PTP_QCOM_TSC_H__

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/kobject.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_irq.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/ptp_clock_kernel.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

/* Register offset definitions */
#define TSCSS_TSC_CONTROL_CNTCR			0x0
#define TSCSS_TSC_PIPELINE_STAGES               0x4
#define TSCSS_TSC_CONTROL_CNTCV_LO		0x8
#define TSCSS_TSC_CONTROL_CNTCV_HI		0xC
#define TSCSS_TSC_CONTROL_CNTCV_FRAC		0x10
#define TSCSS_TSC_SLEEP_INCR_VAL_LO		0x24
#define TSCSS_TSC_SLEEP_INCR_VAL_HI		0x28
#define TSCSS_TSC_DRIFT_CORRECT_INCR_VAL	0x2C
#define TSCSS_TSC_DRIFT_CORRECT_DURATION	0x30
#define TSCSS_TSC_DRIFT_CORRECT_DURATION2	0x34
#define TSCSS_TSC_DRIFT_CORRECT_CMD		0x38
#define TSCSS_TSC_DRIFT_CORRECT_CMD2		0x3C
#define TSCSS_TSC_ROLLOVER_VAL			0x3C
#define TSCSS_TSC_SPARE				0x40
#define TSCSS_TSC_OFFSET_LO			0x50
#define TSCSS_TSC_OFFSET_HI			0x54
#define TSCSS_TSC_FUSA_STATUS			0xF50
#define TSCSS_TSC_FUSA_CFG_STAT			0xF54
#define TSCSS_TSC_READ_CNTCV_LO			0x1000
#define TSCSS_TSC_READ_CNTCV_HI			0x1004
#define TSCSS_TSC_HW_PRELOAD_VAL_LO		0x0060
#define TSCSS_TSC_HW_PRELOAD_VAL_HI		0x0064
#define TSCSS_AC_QTMR_FUSA_PARITY		0x41C0

#define TSCSS_TSC_SLICE_ETU_CFG			0x0
#define TSCSS_TSC_SLICE_ETU_STATUS		0x4
#define TSCSS_ETU_SLICE_TSC_TS_LO		0x8
#define TSCSS_ETU_SLICE_TSC_TS_HI		0xC
#define TSCSS_ETU_SLICE_TS_EVENT_TYPE		0x10
#define TSCSS_ETU_SLICE_GCTR_TS_LO		0x20
#define TSCSS_ETU_SLICE_GCTR_TS_HI		0x24
#define TSCSS_ETU_SLICE_FIFO_CLR		0x30
#define TSCSS_ETU_SLICE_SW_TRIG_CFG		0x34
#define TSCSS_ETU_SLICE_TIMER_TRIG_PERIOD	0x38
#define TSCSS_ETU_SLICE_FUSA_STATUS		0xF50
#define MAX_ETU_SLICE				32

#define TSCSS_TSC_TIMER_TSC_SOF_PERIOD		0x0
#define TSCSS_TSC_TIMER_PULSE_WIDTH_REG		0x4
#define TSCSS_TSC_TIMER_PPS			0x8
#define TSCSS_TSC_TIMER_CFG			0xC
#define TSCSS_TSC_TIMER_PHASE_OFFSET		0x10
#define TSCSS_TSC_TIMER_PARITY_STATUS		0xF0
#define TSCSS_TSC_TIMER_FUSA_STATUS		0xF4
#define TSCSS_TIMER_COUNT			16
#define TSCSS_RESOLUTION			4
#define TSCSS_TSC_TIMER_BASE(base, idx, offset) \
			(base + idx * 0x100 + offset)

#define TSCSS_DRIFT_CORR_PPM			1000000L
#define TSCSS_MIN_SUBPERIOD			6
#define INCR_VAL				0x8
#define TSC_PRELOAD_POLLING_DELAY_MS		100
#define NSEC_SHFT				32
#define NSEC_MASK				GENMASK_ULL(31, 0)
#define NSEC					1000000000ULL
#define XO_MHZ					19200000
#define TSCSS_TSC_ETU_SLICE_BASE(reg_base, num, offset) \
			(reg_base + num * 0x1000 + offset)
#define TSC_WRITE_READBACK_RETRIES		2
#define TSC_RESOLUTION				0x4
#define DRIFT_POLL_US				10
#define DRIFT_STATUS				BIT(1)
#define DRIFT_EN				BIT(2)
#define DRIFT_IS_JUMP				BIT(31)
#define DRIFT_SUBPERIOD_MASK			GENMASK(27, 0)

#define DRIFT_DISABLE_TIMEOUT_US					\
	max_t(u64, div_u64((u64)(TSCSS_DRIFT_CORR_PPM / TSCSS_MIN_SUBPERIOD) * \
				 TSC_RESOLUTION, \
				 NSEC_PER_USEC), 1)

/* tsc_fault bitmask — written by safety IRQ handler */
#define TSC_FAULT_READBACK_FAIL			BIT(0)
#define TSC_FAULT_TSC_CSR_PARITY		BIT(1)
#define TSC_FAULT_LOCKSTEP_COUNTER		BIT(2)
#define TSC_FAULT_LOCKSTEP_VALID		BIT(3)
#define TSC_FAULT_ETU_CSR_PARITY		BIT(4)
#define TSC_FAULT_XPU_2D_PARITY			BIT(5)
#define TSC_FAULT_QTMR_FUSA			BIT(6)
#define TSC_FAULT_TIMER_CSR_PARITY		BIT(7)
#define TSC_FAULT_TIMER_PPS_COUNTER		BIT(8)
#define TSC_FAULT_TIMER_PULSE_WIDTH		BIT(9)
#define TSC_FAULT_TIMER_LOCKSTEP_PULSEGEN	BIT(10)

struct tsc_fault_uevent;

struct qcom_etu_slice {
	char name[10];
	struct ptp_clock *ptp_clock;
	void __iomem *etu_baseaddr;
	u64 etu_tsc_timestamp;
	u64 last_sec;
	u64 global_qtimer;
	int extts_enable;
	int extts_irq;
	int extts_index;
	int extts_event_sel;
	int extts_slice_num;
	int extts_event_type;
	u32 etu_tsc_sec;
	u32 etu_tsc_nsec;
	u32 etu_gctr_sec;
	u32 etu_gctr_nsec;
	bool extts_present;
};

struct qcom_ptp_tsc {
	struct device *dev;
	void __iomem *baseaddr;
	void __iomem *etu_baseaddr;
	void __iomem *timer_baseaddr;
	void __iomem *mux_addr;
	struct clk *tsc_cfg_ahb_clk;
	struct clk *tsc_cntr_clk;
	struct clk *tsc_etu_clk;
	struct ptp_clock *ptp_clock;
	struct ptp_clock_info ptp_clock_info;
	struct qcom_etu_slice etu_slice[MAX_ETU_SLICE];
	int pps_enable;
	int total_etu_cnt;
	u32 pulse_gen_ref_cnt;
	bool tsc_nsec_update;
	bool tsc_hw_preload;
	bool frame_pulse_gen;
	struct mutex reg_lock;
	struct delayed_work tsc_preload_poll_work;
	struct tsc_fault_uevent *fault_uevent;
	u32 configured_slice_mask;
	int fusa_irq;
};

void tsc_write_readback(struct qcom_ptp_tsc *timer, void __iomem *address, u32 regval, u32 rb_mask);

void qcom_tsc_notify_fault(struct qcom_ptp_tsc *timer, u32 fault_mask);

int ptp_qcom_fusa_tsc_init(struct platform_device *tsc_pdev);
void ptp_qcom_fusa_tsc_exit(struct platform_device *tsc_pdev);

#endif
