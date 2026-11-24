// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 *
 * QCOM TSC FUSA module
 */

#define pr_fmt(fmt) "qcom_fusa_tsc: %s: " fmt, __func__

#include "ptp_qcom_tsc.h"

struct tsc_fault_uevent {
	struct work_struct work;
	struct device *dev;
	u32 fault;
};

static void tsc_uevent_work_fn(struct work_struct *w)
{
	struct tsc_fault_uevent *uw = container_of(w, struct tsc_fault_uevent, work);
	u32 fault = uw->fault;
	char fault_str[32];
	char *envp[2];
	int ret;

	if (!fault)
		return;

	scnprintf(fault_str, sizeof(fault_str), "TSCSS_FAULT=0x%08x", fault);
	envp[0] = fault_str;
	envp[1] = NULL;

	ret = kobject_uevent_env(&uw->dev->kobj, KOBJ_CHANGE, envp);
	if (ret)
		pr_err("Failed to send fault uevent: %d\n", ret);

	pr_err("fatal FUSA fault - releasing TSC driver\n");
	device_release_driver(uw->dev);
}

static void qcom_tsc_clear_lockstep_fault(struct qcom_ptp_tsc *timer)
{
	u32 regval;

	regval = readl_relaxed(timer->baseaddr + TSCSS_TSC_FUSA_CFG_STAT);
	regval |= BIT(0);
	tsc_write_readback(timer, timer->baseaddr + TSCSS_TSC_FUSA_CFG_STAT, regval, BIT(0));

	regval &= ~BIT(0);
	tsc_write_readback(timer, timer->baseaddr + TSCSS_TSC_FUSA_CFG_STAT, regval, BIT(0));
}

static void qcom_tsc_clear_timer_fault(struct qcom_ptp_tsc *timer, int idx)
{
	u32 cfg;

	cfg = readl_relaxed(TSCSS_TSC_TIMER_BASE(timer->timer_baseaddr, idx, TSCSS_TSC_TIMER_CFG));

	cfg |= BIT(31);
	tsc_write_readback(timer, TSCSS_TSC_TIMER_BASE(timer->timer_baseaddr, idx,
			   TSCSS_TSC_TIMER_CFG), cfg, BIT(31));

	cfg &= ~BIT(31);
	tsc_write_readback(timer, TSCSS_TSC_TIMER_BASE(timer->timer_baseaddr, idx,
			   TSCSS_TSC_TIMER_CFG), cfg, BIT(31));
}

void qcom_tsc_notify_fault(struct qcom_ptp_tsc *timer, u32 fault)
{
	if (!timer->fault_uevent)
		return;

	timer->fault_uevent->fault = fault;
	schedule_work(&timer->fault_uevent->work);
}

static irqreturn_t qcom_fusa_tsc_irq_handler(int irq, void *data)
{
	struct qcom_ptp_tsc *timer = data;
	u32 regval, fault = 0;
	int i;

	/* Any FuSa fault is fatal. Report the first detected fault. */

	/* TSC CSR parity fault */
	regval = readl_relaxed(timer->baseaddr + TSCSS_TSC_FUSA_STATUS);
	if (regval & BIT(0)) {
		fault = TSC_FAULT_TSC_CSR_PARITY;
		goto out;
	}

	/* TSC lockstep faults */
	regval = readl_relaxed(timer->baseaddr + TSCSS_TSC_FUSA_CFG_STAT);
	if (regval & BIT(1)) {
		qcom_tsc_clear_lockstep_fault(timer);
		fault = TSC_FAULT_LOCKSTEP_COUNTER;
		goto out;
	} else if (regval & BIT(2)) {
		qcom_tsc_clear_lockstep_fault(timer);
		fault = TSC_FAULT_LOCKSTEP_VALID;
		goto out;
	}

	/* QTMR FuSa parity fault */
	regval = readl_relaxed(timer->baseaddr + TSCSS_AC_QTMR_FUSA_PARITY);
	if (regval & BIT(0)) {
		fault = TSC_FAULT_QTMR_FUSA;
		goto out;
	}

	/* Timer faults */
	for (i = 0; i < TSCSS_TIMER_COUNT; i++) {
		regval = readl_relaxed(
			TSCSS_TSC_TIMER_BASE(timer->timer_baseaddr, i,
					     TSCSS_TSC_TIMER_PARITY_STATUS));
		if (regval & BIT(0)) {
			fault = TSC_FAULT_TIMER_CSR_PARITY;
			goto out;
		}

		regval = readl_relaxed(
			TSCSS_TSC_TIMER_BASE(timer->timer_baseaddr, i,
					     TSCSS_TSC_TIMER_FUSA_STATUS));

		if (regval & BIT(0)) {
			qcom_tsc_clear_timer_fault(timer, i);
			fault = TSC_FAULT_TIMER_PPS_COUNTER;
			goto out;
		} else if (regval & BIT(1)) {
			qcom_tsc_clear_timer_fault(timer, i);
			fault = TSC_FAULT_TIMER_PULSE_WIDTH;
			goto out;
		} else if (regval & BIT(2)) {
			qcom_tsc_clear_timer_fault(timer, i);
			fault = TSC_FAULT_TIMER_LOCKSTEP_PULSEGEN;
			goto out;
		}
	}

	/* ETU CSR parity faults */
	for (i = 0; i < timer->total_etu_cnt; i++) {
		regval = readl_relaxed(TSCSS_TSC_ETU_SLICE_BASE(timer->etu_baseaddr, i,
				       TSCSS_ETU_SLICE_FUSA_STATUS));
		if (regval & BIT(0)) {
			fault = TSC_FAULT_ETU_CSR_PARITY;
			goto out;
		}
	}

	/* HW reports XPU 2D parity when no other FuSa fault source is identified. */
	fault = TSC_FAULT_XPU_2D_PARITY;

out:
	pr_err("FUSA: tsc_fault=0x%08x\n", fault);

	qcom_tsc_notify_fault(timer, fault);

	return IRQ_HANDLED;
}

static int qcom_tsc_self_test(struct qcom_ptp_tsc *timer)
{
	u32 regval;

	/* Disable the TSC counter. */
	regval = readl_relaxed(timer->baseaddr + TSCSS_TSC_CONTROL_CNTCR);
	regval &= ~BIT(0);
	tsc_write_readback(timer, timer->baseaddr + TSCSS_TSC_CONTROL_CNTCR, regval, BIT(0));

	/* Initiate the counter with known value.(0x11111111) */
	writel_relaxed(0x11111111, timer->baseaddr + TSCSS_TSC_CONTROL_CNTCV_LO);
	writel_relaxed(0x11111111, timer->baseaddr + TSCSS_TSC_CONTROL_CNTCV_HI);

	/* Update the INCR value as 0x1. */
	regval = readl_relaxed(timer->baseaddr + TSCSS_TSC_CONTROL_CNTCR);
	regval &= ~(GENMASK(11, 8));
	regval |= (0x1 << 8);
	tsc_write_readback(timer, timer->baseaddr + TSCSS_TSC_CONTROL_CNTCR, regval,
			   GENMASK(11, 8));

	/* Write the STEP_INCR once. */
	regval = readl_relaxed(timer->baseaddr + TSCSS_TSC_CONTROL_CNTCR);
	regval |= BIT(12);
	writel_relaxed(regval, timer->baseaddr + TSCSS_TSC_CONTROL_CNTCR);
	readl_relaxed(timer->baseaddr + TSCSS_TSC_CONTROL_CNTCR);

	/* Read counter and compare the counter value. */
	if (readl_relaxed(timer->baseaddr + TSCSS_TSC_CONTROL_CNTCV_LO) -
			0x11111111 != TSC_RESOLUTION) {
		pr_err("TSC self test failed counter diff = 0x%x\n",
			readl_relaxed(timer->baseaddr + TSCSS_TSC_CONTROL_CNTCV_LO) -
			0x11111111);
		return -EINVAL;
	}

	/* Clear the STEP_INCR bit. */
	regval = readl_relaxed(timer->baseaddr + TSCSS_TSC_CONTROL_CNTCR);
	regval &= ~BIT(12);
	writel_relaxed(regval, timer->baseaddr + TSCSS_TSC_CONTROL_CNTCR);
	readl_relaxed(timer->baseaddr + TSCSS_TSC_CONTROL_CNTCR);

	/* Reset the counter to 0. */
	writel_relaxed(0x0, timer->baseaddr + TSCSS_TSC_CONTROL_CNTCV_LO);
	writel_relaxed(0x0, timer->baseaddr + TSCSS_TSC_CONTROL_CNTCV_HI);

	return 0;
}

int ptp_qcom_fusa_tsc_init(struct platform_device *tsc_pdev)
{
	struct qcom_ptp_tsc *timer = platform_get_drvdata(tsc_pdev);
	struct device_node *node;
	int irq, ret;

	node = of_get_child_by_name(tsc_pdev->dev.of_node, "tsc-fusa");
	if (!node)
		return -ENODEV;

	ret = qcom_tsc_self_test(timer);
	if (ret) {
		dev_err(&tsc_pdev->dev, "TSC self-test failed: %d\n", ret);
		of_node_put(node);
		return ret;
	}

	irq = of_irq_get_byname(node, "tscss_fusa_irq");
	of_node_put(node);
	if (irq < 0) {
		dev_err(&tsc_pdev->dev, "FUSA IRQ not found: %d\n", irq);
		return irq;
	}

	timer->fault_uevent = devm_kzalloc(&tsc_pdev->dev, sizeof(*timer->fault_uevent),
					   GFP_KERNEL);
	if (!timer->fault_uevent)
		return -ENOMEM;

	INIT_WORK(&timer->fault_uevent->work, tsc_uevent_work_fn);
	timer->fault_uevent->dev = &tsc_pdev->dev;

	ret = devm_request_irq(&tsc_pdev->dev, irq, qcom_fusa_tsc_irq_handler,
			       IRQF_TRIGGER_RISING, "tscss_fusa_irq", timer);
	if (ret) {
		dev_err(&tsc_pdev->dev, "Failed to request FUSA IRQ: %d\n", ret);
		goto out;
	}
	timer->fusa_irq = irq;

	return 0;

out:
	if (timer->fault_uevent)
		cancel_work_sync(&timer->fault_uevent->work);

	return ret;
}

void ptp_qcom_fusa_tsc_exit(struct platform_device *tsc_pdev)
{
	struct qcom_ptp_tsc *timer = platform_get_drvdata(tsc_pdev);

	if (timer->fusa_irq > 0)
		disable_irq(timer->fusa_irq);

	if (timer->fault_uevent && current_work() != &timer->fault_uevent->work)
		cancel_work_sync(&timer->fault_uevent->work);
}
