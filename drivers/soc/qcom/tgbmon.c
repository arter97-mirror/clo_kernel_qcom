// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 * All rights reserved.
 */

/* TGBMon */
#include "tgbmon.h"

/* Kernel core + facilities */
#include <linux/cdev.h>
#include <linux/fs.h>
#include <linux/init.h>
#include <linux/ioport.h>
#include <linux/module.h>
#include <linux/spinlock.h>

/* Subsystems */
#include <linux/atomic.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kfifo.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

/*
 * Hardware base addresses — sa8797p
 * Each region is 16 KB (0x4000).
 */
#define TGBMON_GFX0_BASE	0x03D9A000UL
#define TGBMON_NSP0_BASE	0x00634000UL
#define TGBMON_NSP1_BASE	0x0063C000UL
#define TGBMON_NSP2_BASE	0x00674000UL
#define TGBMON_NSP3_BASE	0x00678000UL
#define TGBMON_REG_SIZE		0x4000UL

/*
 * Linux virtual IRQ numbers — sa8797p.
 * ARM GIC maps GIC_SPI N to Linux virq N + 32
 * (offset accounts for 16 SGIs + 16 PPIs).
 *
 *   gfx_irq: GIC_SPI 89  (IRQ_TYPE_LEVEL_HIGH)   -> virq 121
 *   nsp_irq: GIC_SPI 123 (IRQ_TYPE_EDGE_RISING)  -> virq 155
 */
#define TGBMON_IRQ_GFX		121
#define TGBMON_IRQ_NSP		155

/* Register Offsets */
#define REG_OFFSET_IRQ_EN	0x3620	/* Interrupt Enable Register  */
#define REG_OFFSET_IRQ_CLEAR	0x3628	/* Interrupt Clear Register   */
#define REG_OFFSET_IRQ_STATUS	0x362C	/* Interrupt Status Register  */
#define REG_OFFSET_OPLEV	0x32C0	/* DCVS Mode Status           */

/* Bit Definitions */
#define BIT_ZM_INT		(1 << 0)
#define BIT_M_INT		(1 << 1)

/* FIFO size */
#define TGBMON_FIFO_MAX_EVENTS	32

/* Static assert to check struct size correctness */
_Static_assert(sizeof(struct tgbmon_event) == 32, "tgbmon_event must be 32 bytes");

/* Physical base addresses for the four NSP rails */
static const phys_addr_t tgbmon_nsp_phys[4] = {
	TGBMON_NSP0_BASE,
	TGBMON_NSP1_BASE,
	TGBMON_NSP2_BASE,
	TGBMON_NSP3_BASE,
};

/* Resource names used in /proc/iomem */
static const char * const tgbmon_nsp_res_names[4] = {
	"tgbmon_nsp0", "tgbmon_nsp1", "tgbmon_nsp2", "tgbmon_nsp3",
};

struct tgbmon_dev {
	int irq_gfx;
	int irq_nsp;

	void __iomem *gfx_base;
	void __iomem *nsp_base[4];

	wait_queue_head_t wait_queue;

	/* FIFO for events (bytes of struct tgbmon_event) */
	struct kfifo event_fifo;
	atomic_t pending_events;
	u32 dropped_events;

	spinlock_t lock;
};

static struct tgbmon_dev *tgb_dev;

static dev_t		tgbmon_devno;
static struct class	*tgbmon_class;
static struct cdev	tgbmon_cdev;

/*
 * Check a specific rail's registers.
 * Returns 1 if an event was found and handled, 0 otherwise.
 */
static int handle_rail_event(struct tgbmon_dev *dev,
			     void __iomem *base,
			     struct tgbmon_event *evt,
			     int rail_idx)
{
	u32 status, oplev, en_reg;
	u32 clear_mask = 0;
	int valid = 0;

	if (!base)
		return 0;

	status = readl(base + REG_OFFSET_IRQ_STATUS);

	if (status)
		pr_info("TGBMon: Rail[%d] Status=0x%08x\n", rail_idx, status);

	if (!(status & (BIT_ZM_INT | BIT_M_INT)))
		return 0;

	oplev  = readl(base + REG_OFFSET_OPLEV);
	en_reg = readl(base + REG_OFFSET_IRQ_EN);

	pr_info("TGBMon: Event Detected on Rail[%d]! Status=0x%x En=0x%x OpLev=0x%x\n",
		rail_idx, status, en_reg, oplev);

	if (status & BIT_ZM_INT) {
		evt->irq_type  = 2;			/* ZM              */
		evt->dcvs_mode = (oplev & 0xFF);	/* ZM OpLev: [7:0] */
		valid = 1;

		pr_info("TGBMon: Handling ZM Interrupt. Mode: %d\n", evt->dcvs_mode);

		/* ZM implies M is also set — disable BOTH ZM (bit 0) and M (bit 1) */
		en_reg &= ~(BIT_ZM_INT | BIT_M_INT);
		clear_mask = BIT_ZM_INT | BIT_M_INT;

	} else if (status & BIT_M_INT) {
		evt->irq_type  = 1;			/* M                */
		evt->dcvs_mode = (oplev >> 8) & 0xFF;	/* M OpLev: [15:8]  */
		valid = 1;

		pr_info("TGBMon: Handling M Interrupt. Mode: %d\n", evt->dcvs_mode);

		/* Disable M only */
		en_reg &= ~BIT_M_INT;
		clear_mask = BIT_M_INT;
	}

	if (valid) {
		/* Disable interrupt source */
		writel(en_reg, base + REG_OFFSET_IRQ_EN);

		/* Ack interrupt(s) */
		writel(clear_mask, base + REG_OFFSET_IRQ_CLEAR);

		/* Ensure writes complete before returning */
		wmb();

		pr_info("TGBMon: IRQ Handled. New En=0x%x, Cleared=0x%x\n",
			en_reg, clear_mask);
	}

	return valid;
}

static void tgbmon_fifo_push(struct tgbmon_dev *dev, const struct tgbmon_event *evt)
{
	unsigned long flags;
	int pushed;

	spin_lock_irqsave(&dev->lock, flags);

	pushed = kfifo_in(&dev->event_fifo, evt, sizeof(*evt));

	if (pushed == sizeof(*evt)) {
		atomic_inc(&dev->pending_events);
	} else {
		dev->dropped_events++;
		pr_warn("TGBMon: FIFO full/partial, dropping event (dropped=%u)\n",
			dev->dropped_events);

		/* If partial push happened, reset to avoid corrupt stream */
		if (pushed)
			kfifo_reset(&dev->event_fifo);
	}

	spin_unlock_irqrestore(&dev->lock, flags);
}

static irqreturn_t tgbmon_isr(int irq, void *dev_id)
{
	struct tgbmon_dev *dev = (struct tgbmon_dev *)dev_id;
	struct tgbmon_event evt = {0};
	int queued_any = 0;
	int i;

	evt.timestamp_ns = ktime_get_ns();
	evt.temperature  = 0;	/* TODO */
	evt.voltage_mv   = 0;	/* TODO */

	if (irq == dev->irq_gfx) {
		/* GFX0 */
		evt.rail_id = 0;

		if (handle_rail_event(dev, dev->gfx_base, &evt, 0)) {
			tgbmon_fifo_push(dev, &evt);
			queued_any = 1;
			pr_info("TGBMon: Queued event for userspace. Rail=%d\n",
				evt.rail_id);
		}

	} else if (irq == dev->irq_nsp) {
		for (i = 0; i < 4; i++) {
			/* NSP0..3 => rail_id 1..4 */
			evt.rail_id = i + 1;

			if (handle_rail_event(dev, dev->nsp_base[i], &evt, i + 1)) {
				tgbmon_fifo_push(dev, &evt);
				queued_any = 1;
				pr_info("TGBMon: Queued event for userspace. Rail=%d\n",
					evt.rail_id);
			}
		}
	} else {
		pr_warn("TGBMon: Unknown IRQ %d triggered ISR\n", irq);
	}

	if (queued_any)
		wake_up_interruptible(&dev->wait_queue);

	return IRQ_HANDLED;
}

static ssize_t tgbmon_read(struct file *file, char __user *buf,
			   size_t count, loff_t *ppos)
{
	struct tgbmon_dev *dev = tgb_dev;
	struct tgbmon_event evt;
	unsigned long flags;
	int ret;
	int out;

	if (count < sizeof(evt))
		return -EINVAL;

	ret = wait_event_interruptible(dev->wait_queue,
				       atomic_read(&dev->pending_events) > 0);
	if (ret)
		return ret;

	spin_lock_irqsave(&dev->lock, flags);

	out = kfifo_out(&dev->event_fifo, &evt, sizeof(evt));

	if (out == sizeof(evt))
		atomic_dec(&dev->pending_events);

	spin_unlock_irqrestore(&dev->lock, flags);

	if (out != sizeof(evt)) {
		pr_err("TGBMon: FIFO underflow/corruption (out=%d)\n", out);
		return -EIO;
	}

	if (copy_to_user(buf, &evt, sizeof(evt))) {
		pr_err("TGBMon: Failed to copy event to user\n");
		return -EFAULT;
	}

	pr_info("TGBMon: Read complete. Sent event for Rail %d to user\n",
		evt.rail_id);
	return sizeof(evt);
}

static const struct file_operations tgbmon_fops = {
	.owner = THIS_MODULE,
	.read  = tgbmon_read,
};

static int __init tgbmon_init(void)
{
	int i, ret;
	int nsp_mapped = 0;

	pr_info("TGBMon: Starting init...\n");

	tgb_dev = kzalloc(sizeof(*tgb_dev), GFP_KERNEL);
	if (!tgb_dev)
		return -ENOMEM;

	spin_lock_init(&tgb_dev->lock);
	init_waitqueue_head(&tgb_dev->wait_queue);
	atomic_set(&tgb_dev->pending_events, 0);
	tgb_dev->dropped_events = 0;
	tgb_dev->irq_gfx = TGBMON_IRQ_GFX;
	tgb_dev->irq_nsp = TGBMON_IRQ_NSP;

	ret = kfifo_alloc(&tgb_dev->event_fifo,
			  TGBMON_FIFO_MAX_EVENTS * sizeof(struct tgbmon_event),
			  GFP_KERNEL);
	if (ret) {
		pr_err("TGBMon: kfifo_alloc failed: %d\n", ret);
		goto err_kfree;
	}

	/* Map GFX registers */
	if (!request_mem_region(TGBMON_GFX0_BASE, TGBMON_REG_SIZE, "tgbmon_gfx0")) {
		pr_err("TGBMon: request_mem_region failed for gfx0\n");
		ret = -EBUSY;
		goto err_fifo;
	}

	tgb_dev->gfx_base = ioremap(TGBMON_GFX0_BASE, TGBMON_REG_SIZE);
	if (!tgb_dev->gfx_base) {
		pr_err("TGBMon: ioremap failed for gfx0\n");
		ret = -ENOMEM;
		goto err_gfx_region;
	}

	pr_info("TGBMon: GFX mapped at %p\n", tgb_dev->gfx_base);

	/* Map NSP registers */
	for (i = 0; i < 4; i++) {
		if (!request_mem_region(tgbmon_nsp_phys[i], TGBMON_REG_SIZE,
					tgbmon_nsp_res_names[i])) {
			pr_err("TGBMon: request_mem_region failed for nsp%d\n", i);
			ret = -EBUSY;
			goto err_nsp;
		}

		tgb_dev->nsp_base[i] = ioremap(tgbmon_nsp_phys[i], TGBMON_REG_SIZE);
		if (!tgb_dev->nsp_base[i]) {
			pr_err("TGBMon: ioremap failed for nsp%d\n", i);
			release_mem_region(tgbmon_nsp_phys[i], TGBMON_REG_SIZE);
			ret = -ENOMEM;
			goto err_nsp;
		}

		pr_info("TGBMon: NSP%d mapped at %p\n", i, tgb_dev->nsp_base[i]);
		nsp_mapped++;
	}

	/* Allocate a char device region (1 minor) */
	ret = alloc_chrdev_region(&tgbmon_devno, 0, 1, "tgbmon");
	if (ret) {
		pr_err("TGBMon: alloc_chrdev_region failed: %d\n", ret);
		goto err_nsp;
	}

	/* Create device class (visible under /sys/class/tgbmon) */
	tgbmon_class = class_create("tgbmon");
	if (IS_ERR(tgbmon_class)) {
		ret = PTR_ERR(tgbmon_class);
		pr_err("TGBMon: class_create failed: %d\n", ret);
		goto err_chrdev;
	}

	/* Init and add cdev */
	cdev_init(&tgbmon_cdev, &tgbmon_fops);
	tgbmon_cdev.owner = THIS_MODULE;
	ret = cdev_add(&tgbmon_cdev, tgbmon_devno, 1);
	if (ret) {
		pr_err("TGBMon: cdev_add failed: %d\n", ret);
		goto err_class;
	}

	/* Create /dev/tgbmon node */
	if (IS_ERR(device_create(tgbmon_class, NULL, tgbmon_devno, NULL, "tgbmon"))) {
		ret = -ENOMEM;
		pr_err("TGBMon: device_create failed\n");
		goto err_cdev;
	}

	/* Register IRQs */
	ret = request_irq(TGBMON_IRQ_GFX, tgbmon_isr, IRQF_TRIGGER_HIGH,
			  "tgbmon_gfx", tgb_dev);
	if (ret) {
		pr_err("TGBMon: Failed to request GFX IRQ: %d\n", ret);
		goto err_device;
	}

	ret = request_irq(TGBMON_IRQ_NSP, tgbmon_isr, IRQF_TRIGGER_RISING,
			  "tgbmon_nsp", tgb_dev);
	if (ret) {
		pr_err("TGBMon: Failed to request NSP IRQ: %d\n", ret);
		goto err_irq_gfx;
	}

	pr_info("TGBMon: Driver initialized successfully\n");
	return 0;

/* Cleanup ladder — reverse of acquisition order */
err_irq_gfx:
	free_irq(TGBMON_IRQ_GFX, tgb_dev);
err_device:
	device_destroy(tgbmon_class, tgbmon_devno);
err_cdev:
	cdev_del(&tgbmon_cdev);
err_class:
	class_destroy(tgbmon_class);
err_chrdev:
	unregister_chrdev_region(tgbmon_devno, 1);
err_nsp:
	for (i = nsp_mapped - 1; i >= 0; i--) {
		iounmap(tgb_dev->nsp_base[i]);
		release_mem_region(tgbmon_nsp_phys[i], TGBMON_REG_SIZE);
	}
	iounmap(tgb_dev->gfx_base);
err_gfx_region:
	release_mem_region(TGBMON_GFX0_BASE, TGBMON_REG_SIZE);
err_fifo:
	kfifo_free(&tgb_dev->event_fifo);
err_kfree:
	kfree(tgb_dev);
	return ret;
}

static void __exit tgbmon_exit(void)
{
	int i;

	pr_info("TGBMon: Removing driver\n");

	/* Reverse of init registration order */
	free_irq(TGBMON_IRQ_NSP, tgb_dev);
	free_irq(TGBMON_IRQ_GFX, tgb_dev);

	device_destroy(tgbmon_class, tgbmon_devno);
	cdev_del(&tgbmon_cdev);
	class_destroy(tgbmon_class);
	unregister_chrdev_region(tgbmon_devno, 1);

	for (i = 3; i >= 0; i--) {
		iounmap(tgb_dev->nsp_base[i]);
		release_mem_region(tgbmon_nsp_phys[i], TGBMON_REG_SIZE);
	}

	iounmap(tgb_dev->gfx_base);
	release_mem_region(TGBMON_GFX0_BASE, TGBMON_REG_SIZE);

	kfifo_free(&tgb_dev->event_fifo);
	kfree(tgb_dev);
	tgb_dev = NULL;
}

module_init(tgbmon_init);
module_exit(tgbmon_exit);
MODULE_LICENSE("GPL");
