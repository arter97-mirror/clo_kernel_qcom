// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/init.h>
#include <linux/module.h>
#include <linux/mount.h>
#include <linux/device.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/netdevice.h>
#include <linux/rtnetlink.h>
#include <linux/blkdev.h>
#include <linux/platform_device.h>
#include <linux/ioport.h>

#define PATH_SIZE	64
#define BLKDEV_MAJOR	254
#define PART_BITS	4

static int index_to_minor(int index)
{
	return index << PART_BITS;
}

int find_major_for_blk_dev(void)
{
	struct file *bdev_file;
	struct block_device *bdev;
	dev_t devt;
	int major_num;

	for (major_num = BLKDEV_MAJOR; major_num > 0; major_num--) {
		devt = MKDEV(major_num, 0);
		bdev_file = bdev_file_open_by_dev(devt, BLK_OPEN_READ | BLK_OPEN_WRITE, NULL, NULL);

		if (IS_ERR(bdev_file))
			continue;

		bdev = file_bdev(bdev_file);

		if (!bdev) {
			bdev_fput(bdev_file);
			continue;
		}

		/* TO DO: Replace strncmp with regex */
		if (!strncmp(dev_name(&bdev->bd_device), "vda", 3)) {
			bdev_fput(bdev_file);
			return major_num;
		}

		bdev_fput(bdev_file);
	}
	return -ENODEV;
}

/*
 * Get the MMIO base address of the virtio-mmio transport behind a disk.
 * Device chain: gendisk -> virtio device -> virtio-mmio platform device.
 * Unlike the vdX index, this address does not depend on probe order.
 */
static int get_blk_dev_mmio_addr(struct block_device *bdev, u64 *addr)
{
	struct device *vdev_dev, *pdev_dev;
	struct resource *res;

	vdev_dev = bdev->bd_device.parent;
	if (!vdev_dev)
		return -ENODEV;

	pdev_dev = vdev_dev->parent;
	if (!pdev_dev || !dev_is_platform(pdev_dev))
		return -ENODEV;

	res = platform_get_resource(to_platform_device(pdev_dev), IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;

	*addr = res->start;
	return 0;
}

/*
 * Rename each disk to the rename-dev entry whose rename-dev-addr matches
 * the disk's virtio-mmio base address. A disk with no matching entry is
 * left unrenamed, so a host disk order change fails the mount instead of
 * mounting the wrong disk as userdata/metadata.
 */
static void rename_blk_device_by_addr(struct device_node *node, int major, int count)
{
	struct file *bdev_file;
	struct block_device *bdev;
	const char *modified_name;
	dev_t devt;
	u64 addr, dt_addr;
	int index, i, ret;

	for (index = 0; ; index++) {
		devt = MKDEV(major, index_to_minor(index));

		bdev_file = bdev_file_open_by_dev(devt, BLK_OPEN_READ | BLK_OPEN_WRITE, NULL, NULL);
		if (IS_ERR(bdev_file))
			break;

		bdev = file_bdev(bdev_file);
		if (!bdev) {
			pr_err("rename-devices: file_bdev failed for disk index %d\n", index);
			bdev_fput(bdev_file);
			continue;
		}

		if (get_blk_dev_mmio_addr(bdev, &addr)) {
			pr_err("rename-devices: no mmio address for %s, leaving it unrenamed\n",
							dev_name(&bdev->bd_device));
			bdev_fput(bdev_file);
			continue;
		}

		modified_name = NULL;
		for (i = 0; i < count; i++) {
			if (of_property_read_u64_index(node, "rename-dev-addr", i, &dt_addr))
				break;
			if (dt_addr == addr) {
				if (of_property_read_string_index(node, "rename-dev", i,
								&modified_name))
					modified_name = NULL;
				break;
			}
		}

		if (!modified_name) {
			pr_err("rename-devices: no rename-dev entry for %s at %#llx, leaving it unrenamed\n",
							dev_name(&bdev->bd_device), addr);
			bdev_fput(bdev_file);
			continue;
		}

		pr_info("rename-devices: device %s at %#llx getting renamed to %s\n",
					dev_name(&bdev->bd_device), addr, modified_name);
		ret = device_rename(&bdev->bd_device, modified_name);
		if (ret)
			pr_err("rename-devices: renaming to %s failed: %d\n", modified_name, ret);
		bdev_fput(bdev_file);
	}

	pr_info("rename-devices: %d disks checked against %d rename-dev-addr entries\n",
								index, count);
}

static void rename_blk_device_by_index(struct device_node *node, int major)
{
	struct file *bdev_file;
	struct block_device *bdev;
	dev_t devt;
	char *modified_name;
	u64 addr;
	int index = 0;

	while (!of_property_read_string_index(node, "rename-dev", index,
						(const char **)&modified_name)) {
		devt = MKDEV(major, index_to_minor(index));

		bdev_file = bdev_file_open_by_dev(devt, BLK_OPEN_READ | BLK_OPEN_WRITE, NULL, NULL);
		if (IS_ERR(bdev_file)) {
			pr_err("rename-devices: renaming to %s failed in bdev_file_open_by_dev\n",
										modified_name);
			return;
		}

		bdev = file_bdev(bdev_file);
		if (!bdev) {
			pr_err("rename-devices: renaming to %s failed in file_bdev\n",
										 modified_name);
			bdev_fput(bdev_file);
			return;
		}

		/* Log the mmio address so rename-dev-addr can be filled from this boot */
		if (!get_blk_dev_mmio_addr(bdev, &addr))
			pr_info("rename-devices: device %s at %#llx getting renamed to %s\n",
					dev_name(&bdev->bd_device), addr, modified_name);
		else
			pr_info("rename-devices: device %s getting renamed to %s\n",
					dev_name(&bdev->bd_device), modified_name);
		device_rename(&bdev->bd_device, modified_name);
		bdev_fput(bdev_file);
		index++;
	}
}

static void rename_blk_device_name(struct device_node *np)
{
	struct device_node *node = np;
	int major;
	int name_count, addr_count;

	major = find_major_for_blk_dev();
	if (major == -ENODEV) {
		pr_err("rename-devices: major not found!\n");
		return;
	}

	pr_info("rename-devices: major found = %d\n", major);

	if (!of_property_present(node, "rename-dev-addr")) {
		pr_warn("rename-devices: rename-dev-addr missing, renaming by probe order\n");
		rename_blk_device_by_index(node, major);
		return;
	}

	name_count = of_property_count_strings(node, "rename-dev");
	addr_count = of_property_count_u64_elems(node, "rename-dev-addr");
	if (name_count <= 0 || addr_count != name_count) {
		pr_err("rename-devices: rename-dev has %d entries but rename-dev-addr has %d, not renaming\n",
								name_count, addr_count);
		return;
	}

	rename_blk_device_by_addr(node, major, name_count);
}

static int __init rename_devices_init(void)
{
	struct device_node *node = NULL, *child = NULL;
	const char *device_type;

	node = of_find_compatible_node(NULL, NULL, "qcom,rename-devices");
	if (!node) {
		pr_err("rename-devices: qcom,rename-devices node is missing\n");
		goto out;
	}

	for_each_child_of_node(node, child) {
		if (!of_property_read_string(child, "device-type", &device_type)) {
			if (strncmp(device_type, "block", 5) == 0)
				rename_blk_device_name(child);
			else
				pr_err("rename-devices: unsupported device\n");
		} else
			pr_err("rename-devices: device-type is missing\n");
	}

out:
	of_node_put(node);
	return  0;
}

static void __exit rename_devices_exit(void)
{
	pr_err("rename-devices: exit\n");
}
#if IS_MODULE(CONFIG_RENAME_DEVICES)
module_init(rename_devices_init);
#else
late_initcall(rename_devices_init);
#endif
module_exit(rename_devices_exit);

MODULE_DESCRIPTION("Rename devices");
MODULE_LICENSE("GPL");
MODULE_SOFTDEP("pre: virtio_blk");
MODULE_SOFTDEP("pre: virtio_block");
MODULE_SOFTDEP("pre: virtio_mmio");
