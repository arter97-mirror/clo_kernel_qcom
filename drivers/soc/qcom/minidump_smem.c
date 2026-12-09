// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2017-2021, The Linux Foundation. All rights reserved.
 * Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
 */

#include <linux/init.h>
#include <linux/export.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/err.h>
#include <linux/elf.h>
#include <linux/errno.h>
#include <linux/string.h>
#include <linux/slab.h>
#include <linux/soc/qcom/smem.h>
#include <soc/qcom/minidump.h>
#include "debug_symbol.h"
#include "minidump_private.h"
#include "elf.h"

/* Every TOC can hold all entry[] slots plus its reserved ELF header. */
#define MD_MAX_TOC_REGIONS (MAX_NUM_ENTRIES + 1)

/**
 * md_table : Local Minidump toc holder
 * @num_regions : Number of regions requested
 * @md_ss_toc  : HLOS toc pointer
 * @md_gbl_toc : Global toc pointer
 * @md_regions : HLOS regions base pointer
 * @entry : array of HLOS regions requested
 * @entry_toc : toc index each entry[] slot belongs to
 * @toc : per subsystem toc state
 *
 * Parsers locate this structure through the "minidump_table" elf section and
 * read the members up to and including entry[] at fixed offsets. Nothing may
 * be inserted or reordered ahead of entry[]; append only.
 */
struct md_table {
	u32			revision;
	struct md_ss_toc	*md_ss_toc;
	struct md_global_toc	*md_gbl_toc;
	struct md_ss_region	*md_regions;
	struct md_region	entry[MAX_NUM_ENTRIES];
#ifdef CONFIG_QCOM_MINIDUMP_HLOS_ENCRYPTION
	u8			entry_toc[MAX_NUM_ENTRIES];
#endif
	struct md_toc_ctx	toc[MD_NUM_TOCS];
};

/* Protect elfheader and smem table from deferred calls contention */
static DEFINE_RWLOCK(mdt_remove_lock);
static struct md_table		minidump_table;
static struct md_global_toc *md_global_toc;
static struct md_ss_toc *md_ss_toc;
static int first_removed_entry = INT_MAX;

/* Subsystem id backing each toc, in toc index order */
static const u32 md_hlos_ssids[MD_NUM_TOCS] = {
	MD_SS_HLOS_ID,
#ifdef CONFIG_QCOM_MINIDUMP_HLOS_ENCRYPTION
	MD_SS_HLOS_NON_ENCR,
#endif
};

/* Map a subsystem id to its toc index, falling back to HLOS if unknown */
static int md_ssid_to_toc_idx(u32 ssid)
{
	int i;

	for (i = 0; i < MD_NUM_TOCS; i++)
		if (md_hlos_ssids[i] == ssid)
			return i;

	return 0;
}

/*
 * entry[] is a single index space shared by every toc, which is what keeps
 * the region number handed back to callers and the elf header indices valid.
 * These helpers record which toc an entry was routed to. With encryption off
 * there is only one toc, so they compile away.
 */
#ifdef CONFIG_QCOM_MINIDUMP_HLOS_ENCRYPTION
static inline void md_tag_entry(int entryno, u8 toc_idx)
{
	minidump_table.entry_toc[entryno] = toc_idx;
}

static inline struct md_toc_ctx *md_entry_to_toc_ctx(int entryno)
{
	return &minidump_table.toc[minidump_table.entry_toc[entryno]];
}

static inline void md_move_entry_tags(int to, int from, int count)
{
	memmove(&minidump_table.entry_toc[to],
		&minidump_table.entry_toc[from], count * sizeof(u8));
	minidump_table.entry_toc[to + count] = 0;
}
#else
static inline void md_tag_entry(int entryno, u8 toc_idx) { }

static inline struct md_toc_ctx *md_entry_to_toc_ctx(int entryno)
{
	return &minidump_table.toc[0];
}

static inline void md_move_entry_tags(int to, int from, int count) { }
#endif

/* TOC regions preserve entry order, with slot 0 reserved for the ELF header. */
static int md_entry_to_toc_region_num(struct md_toc_ctx *toc, int entryno)
{
	int i, rgno = 1;

	for (i = 0; i < entryno; i++)
		if (md_entry_to_toc_ctx(i) == toc)
			rgno++;

	if (!toc->ss_toc || rgno >= toc->ss_toc->ss_region_count)
		return -EINVAL;

	return rgno;
}

static inline int md_toc_region_num(struct md_toc_ctx *toc, const char *name,
				    int *seqno)
{
	struct md_ss_region *mde = toc->md_regions;
	int i, regno = toc->ss_toc->ss_region_count;
	int ret = -EINVAL;

	for (i = 0; i < regno; i++, mde++) {
		if (!strcmp(mde->name, name)) {
			ret = i;
			if (mde->seq_num > *seqno)
				*seqno = mde->seq_num;
		}
	}

	return ret;
}

/* Addition checks names; removal also matches the region's current details. */
static inline int md_entry_num(const struct md_region *entry, bool match_region)
{
	struct md_region *mdr;
	int i, regno = md_num_regions;

	for (i = 0; i < regno; i++) {
		mdr = &minidump_table.entry[i];
		if (!strcmp(mdr->name, entry->name) &&
		    (!match_region || (mdr->virt_addr == entry->virt_addr &&
				       mdr->phys_addr == entry->phys_addr &&
				       mdr->size == entry->size)))
			return i;
	}

	return -ENOENT;
}

/* Update Mini dump table in SMEM */
static void md_add_ss_toc(int toc_idx, const struct md_region *entry,
			  bool pending)
{
	struct md_toc_ctx *toc = &minidump_table.toc[toc_idx];
	struct md_ss_region *ss_mdr;
	struct md_region *mdr;
	int seq = 0, reg_cnt = toc->ss_toc->ss_region_count;

	if (!pending) {
		mdr = &minidump_table.entry[md_num_regions];
		strscpy(mdr->name, entry->name, sizeof(mdr->name));
		mdr->virt_addr = entry->virt_addr;
		mdr->phys_addr = entry->phys_addr;
		mdr->size = entry->size;
		mdr->id = entry->id;
		md_tag_entry(md_num_regions, toc_idx);
	}

	ss_mdr = &toc->md_regions[reg_cnt];
	strscpy(ss_mdr->name, entry->name, sizeof(ss_mdr->name));
	ss_mdr->region_base_address = entry->phys_addr;
	ss_mdr->region_size = entry->size;
	if (md_toc_region_num(toc, entry->name, &seq) >= 0)
		ss_mdr->seq_num = seq + 1;

	ss_mdr->md_valid = MD_REGION_VALID;
	toc->ss_toc->ss_region_count++;
}

static int md_update_ss_toc(int regno, const struct md_region *entry)
{
	struct md_toc_ctx *toc;
	struct md_region *mdr;
	int rgno;

	if (regno < 0 || regno >= md_num_regions)
		return -EINVAL;

	if (regno >= first_removed_entry) {
		printk_deferred("Region:[%s] was moved\n", entry->name);
		return -EINVAL;
	}

	mdr = &minidump_table.entry[regno];
	if (strcmp(mdr->name, entry->name)) {
		printk_deferred("Region:[%s] does not exist to update\n",
				entry->name);
		return -ENOENT;
	}

	/*
	 * The entry index no longer implies the region index, since regions
	 * are spread over the tocs. Resolve it inside the owning toc.
	 */
	toc = md_entry_to_toc_ctx(regno);
	rgno = md_entry_to_toc_region_num(toc, regno);
	if (rgno < 0) {
		printk_deferred("Region:[%s] does not exist in ss toc\n",
				entry->name);
		return -EINVAL;
	}

	mdr->virt_addr = entry->virt_addr;
	mdr->phys_addr = entry->phys_addr;

	toc->md_regions[rgno].region_base_address = entry->phys_addr;

	return 0;
}

static int md_remove_ss_toc(const struct md_region *entry)
{
	struct md_toc_ctx *toc;
	int ecount, rcount, entryno, rgno, ret;

	entryno = md_entry_num(entry, true);
	if (entryno < 0) {
		printk_deferred("Not able to find the entry %s in table\n",
				entry->name);
		return entryno;
	}

	toc = md_entry_to_toc_ctx(entryno);
	if (!toc->ss_toc ||
	    (toc->ss_toc->md_ss_enable_status != MD_SS_ENABLED))
		return -EINVAL;

	ecount = md_num_regions;
	rgno = md_entry_to_toc_region_num(toc, entryno);
	if (rgno < 0) {
		printk_deferred(
			"Not able to find the region %s (%d,%d) in table\n",
			entry->name, entryno, rgno);
		return -EINVAL;
	}
	rcount = toc->ss_toc->ss_region_count;
	toc->ss_toc->md_ss_toc_init = 0;
	ret = msm_minidump_clear_headers(entry);
	if (ret) {
		toc->ss_toc->md_ss_toc_init = 1;
		return ret;
	}

	if (first_removed_entry > entryno)
		first_removed_entry = entryno;
	/* Remove entry from: entry list, ss region list and elf header */
	memmove(&minidump_table.entry[entryno],
		&minidump_table.entry[entryno + 1],
		((ecount - entryno - 1) * sizeof(struct md_region)));
	memset(&minidump_table.entry[ecount - 1], 0, sizeof(struct md_region));

	/* Keep the routing tags in step with entry[] */
	md_move_entry_tags(entryno, entryno + 1, ecount - entryno - 1);

	memmove(&toc->md_regions[rgno],
		&toc->md_regions[rgno + 1],
		((rcount - rgno - 1) * sizeof(struct md_ss_region)));
	memset(&toc->md_regions[rcount - 1], 0,
	       sizeof(struct md_ss_region));

	toc->ss_toc->ss_region_count--;
	toc->ss_toc->md_ss_toc_init = 1;
	md_num_regions--;

	return 0;
}

static int md_smem_init_md_table(void)
{
	struct md_toc_ctx *toc;
	size_t size;
	size_t toc_offset = offsetof(struct md_global_toc, md_ss_toc);
	size_t num_ss;
	int i, j;

	/* Get Minidump table */
	md_global_toc = qcom_smem_get(QCOM_SMEM_HOST_ANY,
					  SBL_MINIDUMP_SMEM_ID, &size);
	if (IS_ERR_OR_NULL(md_global_toc)) {
		pr_err("SMEM is not initialized\n");
		return PTR_ERR(md_global_toc);
	}

	/*Check global minidump support initialization */
	if (size < toc_offset || !md_global_toc->md_toc_init) {
		pr_err("System Minidump TOC not initialized\n");
		return -ENODEV;
	}

	num_ss = (size - toc_offset) / sizeof(struct md_ss_toc);

	/* Validate every required SSID before publishing either TOC. */
	for (i = 0; i < MD_NUM_TOCS; i++) {
		if (md_hlos_ssids[i] >= num_ss) {
			pr_err("HLOS Minidump SSID %u exceeds SMEM TOC size %zu\n",
			       md_hlos_ssids[i], num_ss);
			return -ENODEV;
		}
	}

	minidump_table.md_gbl_toc = md_global_toc;
	minidump_table.revision = md_global_toc->md_revision;

	for (i = 0; i < MD_NUM_TOCS; i++) {
		toc = &minidump_table.toc[i];
		toc->ssid = md_hlos_ssids[i];
		toc->ss_toc = &md_global_toc->md_ss_toc[toc->ssid];

		if (toc->ssid == MD_SS_HLOS_ID) {
#ifdef CONFIG_QCOM_MINIDUMP_HLOS_ENCRYPTION
			toc->ss_toc->encryption_status = MD_SS_ENCR_NONE;
			toc->ss_toc->encryption_required = MD_SS_ENCR_REQ;
#else
			toc->ss_toc->encryption_status = MD_SS_ENCR_DONE;
			toc->ss_toc->encryption_required = MD_SS_ENCR_NOTREQ;
#endif
		} else {
			/* This toc exists precisely to stay in the clear */
			toc->ss_toc->encryption_status = MD_SS_ENCR_DONE;
			toc->ss_toc->encryption_required = MD_SS_ENCR_NOTREQ;
		}

		toc->md_regions = kzalloc((MD_MAX_TOC_REGIONS *
					sizeof(struct md_ss_region)), GFP_KERNEL);
		if (!toc->md_regions) {
			for (j = 0; j < i; j++) {
				/* Zero out the SMEM pointer before freeing */
				minidump_table.toc[j].ss_toc->md_ss_smem_regions_baseptr = 0;
				kfree(minidump_table.toc[j].md_regions);
				minidump_table.toc[j].md_regions = NULL;
			}
			/* Also zero the failing toc's SMEM pointer */
			toc->ss_toc->md_ss_smem_regions_baseptr = 0;
			return -ENOMEM;
		}

		toc->ss_toc->md_ss_smem_regions_baseptr =
			virt_to_phys(toc->md_regions);

		/* Region 0 of every toc is reserved for the elf header */
		toc->ss_toc->ss_region_count = 1;
	}

	/* Parsers and the legacy HLOS paths reach the first toc through these */
	md_ss_toc = minidump_table.toc[0].ss_toc;
	minidump_table.md_ss_toc = md_ss_toc;
	minidump_table.md_regions = minidump_table.toc[0].md_regions;

	return 0;
}

static int md_smem_add_pending_entry(struct list_head *pending_list)
{
	unsigned int region_number;
	u32 region_count[MD_NUM_TOCS];
	struct md_pending_region *pending_region, *tmp;
	unsigned long flags;
	int i, toc_idx, ret = 0;

	/* Add pending entries to the tocs */
	spin_lock_irqsave(&mdt_lock, flags);

	/* Check the whole replay before enabling TOCs or consuming entries. */
	for (i = 0; i < MD_NUM_TOCS; i++)
		region_count[i] = minidump_table.toc[i].ss_toc->ss_region_count;
	list_for_each_entry(pending_region, pending_list, list) {
		toc_idx = md_ssid_to_toc_idx(pending_region->ssid);
		if (region_count[toc_idx] >= MD_MAX_TOC_REGIONS) {
			printk_deferred("Maximum regions in minidump table reached\n");
			ret = -ENOMEM;
			goto out;
		}
		region_count[toc_idx]++;
	}

	/* Every toc is enabled together so the bootloader dumps all of them */
	for (i = 0; i < MD_NUM_TOCS; i++) {
		minidump_table.toc[i].ss_toc->md_ss_toc_init = 1;
		minidump_table.toc[i].ss_toc->md_ss_enable_status =
			MD_SS_ENABLED;
	}

	region_number = 0;
	list_for_each_entry_safe(pending_region, tmp, pending_list, list) {
		/* Add pending entry to minidump table and ss toc */
		minidump_table.entry[region_number] =
			pending_region->entry;
		toc_idx = md_ssid_to_toc_idx(pending_region->ssid);
		md_tag_entry(region_number, toc_idx);
		md_add_ss_toc(toc_idx, &minidump_table.entry[region_number],
			      true);
		md_add_elf_header(&minidump_table.entry[region_number]);
		list_del(&pending_region->list);
		kfree(pending_region);
		region_number++;
	}
out:
	spin_unlock_irqrestore(&mdt_lock, flags);

	return ret;
}

static void md_smem_add_header(struct elf_shdr *shdr, struct elfhdr *ehdr, unsigned int elfh_size)
{
	struct md_ss_region *mdreg;
	int i;

	/* Region 0 of every toc points at the one shared elf header */
	for (i = 0; i < MD_NUM_TOCS; i++) {
		mdreg = &minidump_table.toc[i].md_regions[0];
		strscpy(mdreg->name, "KELF_HDR", sizeof(mdreg->name));
		mdreg->region_base_address =
			virt_to_phys(minidump_elfheader.ehdr);
		mdreg->region_size = elfh_size;
		mdreg->md_valid = MD_REGION_VALID;
	}

	/* 3rd section is for minidump_table VA, used by parsers */
	shdr->sh_type = SHT_PROGBITS;
	shdr->sh_entsize = 0;
	shdr->sh_flags = 0;
	shdr->sh_addr = (elf_addr_t)(&minidump_table);
	shdr->sh_name = set_section_name("minidump_table");
	shdr++;

	/* Update headers count*/
	ehdr->e_shnum = 4;
}

static int md_smem_remove_region(const struct md_region *entry)
{
	int ret;
	unsigned long flags;

	spin_lock_irqsave(&mdt_lock, flags);
	write_lock(&mdt_remove_lock);

	ret = md_remove_ss_toc(entry);

	write_unlock(&mdt_remove_lock);
	spin_unlock_irqrestore(&mdt_lock, flags);

	return ret;
}

static int md_smem_add_region_ssid(const struct md_region *entry, u32 ssid)
{
	struct md_toc_ctx *toc;
	u32 toc_init;
	int ret = 0, toc_idx;
	unsigned long flags;

	spin_lock_irqsave(&mdt_lock, flags);

	toc_idx = md_ssid_to_toc_idx(ssid);
	toc = &minidump_table.toc[toc_idx];

	if (md_num_regions >= MAX_NUM_ENTRIES) {
		printk_deferred("Maximum entries reached\n");
		ret = -ENOMEM;
		goto out;
	}

	toc_init = 0;
	if (toc->ss_toc &&
	    (toc->ss_toc->md_ss_enable_status == MD_SS_ENABLED)) {
		toc_init = 1;
		if (toc->ss_toc->ss_region_count >= MD_MAX_TOC_REGIONS) {
			printk_deferred("Maximum regions in minidump table reached\n");
			ret = -ENOMEM;
			goto out;
		}
	}

	if (toc_init) {
		if (md_entry_num(entry, false) >= 0) {
			printk_deferred("Entry name already exist\n");
			ret = -EEXIST;
			goto out;
		}
		md_add_ss_toc(toc_idx, entry, false);
		md_add_elf_header(entry);
	}
	ret = md_num_regions;
	md_num_regions++;

out:
	spin_unlock_irqrestore(&mdt_lock, flags);

	return ret;
}

static int md_smem_add_region(const struct md_region *entry)
{
	return md_smem_add_region_ssid(entry, MD_SS_HLOS_ID);
}

static void md_smem_update_elf_header(int entryno, const struct md_region *entry)
{
	struct elfhdr *hdr = minidump_elfheader.ehdr;
	struct elf_shdr *shdr;
	struct elf_phdr *phdr;

	shdr = elf_section(hdr, entryno + 4);
	phdr = elf_program(hdr, entryno + 1);
	shdr->sh_addr = (elf_addr_t)entry->virt_addr;
	phdr->p_vaddr = entry->virt_addr;
	phdr->p_paddr = entry->phys_addr;
}

static int md_smem_update_region(int regno, const struct md_region *entry)
{
	int ret = 0;
	unsigned long flags;

	read_lock_irqsave(&mdt_remove_lock, flags);

	ret = md_update_ss_toc(regno, entry);
	if (!ret)
		md_smem_update_elf_header(regno, entry);

	read_unlock_irqrestore(&mdt_remove_lock, flags);

	return ret;
}

static int md_smem_get_available_region(void)
{
	int res = -EBUSY;
	unsigned long flags;

	spin_lock_irqsave(&mdt_lock, flags);
	res = MAX_NUM_ENTRIES - md_num_regions;
	spin_unlock_irqrestore(&mdt_lock, flags);

	return res;
}

static bool md_smem_md_enable(void)
{
	bool ret = false;
	unsigned long flags;

	spin_lock_irqsave(&mdt_lock, flags);
	if (minidump_table.md_ss_toc &&
		(minidump_table.md_ss_toc->md_ss_enable_status ==
		 MD_SS_ENABLED))
		ret = true;
	spin_unlock_irqrestore(&mdt_lock, flags);

	return ret;
}

static struct md_region md_smem_get_region(char *name)
{
	struct md_region *mdr = NULL, tmp = {0};
	int i, regno;

	regno = md_num_regions;
	for (i = 0; i < regno; i++) {
		mdr = &minidump_table.entry[i];
		if (!strcmp(mdr->name, name)) {
			tmp = *mdr;
			goto out;
		}
	}

out:
	return tmp;
}

static const struct md_ops md_smem_ops = {
	.init_md_table			= md_smem_init_md_table,
	.add_pending_entry		= md_smem_add_pending_entry,
	.add_header				= md_smem_add_header,
	.remove_region			= md_smem_remove_region,
	.add_region				= md_smem_add_region,
	.add_region_ssid		= md_smem_add_region_ssid,
	.update_region			= md_smem_update_region,
	.get_available_region	= md_smem_get_available_region,
	.md_enable				= md_smem_md_enable,
	.get_region				= md_smem_get_region,
};

static struct md_init_data md_smem_init_data = {
	.ops = &md_smem_ops,
};

static int minidump_smem_driver_probe(struct platform_device *pdev)
{
	return msm_minidump_driver_probe(&md_smem_init_data);
}

static const struct of_device_id msm_minidump_smem_of_match[] = {
	{ .compatible = "qcom,minidump" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm_minidump_smem_of_match);

static struct platform_driver msm_minidump_smem_driver = {
	.driver = {
		.name = "qcom-minidump",
		.of_match_table = msm_minidump_smem_of_match,
	},
	.probe = minidump_smem_driver_probe,
};

static int __init minidump_smem_init(void)
{
	return platform_driver_register(&msm_minidump_smem_driver);
}

subsys_initcall(minidump_smem_init);

static void __exit minidump_smem_exit(void)
{
	platform_driver_unregister(&msm_minidump_smem_driver);
}
module_exit(minidump_smem_exit);

MODULE_LICENSE("GPL");
