/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef LINUX_MMC_PARTITION_H
#define LINUX_MMC_PARTITION_H

#include <linux/types.h>

struct gendisk;
int mmc_blk_check_disk_range_wp(struct gendisk *disk, sector_t start, sector_t len);

#endif
