/*
 * Copyright (c) 2019 Tavish Naruka <tavishnaruka@gmail.com>
 * Copyright (c) 2023 Nordic Semiconductor ASA
 * Copyright (c) 2023 Antmicro <www.antmicro.com>
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include <stdio.h>

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/storage/disk_access.h>
#include <zephyr/logging/log.h>
#include <zephyr/fs/fs.h>
#include <ff.h>
#include "exerciser_app.h"

LOG_MODULE_REGISTER(exerciser_sd, LOG_LEVEL_INF);

/*
 * FatFs can only mount volume strings listed in _VOLUME_STRS in ffconf.h.
 * Overlay sets mmc disk-name = "SD".
 */
#define DISK_DRIVE_NAME "SD"
#define DISK_MOUNT_PT   "/" DISK_DRIVE_NAME ":"
#define FS_RET_OK       FR_OK
#define MAX_PATH        128

static FATFS Z_GENERIC_SECTION(CONFIG_SD_BUFFER_SECTION) fat_fs;
static struct fs_mount_t mp = {
	.type = FS_FATFS,
	.fs_data = &fat_fs,
};

static const char *disk_mount_pt = DISK_MOUNT_PT;

static int lsdir(const char *path);
static int sd_operations(const char *base_path);

void sd_thread(void)
{
	static const char *disk_pdrv = DISK_DRIVE_NAME;
	uint64_t memory_size_mb;
	uint32_t block_count;
	uint32_t block_size;

	if (disk_access_ioctl(disk_pdrv, DISK_IOCTL_CTRL_INIT, NULL) != 0) {
		LOG_ERR("Storage init ERROR!");
		return;
	}

	if (disk_access_ioctl(disk_pdrv, DISK_IOCTL_GET_SECTOR_COUNT, &block_count) == 0) {
		LOG_INF("Block count %u", block_count);
		if (disk_access_ioctl(disk_pdrv, DISK_IOCTL_GET_SECTOR_SIZE, &block_size) == 0) {
			LOG_INF("Sector size %u", block_size);
			memory_size_mb = (uint64_t)block_count * block_size;
			LOG_INF("Memory Size(MB) %u", (uint32_t)(memory_size_mb >> 20));
		} else {
			LOG_ERR("Unable to get sector size");
		}
	} else {
		LOG_ERR("Unable to get sector count");
	}

	if (disk_access_ioctl(disk_pdrv, DISK_IOCTL_CTRL_DEINIT, NULL) != 0) {
		LOG_ERR("Storage deinit ERROR!");
	}

	while (1) {
		int res;

		mp.mnt_point = disk_mount_pt;

		res = fs_mount(&mp);
		if (res == FS_RET_OK) {
			LOG_INF("Disk mounted successfully.");

			lsdir(disk_mount_pt);

			res = sd_operations(disk_mount_pt);
			if (res != 0) {
				LOG_ERR("SD file operations failed (%d)", res);
			}

			res = fs_unmount(&mp);
			if (res != FS_RET_OK) {
				LOG_ERR("Error unmounting disk: %d", res);
			} else {
				LOG_INF("Disk unmounted successfully.");
			}
		} else {
			LOG_ERR("Error mounting disk: %d", res);
		}

		k_sleep(K_MSEC(5000));
	}
}

static int lsdir(const char *path)
{
	int res;
	struct fs_dir_t dirp;
	static struct fs_dirent entry;
	int count = 0;

	fs_dir_t_init(&dirp);

	res = fs_opendir(&dirp, path);
	if (res) {
		LOG_ERR("Error opening dir %s [%d]", path, res);
		return res;
	}

	LOG_INF("Listing dir %s ...", path);
	for (;;) {
		res = fs_readdir(&dirp, &entry);

		if (res || entry.name[0] == 0) {
			break;
		}

		if (entry.type == FS_DIR_ENTRY_DIR) {
			LOG_INF("[DIR ] %s", entry.name);
		} else {
			LOG_INF("[FILE] %s (size = %zu)", entry.name, entry.size);
		}
		count++;
	}

	fs_closedir(&dirp);
	if (res == 0) {
		res = count;
	}

	return res;
}

static int sd_operations(const char *base_path)
{
	char path[MAX_PATH];
	struct fs_file_t file;
	int ret;

	LOG_INF("--- SD Card File Operations ---");

	snprintf(path, sizeof(path), "%s/%s", base_path, "test.txt");

	fs_file_t_init(&file);

	ret = fs_open(&file, path, FS_O_CREATE | FS_O_WRITE);
	if (ret) {
		LOG_ERR("Failed to create file %s (%d)", path, ret);
		return ret;
	}
	LOG_INF("File created: %s", path);

	const char msg1[] = "Hello from Zephyr SD card!\n";

	ret = fs_write(&file, msg1, strlen(msg1));
	if (ret < 0) {
		LOG_ERR("Failed to write (%d)", ret);
		fs_close(&file);
		return ret;
	}
	LOG_INF("Wrote %d bytes", ret);

	fs_close(&file);

	ret = fs_open(&file, path, FS_O_READ);
	if (ret) {
		LOG_ERR("Failed to reopen file for reading (%d)", ret);
		return ret;
	}

	char read_buf[64] = {0};

	ret = fs_read(&file, read_buf, sizeof(read_buf) - 1);
	if (ret < 0) {
		LOG_ERR("Read error (%d)", ret);
		fs_close(&file);
		return ret;
	}

	LOG_INF("Read %d bytes: %s", ret, read_buf);

	fs_close(&file);

	ret = fs_open(&file, path, FS_O_WRITE | FS_O_APPEND);
	if (ret) {
		LOG_ERR("Failed to open for append (%d)", ret);
		return ret;
	}

	const char msg2[] = "Appending another line.\n";

	ret = fs_write(&file, msg2, strlen(msg2));
	if (ret < 0) {
		LOG_ERR("Append error (%d)", ret);
		fs_close(&file);
		return ret;
	}

	LOG_INF("Appended %d bytes", ret);
	fs_close(&file);

	LOG_INF("Directory before deleting file:");
	lsdir(base_path);

	LOG_INF("Deleting file: %s", path);

	ret = fs_unlink(path);
	if (ret) {
		LOG_ERR("File delete failed (%d)", ret);
		return ret;
	}

	LOG_INF("File deleted successfully.");

	LOG_INF("Directory after deleting file:");
	lsdir(base_path);

	return 0;
}
