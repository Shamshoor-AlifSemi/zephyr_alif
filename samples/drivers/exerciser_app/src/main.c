/*
 * Copyright (c) Alif Semiconductor
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include "exerciser_app.h"

LOG_MODULE_REGISTER(exerciser_main, LOG_LEVEL_INF);

/* Thread stack size and priority */
#define STACK_SIZE 1024
#define BLINKY_PRIORITY 4

K_THREAD_STACK_DEFINE(blinky_stack, 512);
struct k_thread blinky_thread_data;

#define OSPI_PRIORITY 4

K_THREAD_STACK_DEFINE(ospi_stack, STACK_SIZE * 2);
struct k_thread ospi_thread_data;

#define SPI_PRIORITY 4

K_THREAD_STACK_DEFINE(spi_stack, STACK_SIZE * 1);
struct k_thread spi_thread_data;

#define SD_PRIORITY 4

K_THREAD_STACK_DEFINE(sd_stack, STACK_SIZE * 4);
struct k_thread sd_thread_data;

#define USB_PRIORITY 2

K_THREAD_STACK_DEFINE(usb_stack, STACK_SIZE * 4);
struct k_thread usb_thread_data;

#define CODEC_PRIORITY 4

K_THREAD_STACK_DEFINE(codec_stack, STACK_SIZE * 8);
struct k_thread codec_thread_data;

#define BMI323_PRIORITY 4

K_THREAD_STACK_DEFINE(bmi323_stack, STACK_SIZE * 2);
struct k_thread bmi323_thread_data;

/* Function to start all exerciser threads */
void start_all_exerciser_threads(void)
{
	/* Create the blinky thread */
	k_tid_t tidb = k_thread_create(&blinky_thread_data, blinky_stack,
			K_THREAD_STACK_SIZEOF(blinky_stack),
			(k_thread_entry_t)blinky_thread,
			NULL, NULL, NULL, BLINKY_PRIORITY, 3, K_NO_WAIT);
	if (tidb == NULL) {
		LOG_ERR("Error creating Blinky Thread");
	} else {
		LOG_INF("Blinky thread started");
	}

	/* Create the OSPI thread */
	k_tid_t tido = k_thread_create(&ospi_thread_data, ospi_stack,
			K_THREAD_STACK_SIZEOF(ospi_stack),
			(k_thread_entry_t)ospi_thread,
			NULL, NULL, NULL, OSPI_PRIORITY, 4, K_NO_WAIT);
	if (tido == NULL) {
		LOG_ERR("Error creating Ospi Thread");
	} else {
		LOG_INF("OSPI thread started");
	}

	/* Create the SPI thread */
	k_tid_t tids = k_thread_create(&spi_thread_data, spi_stack, STACK_SIZE*1,
			(k_thread_entry_t)spi_thread,
			NULL, NULL, NULL, SPI_PRIORITY, 4, K_NO_WAIT);
	if (tids == NULL) {
		LOG_ERR("Error creating SPI Master Thread");
	} else {
		LOG_INF("SPI thread started");
	}

	/* Create the SD thread */
	k_tid_t tidsd = k_thread_create(&sd_thread_data, sd_stack, STACK_SIZE*4,
			(k_thread_entry_t)sd_thread,
			NULL, NULL, NULL, SD_PRIORITY, 4, K_NO_WAIT);
	if (tidsd == NULL) {
		LOG_ERR("Error creating SD thread");
	} else {
		LOG_INF("SD thread started");
	}

	/* Create the USB thread */
	k_tid_t tidu = k_thread_create(&usb_thread_data, usb_stack, STACK_SIZE*4,
			(k_thread_entry_t)usb_thread,
			NULL, NULL, NULL, USB_PRIORITY, 8, K_NO_WAIT);
	if (tidu == NULL) {
		LOG_ERR("Error creating USB thread");
	} else {
		LOG_INF("USB thread started");
	}

	/* Create the BMI323 thread */
	k_tid_t tidbmi = k_thread_create(&bmi323_thread_data, bmi323_stack, STACK_SIZE*2,
			(k_thread_entry_t)bmi323_thread,
			NULL, NULL, NULL, BMI323_PRIORITY, 2, K_NO_WAIT);
	if (tidbmi == NULL) {
		LOG_ERR("Error creating BMI323 thread");
	} else {
		LOG_INF("BMI323 thread started");
	}

	/* Create the Codec thread */
	k_tid_t tidcodec = k_thread_create(&codec_thread_data, codec_stack, STACK_SIZE*8,
			(k_thread_entry_t)codec_thread,
			NULL, NULL, NULL, CODEC_PRIORITY, 3, K_NO_WAIT);
	if (tidcodec == NULL) {
		LOG_ERR("Error creating Codec thread");
	} else {
		LOG_INF("Codec thread started");
	}

	LOG_INF("All exerciser threads started successfully!");
}

int main(void)
{
#ifdef CONFIG_SHELL
	/* Shell control mode - wait for user command */
	LOG_INF("Exerciser App - Shell Control Mode");
	LOG_INF("Use 'start_exerciser' command to start all threads");
	LOG_INF("Shell ready. Type 'help' for available commands.");
#else
	/* Auto-start mode - start all threads immediately */
	LOG_INF("Exerciser App - Auto-start Mode");
	LOG_INF("Starting all exerciser threads...");
	start_all_exerciser_threads();
#endif
	
	return 0;
}

