/*
 * Copyright (c) 2019-2024, Arm Limited and Contributors. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef RPI3_MBOX_H
#define RPI3_MBOX_H

#include <stdint.h>

/* This struct must be aligned to 16 bytes */
typedef struct __packed __aligned(16) rpi3_mbox_request {
	uint32_t	size; /* Buffer size in bytes */
	uint32_t	code; /* Request/response code */
	uint32_t	tags[0];
} rpi3_mbox_request_t;

/* VideoCore -> ARM */
#define RPI3_MBOX0_READ_OFFSET		ULL(0x00000000)
#define RPI3_MBOX0_PEEK_OFFSET		ULL(0x00000010)
#define RPI3_MBOX0_SENDER_OFFSET	ULL(0x00000014)
#define RPI3_MBOX0_STATUS_OFFSET	ULL(0x00000018)
#define RPI3_MBOX0_CONFIG_OFFSET	ULL(0x0000001C)
/* ARM -> VideoCore */
#define RPI3_MBOX1_WRITE_OFFSET		ULL(0x00000020)
#define RPI3_MBOX1_PEEK_OFFSET		ULL(0x00000030)
#define RPI3_MBOX1_SENDER_OFFSET	ULL(0x00000034)
#define RPI3_MBOX1_STATUS_OFFSET	ULL(0x00000038)
#define RPI3_MBOX1_CONFIG_OFFSET	ULL(0x0000003C)
/* Mailbox status constants */
#define RPI3_MBOX_STATUS_FULL_MASK	U(0x80000000) /* Set if full */
#define RPI3_MBOX_STATUS_EMPTY_MASK	U(0x40000000) /* Set if empty */

#define RPI3_MBOX_BUFFER_SIZE		U(256)

/* Constants to perform a request/check the status of a request. */
#define RPI3_MBOX_PROCESS_REQUEST	U(0x00000000)
#define RPI3_MBOX_REQUEST_SUCCESSFUL	U(0x80000000)
#define RPI3_MBOX_REQUEST_ERROR		U(0x80000001)

/* Command constants */
#define RPI3_TAG_HARDWARE_GET_BOARD_REVISION	U(0x00010002)
#define RPI_MBOX_SET_POWER_STATE                U(0x00028001)
#define RPI_MBOX_GET_CLOCK_RATE					U(0x00030002)
#define RPI_MBOX_GET_MAX_CLOCK_RATE				U(0x00030004)
#define RPI_MBOX_GET_MIN_CLOCK_RATE				U(0x00030007)
#define RPI_MBOX_NOTIFY_REBOOT                  U(0x00030048)
#define RPI_MBOX_SYSTEM_OFF                     U(0x00ff0002)
#define RPI_MBOX_SYSTEM_SUSPEND                 U(0x00ff0003)
#define RPI_MBOX_GET_POE_HAT_VAL                U(0x00030049)
#define RPI_MBOX_SET_POE_HAT_VAL                U(0x00030050)
#define RPI_MBOX_SET_LDO_REGULATOR              U(0x00030056)
#define RPI_MBOX_SET_CLOCK_RATE					U(0x00038002)

#define RPI3_TAG_END				U(0x00000000)

#define RPI3_TAG_REQUEST		U(0x00000000)
#define RPI3_TAG_IS_RESPONSE		U(0x80000000) /* Set if response */
#define RPI3_TAG_RESPONSE_LENGTH_MASK	U(0x7FFFFFFF)

#define RPI3_CHANNEL_ARM_TO_VC		U(0x8)
#define RPI3_CHANNEL_MASK		U(0xF)

#define RPI_MBOX_CLOCK_RATE_EMMC				 U(0x000000001)
#define RPI_MBOX_CLOCK_RATE_UART				 U(0x000000002)
#define RPI_MBOX_CLOCK_RATE_ARM					 U(0x000000003)
#define RPI_MBOX_CLOCK_RATE_CORE				 U(0x000000004)
#define RPI_MBOX_CLOCK_RATE_V3D					 U(0x000000005)
#define RPI_MBOX_CLOCK_RATE_H264				 U(0x000000006)
#define RPI_MBOX_CLOCK_RATE_ISP					 U(0x000000007)
#define RPI_MBOX_CLOCK_RATE_SDRAM				 U(0x000000008)
#define RPI_MBOX_CLOCK_RATE_PIXEL				 U(0x000000009)
#define RPI_MBOX_CLOCK_RATE_PWM					 U(0x00000000a)


#define RPI_MBOX_POWER_STATE_ENABLE                           1
#define RPI_MBOX_POWER_STATE_WAIT                             2


enum rpi3_mbox_result {
	RPI3_MBOX_REPLY,
	RPI3_MBOX_SEND_TIMEOUT,
	RPI3_MBOX_RECEIVE_TIMEOUT,
};

enum rpi4_vpu_suspend_result {
	RPI4_VPU_SUSPENDED,
	RPI4_VPU_SUSPEND_REFUSED,
	RPI4_VPU_SUSPEND_NOT_SENT,
	RPI4_VPU_SUSPEND_NO_REPLY,
};

enum rpi3_mbox_result rpi3_vc_mailbox_request_send(rpi3_mbox_request_t *req,
						 int req_size);
enum rpi4_vpu_suspend_result rpi4_vc_system_suspend(uint32_t wake_lines_low,
						   uint32_t wake_lines_high);

#endif
