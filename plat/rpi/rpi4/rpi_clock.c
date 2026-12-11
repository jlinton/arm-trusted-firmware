/*
 * Copyright (c) 2018-2019, ARM Limited and Contributors. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <assert.h>

#include <platform_def.h>

#include <arch_helpers.h>

#include <common/debug.h>
#include <drivers/rpi3/mailbox/rpi3_mbox.h>
#include <lib/cassert.h>
#include <plat/common/platform.h>

/*
 * One request buffer per core: a request is filled in before the exchange
 * with the VideoCore, which is the only part done under a lock, and read
 * afterwards. Each on cache lines of its own, as the exchange flushes and
 * invalidates the whole buffer.
 */
static uint8_t __aligned(CACHE_WRITEBACK_GRANULE)
	rpi3_mbox_buffer[PLATFORM_CORE_COUNT][RPI3_MBOX_BUFFER_SIZE];

CASSERT((RPI3_MBOX_BUFFER_SIZE % CACHE_WRITEBACK_GRANULE) == 0,
	assert_mbox_buffers_share_no_cache_line);

static rpi3_mbox_request_t *rpi4_my_mbox_request(void)
{
	return (rpi3_mbox_request_t *)rpi3_mbox_buffer[plat_my_core_pos()];
}

/*******************************************************************************
 * Request board revision. Returns the revision and 0 on success, -1 on error.
 ******************************************************************************/
int rpi4_vc_get_board_revision(uint32_t *revision)
{
	uint32_t tag_request_size = sizeof(uint32_t);
	rpi3_mbox_request_t *req = rpi4_my_mbox_request();

	assert(revision != NULL);

	req->size = RPI3_MBOX_BUFFER_SIZE;
	req->code = RPI3_MBOX_PROCESS_REQUEST;

	req->tags[0] = RPI3_TAG_HARDWARE_GET_BOARD_REVISION;
	req->tags[1] = tag_request_size; /* Space available for the response */
	req->tags[2] = RPI3_TAG_REQUEST;
	req->tags[3] = 0; /* Placeholder for the response */

	req->tags[4] = RPI3_TAG_END;

	rpi3_vc_mailbox_request_send(req, RPI3_MBOX_BUFFER_SIZE);

	if (req->code != RPI3_MBOX_REQUEST_SUCCESSFUL) {
		ERROR("rpi4: mbox: Code = 0x%08x\n", req->code);
		return -1;
	}

	if (req->tags[2] != (RPI3_TAG_IS_RESPONSE | tag_request_size)) {
		ERROR("rpi4: mbox: get board revision failed (0x%08x)\n",
		      req->tags[2]);
		return -1;
	}

	*revision = req->tags[3];

	return 0;
}

int rpi4_vc_get_clock(uint32_t *clock)
{
	uint32_t tag_request_size = sizeof(uint32_t)*2;
	rpi3_mbox_request_t *req = rpi4_my_mbox_request();

	assert(revision != NULL);

//	VERBOSE("rpi4: mbox: Sending request at %p\n", (void *)req);

	req->size = RPI3_MBOX_BUFFER_SIZE;
	req->code = RPI3_MBOX_PROCESS_REQUEST;

	req->tags[0] = RPI_MBOX_GET_CLOCK_RATE;
	req->tags[1] = tag_request_size; /* Space available for the response */
	req->tags[2] = RPI3_TAG_REQUEST;
	req->tags[3] = RPI_MBOX_CLOCK_RATE_ARM;

	req->tags[4] = 0; /* Placeholder for the response */
	req->tags[5] = RPI3_TAG_END;

	rpi3_vc_mailbox_request_send(req, RPI3_MBOX_BUFFER_SIZE);

	if (req->code != RPI3_MBOX_REQUEST_SUCCESSFUL) {
		ERROR("rpi4: mbox: Code = 0x%08x\n", req->code);
		return -1;
	}

	if (req->tags[2] != (RPI3_TAG_IS_RESPONSE | tag_request_size)) {
		ERROR("rpi4: mbox: get clock revision failed (0x%08x)\n",
		      req->tags[2]);
		return -1;
	}

	*clock = req->tags[4];

	return 0;
}

int rpi4_vc_max_clock(uint32_t *clock)
{
	uint32_t tag_request_size = sizeof(uint32_t)*2;
	rpi3_mbox_request_t *req = rpi4_my_mbox_request();

	assert(revision != NULL);

//	VERBOSE("rpi4: mbox: Sending request at %p\n", (void *)req);

	req->size = RPI3_MBOX_BUFFER_SIZE;
	req->code = RPI3_MBOX_PROCESS_REQUEST;

	req->tags[0] = RPI_MBOX_GET_MAX_CLOCK_RATE;
	req->tags[1] = tag_request_size; /* Space available for the response */
	req->tags[2] = RPI3_TAG_REQUEST;
	req->tags[3] = RPI_MBOX_CLOCK_RATE_ARM;

	req->tags[4] = 0; /* Placeholder for the response */
	req->tags[5] = RPI3_TAG_END;

	rpi3_vc_mailbox_request_send(req, RPI3_MBOX_BUFFER_SIZE);

	if (req->code != RPI3_MBOX_REQUEST_SUCCESSFUL) {
		ERROR("rpi4: mbox: Code = 0x%08x\n", req->code);
		return -1;
	}

	if (req->tags[2] != (RPI3_TAG_IS_RESPONSE | tag_request_size)) {
		ERROR("rpi4: mbox: get clock revision failed (0x%08x)\n",
		      req->tags[2]);
		return -1;
	}

	*clock = req->tags[4];

	return 0;
}


int rpi4_vc_set_pwm(uint32_t val)
{
	uint32_t tag_request_size = sizeof(uint32_t)*3;
	rpi3_mbox_request_t *req = rpi4_my_mbox_request();

	assert(revision != NULL);

	VERBOSE("rpi4: mbox: Sending set pwm at %p\n", (void *)req);

	req->size = RPI3_MBOX_BUFFER_SIZE;
	req->code = RPI3_MBOX_PROCESS_REQUEST;

	req->tags[0] = RPI_MBOX_SET_POE_HAT_VAL;
	req->tags[1] = tag_request_size; /* Space available for the response */
	req->tags[2] = RPI3_TAG_REQUEST;
	req->tags[3] = 0;   // default PWM
	req->tags[4] = val; // speed
	req->tags[5] = 0;   // speed
	req->tags[6] = RPI3_TAG_END;

	rpi3_vc_mailbox_request_send(req, RPI3_MBOX_BUFFER_SIZE);

	if (req->code != RPI3_MBOX_REQUEST_SUCCESSFUL) {
		ERROR("rpi4: mbox: set pwm Code = 0x%08x\n", req->code);
		return -1;
	}

	if (req->tags[2] != (RPI3_TAG_IS_RESPONSE | tag_request_size)) {
		ERROR("rpi4: mbox: set pwm failed (0x%08x)\n",
		      req->tags[2]);
		return -1;
	}

	return 0;
}


int rpi4_vc_set_power(uint32_t device,uint32_t state, uint32_t wait)
{
	uint32_t tag_request_size = sizeof(uint32_t)*2;
	rpi3_mbox_request_t *req = rpi4_my_mbox_request();

	assert(revision != NULL);

	VERBOSE("rpi4: mbox: Sending set power at %p\n", (void *)req);

	req->size = RPI3_MBOX_BUFFER_SIZE;
	req->code = RPI3_MBOX_PROCESS_REQUEST;

	req->tags[0] = RPI_MBOX_SET_POWER_STATE;
	req->tags[1] = tag_request_size; /* Space available for the response */
	req->tags[2] = RPI3_TAG_REQUEST;
	req->tags[3] = device;   // Current PWM
	req->tags[4] = (state ? RPI_MBOX_POWER_STATE_ENABLE : 0) |
                   (wait ? RPI_MBOX_POWER_STATE_WAIT : 0);
	req->tags[5] = RPI3_TAG_END;

	rpi3_vc_mailbox_request_send(req, RPI3_MBOX_BUFFER_SIZE);

	if (req->code != RPI3_MBOX_REQUEST_SUCCESSFUL) {
		ERROR("rpi4: mbox: set power Code = 0x%08x\n", req->code);
		return -1;
	}

	if (req->tags[2] != (RPI3_TAG_IS_RESPONSE | tag_request_size)) {
		ERROR("rpi4: mbox: set power failed (0x%08x)\n", req->tags[2]);
		return -1;
	}

	return 0;
}

int rpi4_vc_set_ldo_reg(uint32_t state)
{
	uint32_t tag_request_size = sizeof(uint32_t);
	rpi3_mbox_request_t *req = rpi4_my_mbox_request();

	assert(revision != NULL);

	VERBOSE("rpi4: mbox: Sending set power at %p\n", (void *)req);

	req->size = RPI3_MBOX_BUFFER_SIZE;
	req->code = RPI3_MBOX_PROCESS_REQUEST;

	req->tags[0] = RPI_MBOX_SET_LDO_REGULATOR;
	req->tags[1] = tag_request_size; /* Space available for the response */
	req->tags[2] = RPI3_TAG_REQUEST;
	req->tags[3] = state;
	req->tags[4] = RPI3_TAG_END;

	rpi3_vc_mailbox_request_send(req, RPI3_MBOX_BUFFER_SIZE);

	if (req->code != RPI3_MBOX_REQUEST_SUCCESSFUL) {
		ERROR("rpi4: mbox: set power Code = 0x%08x\n", req->code);
		return -1;
	}

	if (req->tags[2] != (RPI3_TAG_IS_RESPONSE | tag_request_size)) {
		ERROR("rpi4: mbox: set LDO regulator state failed (0x%08x)\n", req->tags[2]);
		return -1;
	}

	return 0;
}

/*
 * Tell the VPU that the SoC is about to be reset, so it can power down what
 * would otherwise keep drawing power across the reset (PCIe and the VL805).
 * The tag has no payload. Only call this once the OS is done with its devices.
 */
static int rpi4_vc_power_request(uint32_t tag)
{
	rpi3_mbox_request_t *req = rpi4_my_mbox_request();

	VERBOSE("rpi4: mbox: Sending power request 0x%x at %p\n", tag, (void *)req);

	req->size = RPI3_MBOX_BUFFER_SIZE;
	req->code = RPI3_MBOX_PROCESS_REQUEST;

	req->tags[0] = tag;
	req->tags[1] = 0; /* No request or response data */
	req->tags[2] = RPI3_TAG_REQUEST;
	req->tags[3] = RPI3_TAG_END;

	rpi3_vc_mailbox_request_send(req, RPI3_MBOX_BUFFER_SIZE);

	if (req->code != RPI3_MBOX_REQUEST_SUCCESSFUL) {
		ERROR("rpi4: mbox: power request 0x%x code = 0x%08x\n", tag, req->code);
		return -1;
	}

	if (req->tags[2] != RPI3_TAG_IS_RESPONSE) {
		ERROR("rpi4: mbox: power request 0x%x failed (0x%08x)\n", tag, req->tags[2]);
		return -1;
	}

	return 0;
}

int rpi4_vc_notify_reboot(void)
{
	return rpi4_vc_power_request(RPI_MBOX_NOTIFY_REBOOT);
}

int rpi4_vc_system_off(void)
{
	return rpi4_vc_power_request(RPI_MBOX_SYSTEM_OFF);
}

/*
 * Returns after the wake-up: the VPU holds the reply while suspended. The two
 * words name the VC peripheral interrupt lines (0 to 31, 32 to 63) that end
 * the suspend besides the VPU's own wake sources.
 */
enum rpi4_vpu_suspend_result rpi4_vc_system_suspend(uint32_t wake_lines_low,
						   uint32_t wake_lines_high)
{
	rpi3_mbox_request_t *req = rpi4_my_mbox_request();

	req->size = RPI3_MBOX_BUFFER_SIZE;
	req->code = RPI3_MBOX_PROCESS_REQUEST;

	req->tags[0] = RPI_MBOX_SYSTEM_SUSPEND;
	req->tags[1] = 2U * sizeof(uint32_t);
	req->tags[2] = RPI3_TAG_REQUEST;
	req->tags[3] = wake_lines_low;
	req->tags[4] = wake_lines_high;
	req->tags[5] = RPI3_TAG_END;

	enum rpi3_mbox_result result = rpi3_vc_mailbox_request_send(req,
								 RPI3_MBOX_BUFFER_SIZE);
	if (result == RPI3_MBOX_SEND_TIMEOUT) {
		return RPI4_VPU_SUSPEND_NOT_SENT;
	}
	if (result == RPI3_MBOX_RECEIVE_TIMEOUT) {
		return RPI4_VPU_SUSPEND_NO_REPLY;
	}

	if (req->code != RPI3_MBOX_REQUEST_SUCCESSFUL) {
		ERROR("rpi4: mbox: suspend request code = 0x%08x\n", req->code);
		return RPI4_VPU_SUSPEND_REFUSED;
	}

	if (req->tags[2] != RPI3_TAG_IS_RESPONSE) {
		ERROR("rpi4: mbox: suspend request failed (0x%08x)\n", req->tags[2]);
		return RPI4_VPU_SUSPEND_REFUSED;
	}

	return RPI4_VPU_SUSPENDED;
}
