/*
 * Copyright (c) 2018-2019, ARM Limited and Contributors. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <platform_def.h>

#include <arch_helpers.h>
#include <common/debug.h>
#include <lib/bakery_lock.h>
#include <lib/mmio.h>

#include <rpi_hw.h>

#include <drivers/rpi3/mailbox/rpi3_mbox.h>

/*
 * One million polls is about 55 ms on a Pi 4. The VPU needs about 130 ms to
 * answer RPI_MBOX_NOTIFY_REBOOT (it powers PCIe down first), so allow ~0.5 s.
 */
#define RPI3_MAILBOX_MAX_RETRIES	U(10000000)

/*
 * One request at a time. There is a single pair of mailboxes and a reply
 * names nothing but its buffer, so a core that read another core's reply
 * could not give it back. A bakery lock, in coherent memory: a core on its
 * way down sends its request with its data cache off. Callers still need a
 * request buffer of their own each; the lock is only held in here.
 */
#if defined(IMAGE_BL31)
static DEFINE_BAKERY_LOCK(rpi3_mbox_lock);
#define rpi3_mbox_lock_get()		bakery_lock_get(&rpi3_mbox_lock)
#define rpi3_mbox_lock_release()	bakery_lock_release(&rpi3_mbox_lock)
#else
/* The earlier images run on one core */
#define rpi3_mbox_lock_get()
#define rpi3_mbox_lock_release()
#endif

static enum rpi3_mbox_result rpi3_vc_mailbox_exchange(uintptr_t addr)
{
	uint32_t st, data;
	unsigned int retries;

	/* Wait until the outbound mailbox is empty */
	retries = 0U;

	do {
		st = mmio_read_32(RPI3_MBOX_BASE + RPI3_MBOX1_STATUS_OFFSET);

		retries++;
		if (retries == RPI3_MAILBOX_MAX_RETRIES) {
			ERROR("rpi3: mbox: Send request timeout\n");
			return RPI3_MBOX_SEND_TIMEOUT;
		}

	} while ((st & RPI3_MBOX_STATUS_EMPTY_MASK) == 0U);

	/* Send base address of this message to start request */
	mmio_write_32(RPI3_MBOX_BASE + RPI3_MBOX1_WRITE_OFFSET,
		      RPI3_CHANNEL_ARM_TO_VC | (uint32_t) addr);

	/* Wait until the inbound mailbox holds the reply to this request */
	retries = 0U;

	for (;;) {
		do {
			st = mmio_read_32(RPI3_MBOX_BASE + RPI3_MBOX0_STATUS_OFFSET);

			retries++;
			if (retries == RPI3_MAILBOX_MAX_RETRIES) {
				ERROR("rpi3: mbox: Receive response timeout\n");
				return RPI3_MBOX_RECEIVE_TIMEOUT;
			}

		} while ((st & RPI3_MBOX_STATUS_EMPTY_MASK) != 0U);

		/* Get location and channel */
		data = mmio_read_32(RPI3_MBOX_BASE + RPI3_MBOX0_READ_OFFSET);

		if (data == (RPI3_CHANNEL_ARM_TO_VC | (uint32_t)addr)) {
			return RPI3_MBOX_REPLY;
		}

		/*
		 * A reply to a request that was not sent from here, which
		 * its sender did not collect. It cannot be put back, and
		 * the reply to this request is still to come.
		 */
		WARN("rpi3: mbox: discarded a reply to someone else: 0x%08x\n",
		     data);
	}
}

/*******************************************************************************
 * Routine to send requests to the VideoCore using the mailboxes.
 ******************************************************************************/
enum rpi3_mbox_result rpi3_vc_mailbox_request_send(rpi3_mbox_request_t *req,
						 int req_size)
{
	enum rpi3_mbox_result result;
	/* This is the location of the request buffer */
	uintptr_t addr = (uintptr_t)req;

	/* Make sure that the changes are seen by the VideoCore */
	flush_dcache_range(addr, req_size);

	rpi3_mbox_lock_get();
	result = rpi3_vc_mailbox_exchange(addr);
	rpi3_mbox_lock_release();

	/* Make sure that the data seen by the CPU is up to date */
	inv_dcache_range(addr, req_size);
	return result;
}
