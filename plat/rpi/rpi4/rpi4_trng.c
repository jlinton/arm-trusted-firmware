/*
 * Copyright (c) 2026, Arm Limited and Contributors. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

/*
 * Entropy for the Arm TRNG firmware interface, from the BCM2711's RNG200.
 *
 * plat_entropy_setup() starts the generator if nothing has yet, with the
 * settings the UEFI RNG driver uses, so the two can share the device: each
 * word leaves the FIFO once, whoever reads it. plat_get_entropy() never
 * waits long: with too few words in the FIFO (the generator discards its
 * first bits after a start) it returns false and the caller gets NO_ENTROPY.
 */

#include <stdbool.h>
#include <stdint.h>

#include <common/debug.h>
#include <lib/mmio.h>
#include <plat/common/plat_trng.h>
#include <services/trng_svc.h>
#include <smccc_helpers.h>

#include <rpi_hw.h>

#define RNG200_CTRL			(RPI3_RNG_BASE + ULL(0x00))
#define RNG200_RNG_SOFT_RESET		(RPI3_RNG_BASE + ULL(0x04))
#define RNG200_RBG_SOFT_RESET		(RPI3_RNG_BASE + ULL(0x08))
#define RNG200_BIT_COUNT_THRESHOLD	(RPI3_RNG_BASE + ULL(0x10))
#define RNG200_INT_STATUS		(RPI3_RNG_BASE + ULL(0x18))
#define RNG200_FIFO_DATA		(RPI3_RNG_BASE + ULL(0x20))
#define RNG200_FIFO_COUNT		(RPI3_RNG_BASE + ULL(0x24))

#define RNG200_CTRL_RBGEN_MASK		U(0x1fff)
#define RNG200_CTRL_DIVISOR_SHIFT	U(13)
#define RNG200_CTRL_RUN			(RNG200_CTRL_RBGEN_MASK | \
					 (U(3) << RNG200_CTRL_DIVISOR_SHIFT))
#define RNG200_SOFT_RESET		U(0x1)
#define RNG200_INT_MASTER_FAIL_LOCKOUT	BIT_32(31)
#define RNG200_INT_NIST_FAIL		BIT_32(5)
#define RNG200_FIFO_COUNT_MASK		U(0xff)

/* Bits the generator discards after a start. */
#define RNG200_WARMUP_BITS		U(0x40000)
/* FIFO polls before giving up; the generator makes a word in a few. */
#define RNG200_FIFO_POLLS		U(1000)

DEFINE_SVC_UUID2(_plat_trng_uuid,
	0xd94859b5, 0x0394, 0x4d8a, 0xab, 0x01,
	0x35, 0xc8, 0x45, 0xea, 0xf5, 0xc9
);
uuid_t plat_trng_uuid;

static void rng200_start(void)
{
	mmio_write_32(RNG200_BIT_COUNT_THRESHOLD, RNG200_WARMUP_BITS);
	mmio_write_32(RNG200_CTRL, RNG200_CTRL_RUN);
}

/* Reset a generator that failed its own health tests and start it again. */
static void rng200_restart(void)
{
	mmio_clrbits_32(RNG200_CTRL, RNG200_CTRL_RBGEN_MASK);
	mmio_write_32(RNG200_INT_STATUS, 0xffffffffU);
	mmio_setbits_32(RNG200_RBG_SOFT_RESET, RNG200_SOFT_RESET);
	mmio_setbits_32(RNG200_RNG_SOFT_RESET, RNG200_SOFT_RESET);
	mmio_clrbits_32(RNG200_RNG_SOFT_RESET, RNG200_SOFT_RESET);
	mmio_clrbits_32(RNG200_RBG_SOFT_RESET, RNG200_SOFT_RESET);
	rng200_start();
}

static bool rng200_words_ready(uint32_t words)
{
	for (uint32_t poll = 0U; poll < RNG200_FIFO_POLLS; poll++) {
		uint32_t count = mmio_read_32(RNG200_FIFO_COUNT) &
				 RNG200_FIFO_COUNT_MASK;

		if (count >= words) {
			return true;
		}
	}

	return false;
}

bool plat_get_entropy(uint64_t *out)
{
	uint32_t status = mmio_read_32(RNG200_INT_STATUS);

	if ((status & (RNG200_INT_MASTER_FAIL_LOCKOUT |
		       RNG200_INT_NIST_FAIL)) != 0U) {
		ERROR("rpi4: RNG200 health test failed (%x); restarted\n",
		      status);
		rng200_restart();
		return false;
	}

	if (!rng200_words_ready(2U)) {
		return false;
	}

	*out = mmio_read_32(RNG200_FIFO_DATA);
	*out |= (uint64_t)mmio_read_32(RNG200_FIFO_DATA) << 32;

	return true;
}

void plat_entropy_setup(void)
{
	plat_trng_uuid = _plat_trng_uuid;

	if ((mmio_read_32(RNG200_CTRL) & RNG200_CTRL_RBGEN_MASK) == 0U) {
		rng200_start();
	}
}
