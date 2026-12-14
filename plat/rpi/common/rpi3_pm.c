/*
 * Copyright (c) 2015-2024, Arm Limited and Contributors. All rights reserved.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <assert.h>

#include <platform_def.h>

#include <arch_helpers.h>
#include <common/debug.h>
#include <drivers/console.h>
#include <context.h>
#include <lib/bakery_lock.h>
#include <lib/el3_runtime/context_mgmt.h>
#include <lib/mmio.h>
#include <lib/psci/psci.h>
#include <plat/common/platform.h>

#include <rpi_hw.h>

#ifdef RPI_HAVE_GIC
#include <drivers/arm/gicv2.h>
#endif

#ifdef PLAT_RPI3_TM_HOLD_STATE_SUSPEND
#include <cortex_a72.h>
#include <drivers/rpi3/mailbox/rpi3_mbox.h>
#endif

/* Registers on top of RPI3_PM_BASE. */
#define RPI3_PM_RSTC_OFFSET		ULL(0x0000001C)
#define RPI3_PM_RSTS_OFFSET		ULL(0x00000020)
#define RPI3_PM_WDOG_OFFSET		ULL(0x00000024)
/* Watchdog constants */
#define RPI3_PM_PASSWORD		U(0x5A000000)
#define RPI3_PM_RSTC_WRCFG_MASK		U(0x00000030)
#define RPI3_PM_RSTC_WRCFG_FULL_RESET	U(0x00000020)
/*
 * The RSTS register is used by the VideoCore firmware when booting the
 * Raspberry Pi to know which partition to boot from. The partition value is
 * formed by bits 0, 2, 4, 6, 8 and 10. Partition 63 is used by said firmware
 * to indicate halt.
 */
#define RPI3_PM_RSTS_WRCFG_HALT		U(0x00000555)

/* Make composite power state parameter till power level 0 */
#if PSCI_EXTENDED_STATE_ID

#define rpi3_make_pwrstate_lvl0(lvl0_state, pwr_lvl, type) \
		(((lvl0_state) << PSTATE_ID_SHIFT) | \
		 ((type) << PSTATE_TYPE_SHIFT))

#else

#define rpi3_make_pwrstate_lvl0(lvl0_state, pwr_lvl, type) \
		(((lvl0_state) << PSTATE_ID_SHIFT) | \
		 ((pwr_lvl) << PSTATE_PWR_LVL_SHIFT) | \
		 ((type) << PSTATE_TYPE_SHIFT))

#endif /* PSCI_EXTENDED_STATE_ID */

#define rpi3_make_pwrstate_lvl1(lvl1_state, lvl0_state, pwr_lvl, type) \
		(((lvl1_state) << PLAT_LOCAL_PSTATE_WIDTH) | \
		 rpi3_make_pwrstate_lvl0(lvl0_state, pwr_lvl, type))

/*
 *  The table storing the valid idle power states. Ensure that the
 *  array entries are populated in ascending order of state-id to
 *  enable us to use binary search during power state validation.
 *  The table must be terminated by a NULL entry.
 */
static const unsigned int rpi3_pm_idle_states[] = {
	/* State-id - 0x01 */
	rpi3_make_pwrstate_lvl1(PLAT_LOCAL_STATE_RUN, PLAT_LOCAL_STATE_RET,
				MPIDR_AFFLVL0, PSTATE_TYPE_STANDBY),
	/* State-id - 0x02 */
	rpi3_make_pwrstate_lvl1(PLAT_LOCAL_STATE_RUN, PLAT_LOCAL_STATE_OFF,
				MPIDR_AFFLVL0, PSTATE_TYPE_POWERDOWN),
	/* State-id - 0x22 */
	rpi3_make_pwrstate_lvl1(PLAT_LOCAL_STATE_OFF, PLAT_LOCAL_STATE_OFF,
				MPIDR_AFFLVL1, PSTATE_TYPE_POWERDOWN),
	0,
};

/*******************************************************************************
 * Platform handler called to check the validity of the power state
 * parameter. The power state parameter has to be a composite power state.
 ******************************************************************************/
static int rpi3_validate_power_state(unsigned int power_state,
				     psci_power_state_t *req_state)
{
	unsigned int state_id;
	int i;

	assert(req_state != 0);

	/*
	 *  Currently we are using a linear search for finding the matching
	 *  entry in the idle power state array. This can be made a binary
	 *  search if the number of entries justify the additional complexity.
	 */
	for (i = 0; rpi3_pm_idle_states[i] != 0; i++) {
		if (power_state == rpi3_pm_idle_states[i]) {
			break;
		}
	}

	/* Return error if entry not found in the idle state array */
	if (!rpi3_pm_idle_states[i]) {
		return PSCI_E_INVALID_PARAMS;
	}

	i = 0;
	state_id = psci_get_pstate_id(power_state);

	/* Parse the State ID and populate the state info parameter */
	while (state_id) {
		req_state->pwr_domain_state[i++] = state_id &
						PLAT_LOCAL_PSTATE_MASK;
		state_id >>= PLAT_LOCAL_PSTATE_WIDTH;
	}

	return PSCI_E_SUCCESS;
}

/*******************************************************************************
 * Platform handler called when a CPU is about to enter standby.
 ******************************************************************************/
static void rpi3_cpu_standby(plat_local_state_t cpu_state)
{
	assert(cpu_state == PLAT_LOCAL_STATE_RET);

	/*
	 * Enter standby state.
	 * dsb is good practice before using wfi to enter low power states
	 */
	dsb();
	wfi();
}

static void rpi3_pwr_domain_off(const psci_power_state_t *target_state)
{
#ifdef RPI_HAVE_GIC
	gicv2_cpuif_disable();
#endif
}

/*******************************************************************************
 * Platform handler called when a power domain is about to be turned on. The
 * mpidr determines the CPU to be turned on.
 ******************************************************************************/
static int rpi3_pwr_domain_on(u_register_t mpidr)
{
	int rc = PSCI_E_SUCCESS;
	unsigned int pos = plat_core_pos_by_mpidr(mpidr);
	uintptr_t hold_base = PLAT_RPI3_TM_HOLD_BASE;

	assert(pos < PLATFORM_CORE_COUNT);

	hold_base += pos * PLAT_RPI3_TM_HOLD_ENTRY_SIZE;

	mmio_write_64(hold_base, PLAT_RPI3_TM_HOLD_STATE_GO);
	/* No cache maintenance here, hold_base is mapped as device memory. */

	/* Make sure that the write has completed */
	dsb();
	isb();

	sev();

	return rc;
}

/*******************************************************************************
 * Platform handler called when a power domain has just been powered on after
 * being turned off earlier. The target_state encodes the low power state that
 * each level has woken up from.
 ******************************************************************************/
static void rpi3_pwr_domain_on_finish(const psci_power_state_t *target_state)
{
	assert(target_state->pwr_domain_state[MPIDR_AFFLVL0] ==
					PLAT_LOCAL_STATE_OFF);

#ifdef RPI_HAVE_GIC
	gicv2_pcpu_distif_init();
	gicv2_cpuif_enable();
#endif
}

void __dead2 plat_secondary_cold_boot_setup(void);

#ifdef PLAT_RPI3_TM_HOLD_STATE_SUSPEND
/*******************************************************************************
 * CPU_SUSPEND to a power-down state.
 *
 * Nothing on the BCM2711 removes power from a core or resets it yet, so the
 * power-down is emulated the same way as CPU_OFF: the PSCI framework saves
 * what it has to and takes the core out of coherency, the core waits in WFI,
 * and when an interrupt ends the WFI it re-enters BL31 through the warm entry
 * point, as it would after a real power-down. That exercises the complete
 * suspend and resume path, ready for the VPU to gate the cluster for real.
 *
 * A real reset would also restore the Cortex-A72 controls that the core's
 * power-down routine changes (prefetchers in CPUECTLR_EL1 and CPUACTLR_EL1,
 * the OS double lock). Here they are saved before that routine runs and put
 * back before the warm entry. The GIC CPU interface is left enabled so that
 * the wake-up interrupt can end the WFI.
 ******************************************************************************/
DEFINE_RENAME_SYSREG_RW_FUNCS(a72_cpuectlr_el1, CORTEX_A72_ECTLR_EL1)
DEFINE_RENAME_SYSREG_RW_FUNCS(a72_cpuactlr_el1, CORTEX_A72_CPUACTLR_EL1)
DEFINE_SYSREG_RW_FUNCS(osdlr_el1)

/* Read back with the data cache off: one cache line each, cleaned to memory */
static struct {
	uint64_t cpuectlr;
	uint64_t cpuactlr;
} __aligned(CACHE_WRITEBACK_GRANULE) rpi4_core_controls[PLATFORM_CORE_COUNT];

/*
 * SYSTEM_SUSPEND. The request is passed to the VPU, which gates the cluster
 * clock, keeps SDRAM in self-refresh with the PLLs off, and answers once a
 * wake source it watches has fired and everything is running again. No core
 * loses power or state, so the wake-up continues as for CPU_SUSPEND.
 *
 * Implemented by plat/rpi/rpi4/rpi_clock.c; without it the suspend ends at
 * once.
 */
#pragma weak rpi4_vc_system_suspend
enum rpi4_vpu_suspend_result rpi4_vc_system_suspend(uint32_t wake_lines_low,
						   uint32_t wake_lines_high)
{
	return RPI4_VPU_SUSPEND_NOT_SENT;
}

enum rpi4_suspend_request {
	RPI4_SUSPEND_WFI,
	RPI4_SUSPEND_CLUSTER,
	RPI4_SUSPEND_SYSTEM,
};

/*
 * Set for the core whose suspend goes to the VPU, with the VC peripheral
 * interrupt lines the VPU is to watch; read with the data cache off. One
 * cache line per core: several can be on their way down at once.
 */
static struct __aligned(CACHE_WRITEBACK_GRANULE) {
	enum rpi4_suspend_request request;
	uint32_t wake_lines[2];
	uint32_t suspends_seen;
} rpi4_vpu_suspend[PLATFORM_CORE_COUNT];

/*
 * A core decides to ask the VPU some time before it sends the request. If
 * another core was woken and came back down in between, both have decided,
 * and the second would send its request when the first one's suspend is
 * over and the system is running again. So the suspends are counted, and a
 * core only sends its request if none has happened since it decided. Lock
 * and count are in coherent memory: they are used with the data cache off.
 */
static DEFINE_BAKERY_LOCK(rpi4_vpu_suspend_lock);
static uint32_t rpi4_vpu_suspends __section(".tzfw_coherent_mem");
/* Cores parked in EL3 with no armed timer, protected by the suspend lock. */
static uint32_t rpi4_cores_without_timer __section(".tzfw_coherent_mem");

static bool rpi4_timer_armed(u_register_t control)
{
	return (control & (CNTP_CTL_ENABLE_BIT | CNTP_CTL_IMASK_BIT)) ==
	       CNTP_CTL_ENABLE_BIT;
}

/*
 * The same VPU suspend also serves the cluster idle state, when it is safe.
 * With the cluster clock gated nothing the GIC signals can end the state,
 * and the VPU can read neither the GIC nor any register that follows it.
 * What the VPU can watch are the 64 VC peripheral interrupt lines, which are
 * interrupt IDs 96 to 159 here. So the lines the OS has enabled among the
 * ones below are passed along with the request, and the VPU ends the suspend
 * when one of them is raised; the interrupt is then still pending for the
 * OS. The VPU also watches the wake button and the console UART's receive
 * FIFO by itself.
 *
 * For CPU_SUSPEND, the last core into cluster power-down uses the enabled
 * shared interrupts as a heuristic for suspend-to-idle. The cluster stays
 * clocked if any enabled shared interrupt falls outside the VPU wake mask
 * or any core has an enabled, unmasked ARM timer.
 *
 * TODO: To gate the cluster with ARM timers armed, pass the earliest wake
 * deadline to the VPU and account for elapsed time on resume. The ARM
 * counter stops with the cluster clock, and the VPU cannot see the timer
 * PPIs. The shared-interrupt mask alone cannot identify suspend-to-idle.
 */
#define RPI4_GIC_ENABLE_WORDS		U(8)	/* interrupt IDs 0 to 255 */
#define RPI4_VC_LINES_ENABLE_WORD	U(3)	/* IDs 96 to 127: VC lines 0 to 31 */
/* The mini UART (line 29) */
#define RPI4_WAKE_LINES_LOW		BIT_32(29)
/* The four GPIO banks (lines 49 to 52) and the PL011 UARTs (line 57) */
#define RPI4_WAKE_LINES_HIGH		((U(0xf) << (49 - 32)) | BIT_32(57 - 32))

/*
 * Collect the enabled wake lines. Returns true if no other shared interrupt
 * is enabled.
 */
static bool rpi4_collect_wake_lines(uint32_t wake_lines[2])
{
	bool only_these = true;

	/* Word 0 is the per-core interrupts; each core's are its own */
	for (unsigned int word = 1U; word < RPI4_GIC_ENABLE_WORDS; word++) {
		uint32_t enabled = mmio_read_32(RPI4_GIC_GICD_BASE + GICD_ISENABLER +
						(word << 2));

		if (word == RPI4_VC_LINES_ENABLE_WORD) {
			wake_lines[0] = enabled & RPI4_WAKE_LINES_LOW;
			enabled &= ~RPI4_WAKE_LINES_LOW;
		} else if (word == (RPI4_VC_LINES_ENABLE_WORD + 1U)) {
			wake_lines[1] = enabled & RPI4_WAKE_LINES_HIGH;
			enabled &= ~RPI4_WAKE_LINES_HIGH;
		}
		if (enabled != 0U) {
			only_these = false;
		}
	}

	return only_these;
}

static void rpi4_get_sys_suspend_power_state(psci_power_state_t *req_state)
{
	for (unsigned int i = MPIDR_AFFLVL0; i <= PLAT_MAX_PWR_LVL; i++) {
		req_state->pwr_domain_state[i] = PLAT_LOCAL_STATE_OFF;
	}
}

static uintptr_t rpi4_my_hold_entry(void)
{
	return PLAT_RPI3_TM_HOLD_BASE +
	       (plat_my_core_pos() * PLAT_RPI3_TM_HOLD_ENTRY_SIZE);
}

/* Called with the data cache still on, before the core's power-down routine */
static void rpi4_pwr_domain_suspend_early(const psci_power_state_t *target_state)
{
	unsigned int pos = plat_my_core_pos();

	rpi4_core_controls[pos].cpuectlr = read_a72_cpuectlr_el1();
	rpi4_core_controls[pos].cpuactlr = read_a72_cpuactlr_el1();
	flush_dcache_range((uintptr_t)&rpi4_core_controls[pos],
			   sizeof(rpi4_core_controls[pos]));

	/*
	 * The caller's x0 still holds the function it called: the context is
	 * only rewritten for the resume entry point on the way back up.
	 */
	u_register_t fid = read_ctx_reg(get_gpregs_ctx(cm_get_context(NON_SECURE)),
					CTX_GPREG_X0);

	bool only_wake_lines = rpi4_collect_wake_lines(rpi4_vpu_suspend[pos].wake_lines);

	enum rpi4_suspend_request request = RPI4_SUSPEND_WFI;
	if ((fid == PSCI_SYSTEM_SUSPEND_AARCH64) ||
	    (fid == PSCI_SYSTEM_SUSPEND_AARCH32)) {
		request = RPI4_SUSPEND_SYSTEM;
	} else if (only_wake_lines &&
		   (target_state->pwr_domain_state[MPIDR_AFFLVL1] == PLAT_LOCAL_STATE_OFF)) {
		request = RPI4_SUSPEND_CLUSTER;
	}

	rpi4_vpu_suspend[pos].request = request;
	rpi4_vpu_suspend[pos].suspends_seen = rpi4_vpu_suspends;
	flush_dcache_range((uintptr_t)&rpi4_vpu_suspend[pos],
			   sizeof(rpi4_vpu_suspend[pos]));
}

static void rpi4_pwr_domain_suspend(const psci_power_state_t *target_state)
{
	/* Only a core that is powering down waits for its wake-up interrupt */
	if (target_state->pwr_domain_state[MPIDR_AFFLVL0] != PLAT_LOCAL_STATE_OFF) {
		return;
	}

	/* No cache maintenance: the hold entries are device memory */
	mmio_write_64(rpi4_my_hold_entry(), PLAT_RPI3_TM_HOLD_STATE_SUSPEND);
	dsb();
	isb();
}

static void rpi4_pwr_domain_suspend_finish(const psci_power_state_t *target_state)
{
	/* What a core that really lost power would need again */
	gicv2_pcpu_distif_init();
	gicv2_cpuif_enable();
}

static void __dead2 rpi3_watchdog_reset(void);

static int rpi4_suspend_power_down(const psci_power_state_t *target_state)
{
	assert(target_state->pwr_domain_state[MPIDR_AFFLVL0] == PLAT_LOCAL_STATE_OFF);
	unsigned int pos = plat_my_core_pos();
	void (*warm_entrypoint)(void) =
		(void (*)(void))mmio_read_64(PLAT_RPI3_TM_ENTRYPOINT);

	mmio_write_64(rpi4_my_hold_entry(), PLAT_RPI3_TM_HOLD_STATE_WAIT);
	dsb();

	enum rpi4_vpu_suspend_result result = RPI4_VPU_SUSPEND_NOT_SENT;
	enum rpi4_suspend_request request = rpi4_vpu_suspend[pos].request;
	bool no_timer = (request != RPI4_SUSPEND_SYSTEM) &&
			!rpi4_timer_armed(read_cntp_ctl_el0()) &&
			!rpi4_timer_armed(read_cntv_ctl_el0()) &&
			!rpi4_timer_armed(read_cnthp_ctl_el2());

	if (no_timer || request != RPI4_SUSPEND_WFI) {
		bakery_lock_get(&rpi4_vpu_suspend_lock);
		if (no_timer) {
			rpi4_cores_without_timer |= BIT_32(pos);
		}

		/*
		 * A core can return to the OS only after clearing its bit.
		 * TODO: PSCI releases its coordination locks before cores set
		 * these bits. The cluster requester can check too early and
		 * fall back to WFI, leaving a later-arriving core with no way
		 * to delegate this idle interval to the VPU.
		 */
		bool cluster_ready = (request == RPI4_SUSPEND_CLUSTER) &&
			(rpi4_cores_without_timer == (BIT_32(PLATFORM_CORE_COUNT) - 1U));
		if ((request == RPI4_SUSPEND_SYSTEM || cluster_ready) &&
		    rpi4_vpu_suspends == rpi4_vpu_suspend[pos].suspends_seen) {
			/*
			 * The VPU stops the cluster's clock while it holds
			 * the request and answers after the wake-up. Nothing
			 * has to be pending for this core to carry on; the
			 * others are in the WFI below and stay there until
			 * the OS sends for them.
			 */
			result = rpi4_vc_system_suspend(rpi4_vpu_suspend[pos].wake_lines[0],
						     rpi4_vpu_suspend[pos].wake_lines[1]);
			if (result == RPI4_VPU_SUSPEND_NO_REPLY) {
				/* The VPU may still gate the ARM clock after the timeout. */
				ERROR("rpi4: suspend reply missing, resetting\n");
				rpi3_watchdog_reset();
			}
			if (result == RPI4_VPU_SUSPENDED) {
				rpi4_vpu_suspends++;
			}
		}
		bakery_lock_release(&rpi4_vpu_suspend_lock);
	}

	if (result != RPI4_VPU_SUSPENDED && request != RPI4_SUSPEND_SYSTEM) {
		/*
		 * A non-secure interrupt only ends a WFI at EL3 while it is
		 * routed to EL3. It is not taken here: PSTATE masks it, and it
		 * is still pending when the core is back in the normal world.
		 */
		u_register_t scr = read_scr_el3();

		write_scr_el3(scr | SCR_IRQ_BIT | SCR_FIQ_BIT);
		isb();
		wfi();
		write_scr_el3(scr);
		isb();
	}

	if (no_timer) {
		bakery_lock_get(&rpi4_vpu_suspend_lock);
		rpi4_cores_without_timer &= ~BIT_32(pos);
		bakery_lock_release(&rpi4_vpu_suspend_lock);
	}

	write_a72_cpuactlr_el1(rpi4_core_controls[pos].cpuactlr);
	write_a72_cpuectlr_el1(rpi4_core_controls[pos].cpuectlr);
	write_osdlr_el1(0);
	isb();

	if (request == RPI4_SUSPEND_SYSTEM && result != RPI4_VPU_SUSPENDED) {
		return result == RPI4_VPU_SUSPEND_REFUSED ? PSCI_E_DENIED : PSCI_E_INTERN_FAIL;
	}

	/* bl31_warm_entrypoint() expects the MMU off, as after a reset */
	disable_mmu_el3();
	warm_entrypoint();
	panic();
}
#endif /* PLAT_RPI3_TM_HOLD_STATE_SUSPEND */

static void __dead2 rpi3_pwr_down_wfi(
		const psci_power_state_t *target_state)
{
	uintptr_t hold_base = PLAT_RPI3_TM_HOLD_BASE;
	unsigned int pos = plat_my_core_pos();

	if (pos == 0) {
		/*
		 * The secondaries will always be in a wait
		 * for warm boot on reset, but the BSP needs
		 * to be able to distinguish between waiting
		 * for warm boot (e.g. after psci_off, waiting
		 * for psci_on) and a cold boot.
		 */
		mmio_write_64(hold_base, PLAT_RPI3_TM_HOLD_STATE_BSP_OFF);
		/* No cache maintenance here, we run with caches off already. */
		dsb();
		isb();
	}

	/*
	 * Setting RMR_EL3.RR only asserts the core's WARMRSTREQ output signal,
	 * it is up to the SoC to turn that request into an actual core reset.
	 * That does not happen on the BCM2711 (Raspberry Pi 4): the core just
	 * keeps executing, ends up spinning in a WFI loop and never re-enters
	 * the holding pen. Nobody is then watching the mailbox slot that
	 * rpi3_pwr_domain_on() writes the "go" flag into, so PSCI_CPU_ON
	 * reports success while the core never comes back. That breaks CPU
	 * hotplug, and with it kexec, which offlines the secondary cores
	 * before handing over to the next kernel.
	 *
	 * Enter the holding pen from software instead, which is what this
	 * platform did before the warm reset was introduced. Everything the
	 * reset would have taken care of has already been done by the PSCI
	 * framework by the time we get here - this core's data cache has been
	 * flushed and disabled and the core has left the coherency domain -
	 * except for turning the MMU off, which both plat_wait_for_warm_boot()
	 * and bl31_warm_entrypoint() expect. bl31_warm_entrypoint() runs the
	 * CPU reset handler, so the core rejoins the coherency domain when it
	 * is turned back on.
	 */
	disable_mmu_el3();
	plat_secondary_cold_boot_setup(); /* does not return */
}

/*******************************************************************************
 * Platform handlers for system reset and system off.
 ******************************************************************************/

/* 10 ticks (Watchdog timer = Timer clock / 16) */
#define RESET_TIMEOUT	U(10)

static void __dead2 rpi3_watchdog_reset(void)
{
	uint32_t rstc;

	console_flush();

	dsbsy();
	isb();

	mmio_write_32(RPI3_PM_BASE + RPI3_PM_WDOG_OFFSET,
		      RPI3_PM_PASSWORD | RESET_TIMEOUT);

	rstc = mmio_read_32(RPI3_PM_BASE + RPI3_PM_RSTC_OFFSET);
	rstc &= ~RPI3_PM_RSTC_WRCFG_MASK;
	rstc |= RPI3_PM_PASSWORD | RPI3_PM_RSTC_WRCFG_FULL_RESET;
	mmio_write_32(RPI3_PM_BASE + RPI3_PM_RSTC_OFFSET, rstc);

	/*
	 * The VPU firmware uses the same watchdog. If it reloads the count
	 * before this reset happens, set the short timeout again, leaving each
	 * one 1 ms to expire (it takes about 0.15 ms).
	 */
	for (;;) {
		uint64_t start = read_cntpct_el0();

		while ((read_cntpct_el0() - start) < (plat_get_syscnt_freq2() / 1000U)) {
			isb();
		}
		mmio_write_32(RPI3_PM_BASE + RPI3_PM_WDOG_OFFSET,
			      RPI3_PM_PASSWORD | RESET_TIMEOUT);
	}
}

/*
 * Implemented by plat/rpi/rpi4/rpi_clock.c. Platforms without the VPU mailbox
 * helpers (rpi3, rpi5) get this no-op.
 */
#pragma weak rpi4_vc_notify_reboot
int rpi4_vc_notify_reboot(void)
{
	return 0;
}

#pragma weak rpi4_vc_system_off
int rpi4_vc_system_off(void)
{
	return -1;
}

static void __dead2 rpi3_system_reset(void)
{
	/* The VPU powers down PCIe/VL805, the radios and the audio LDO */
	rpi4_vc_notify_reboot();

	INFO("rpi3: PSCI_SYSTEM_RESET: Invoking watchdog reset\n");

	rpi3_watchdog_reset();
}

static void __dead2 rpi3_system_off(void)
{
	uint32_t rsts;

	if (rpi4_vc_system_off() == 0) {
		INFO("rpi3: PSCI_SYSTEM_OFF: delegated to VPU\n");
		for (;;) {
			wfi();
		}
	}

	/* The VPU powers down PCIe/VL805, the radios and the audio LDO */
	rpi4_vc_notify_reboot();

	INFO("rpi3: PSCI_SYSTEM_OFF: Invoking watchdog reset\n");

	/*
	 * This function doesn't actually make the Raspberry Pi turn itself off,
	 * the hardware doesn't allow it. It simply reboots it and the RSTS
	 * value tells the bootcode.bin firmware not to continue the regular
	 * bootflow and to stay in a low power mode.
	 */

	rsts = mmio_read_32(RPI3_PM_BASE + RPI3_PM_RSTS_OFFSET);
	rsts |= RPI3_PM_PASSWORD | RPI3_PM_RSTS_WRCFG_HALT;
	mmio_write_32(RPI3_PM_BASE + RPI3_PM_RSTS_OFFSET, rsts);

	rpi3_watchdog_reset();
}

/*******************************************************************************
 * Platform handlers and setup function.
 ******************************************************************************/
static const plat_psci_ops_t plat_rpi3_psci_pm_ops = {
	.cpu_standby = rpi3_cpu_standby,
	.pwr_domain_off = rpi3_pwr_domain_off,
	.pwr_domain_on = rpi3_pwr_domain_on,
	.pwr_domain_on_finish = rpi3_pwr_domain_on_finish,
	.pwr_domain_pwr_down = rpi3_pwr_down_wfi,
#ifdef PLAT_RPI3_TM_HOLD_STATE_SUSPEND
	.pwr_domain_suspend_pwrdown_early = rpi4_pwr_domain_suspend_early,
	.pwr_domain_suspend = rpi4_pwr_domain_suspend,
	.pwr_domain_suspend_finish = rpi4_pwr_domain_suspend_finish,
	.pwr_domain_suspend_power_down = rpi4_suspend_power_down,
	.get_sys_suspend_power_state = rpi4_get_sys_suspend_power_state,
#endif
	.system_off = rpi3_system_off,
	.system_reset = rpi3_system_reset,
	.validate_power_state = rpi3_validate_power_state,
};

int plat_setup_psci_ops(uintptr_t sec_entrypoint,
			const plat_psci_ops_t **psci_ops)
{
	uintptr_t *entrypoint = (void *) PLAT_RPI3_TM_ENTRYPOINT;

	*entrypoint = sec_entrypoint;
	*psci_ops = &plat_rpi3_psci_pm_ops;

	return 0;
}
