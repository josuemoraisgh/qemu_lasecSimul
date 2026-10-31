/*
 * CPU timers state API
 *
 * Copyright 2020 SUSE LLC
 *
 * This work is licensed under the terms of the GNU GPL, version 2 or later.
 * See the COPYING file in the top-level directory.
 *
 */
#ifndef SYSEMU_CPU_TIMERS_H
#define SYSEMU_CPU_TIMERS_H

#include "qemu/timer.h"

/* init the whole cpu timers API, including icount, ticks, and cpu_throttle */
void cpu_timers_init(void);

/* icount - Instruction Counter API */

/*
 * icount enablement state:
 *
 * 0 = Disabled - Do not count executed instructions.
 * 1 = Enabled - Fixed conversion of insn to ns via "shift" option
 * 2 = Enabled - Runtime adaptive algorithm to compute shift
 */
#ifdef CONFIG_TCG
extern int use_icount;
#define icount_enabled() (use_icount)
#else
#define icount_enabled() 0
#endif

/*
 * Update the icount with the executed instructions. Called by
 * cpus-tcg vCPU thread so the main-loop can see time has moved forward.
 */
void icount_update(CPUState *cpu);

/* get raw icount value */
int64_t icount_get_raw(void);

/* return the virtual CPU time in ns, based on the instruction counter. */
//int64_t icount_get(void);
int64_t icount_get_ns(void);

/*
 * convert an instruction counter value to ns, based on the icount shift.
 * This shift is set as a fixed value with the icount "shift" option
 * (precise mode), or it is constantly approximated and corrected at
 * runtime in adaptive mode.
 */
int64_t icount_to_ns(int64_t icount);

/* configure the icount options, including "shift" */
void icount_configure(QemuOpts *opts, Error **errp);

/* used by tcg vcpu thread to calc icount budget */
int64_t icount_round(int64_t count);
/* LasecSimul: virtual ps per retired instruction (= the guest CPU clock period). */
void icount_set_ps_per_inst(double ps);
/* LasecSimul: VNEXT_B real-time lockstep -- each instruction costs `dilation` (>= 1) CPU periods.
 * Call only while no vCPU executes (the instruction budget in flight uses the old rate). */
void icount_set_time_dilation(double dilation);
/* LasecSimul (see softmmu/icount.c): instructions `cpu` may execute on its own clock before the next
 * timer (`deadline_ns` from the global clock), the vCPU quantum or a pending lockstep sync. */
int64_t icount_cpu_budget(CPUState *cpu, int64_t deadline_ns);
/* LasecSimul: `cpu` got no budget because it is ahead of a slower vCPU -- idle until it catches up. */
bool icount_cpu_waits(CPUState *cpu);
/* LasecSimul: QEMU_CLOCK_VIRTUAL outside guest execution -- the slowest vCPU that is not halted. */
int64_t icount_get_global_ns(void);
/* LasecSimul: per vCPU (cpu_index < max), the virtual ns spent executing and the instructions executed
 * since the previous call, which resets them; NULL arrays only reset. Returns how many were filled. */
int icount_take_cpu_activity(double *busy_ns, int64_t *insns, int max);

/* if the CPUs are idle, start accounting real time to virtual clock. */
void icount_start_warp_timer(void);
void icount_account_warp_timer(void);
void icount_notify_exit(void);

/*
 * CPU Ticks and Clock
 */

/* Caller must hold BQL */
void cpu_enable_ticks(void);
/* Caller must hold BQL */
void cpu_disable_ticks(void);

/*
 * return the time elapsed in VM between vm_start and vm_stop.
 * cpu_get_ticks() uses units of the host CPU cycle counter.
 */
int64_t cpu_get_ticks(void);

/*
 * Returns the monotonic time elapsed in VM, i.e.,
 * the time between vm_start and vm_stop
 */
int64_t cpu_get_clock(void);

void qemu_timer_notify_cb(void *opaque, QEMUClockType type);

/* get the VIRTUAL clock and VM elapsed ticks via the cpus accel interface */
int64_t cpus_get_virtual_clock(void);
int64_t cpus_get_elapsed_ticks(void);

#endif /* SYSEMU_CPU_TIMERS_H */
