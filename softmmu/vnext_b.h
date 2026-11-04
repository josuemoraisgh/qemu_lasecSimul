#pragma once

/* E118 (EVIDENCE.md, 2026-09-05): explicit publish outcome for every VNEXT_B ring producer.
 * Replaces the old binary "published or fatal" shape, which conflated an ordinary full ring
 * (occupancy == depth, meant to be a wait condition) with a genuine invariant violation
 * (occupancy > depth, meant to be unrecoverable) -- see EVIDENCE.md E118 for the full account of
 * why that conflation caused a real INVALID_BOOT.
 *
 *   VNEXT_PUBLISHED    -- accepted into the ring; write_seq advanced.
 *   VNEXT_WOULD_BLOCK  -- ring genuinely full (occupancy == depth). Not fatal. A real-vCPU caller
 *                         (current_cpu != NULL) never observes this value: vnext_b_gpio_write()
 *                         blocks that vCPU and replays the whole guest instruction once credit
 *                         returns (see cpu_loop_exit_restore() in its implementation), so from a
 *                         guest MMIO write handler's point of view the call simply does not return
 *                         until it can report PUBLISHED. A non-vCPU caller (current_cpu == NULL --
 *                         a bottom half or timer callback, e.g. ESP32 UART's TX BH) DOES observe
 *                         this value and must keep its own unsent payload and retry later; it must
 *                         never busy-loop, never stop any CPU, and never treat this as an error.
 *   VNEXT_FATAL        -- occupancy > depth: a real ring-invariant violation (should be
 *                         unreachable once every producer honors WOULD_BLOCK correctly). Session-
 *                         terminating, exactly as before.
 */
typedef enum {
    VNEXT_PUBLISHED = 0,
    VNEXT_WOULD_BLOCK = 1,
    VNEXT_FATAL = 2,
} VnextPublishResult;

int vnext_b_main(int argc, char **argv);
bool vnext_b_active(void);
/* Exact lockstep (see vnext_b.c): true while every vCPU is held, virtual clock frozen, waiting for
 * the Core. cpu_can_run()/cpu_thread_is_idle() and the icount warp honour it. */
bool vnext_b_lockstep_hold(void);
/* Per-vCPU clocks (softmmu/icount.c): a vCPU ahead of the global clock that needs a sync waits for
 * the others to reach its instant. True for that vCPU meanwhile (cpu_can_run()/cpu_thread_is_idle()). */
bool vnext_b_lockstep_sync_wait(CPUState *cpu);
/* Any vCPU waiting for its sync instant (the icount warp must not move the clock past it). */
bool vnext_b_lockstep_sync_pending(void);
/* Earliest instant (QEMU_CLOCK_VIRTUAL, ns) another vCPU waits to sync at, 0 if none: `cpu` must stop
 * there so the global clock reaches it. */
int64_t vnext_b_lockstep_sync_limit_ns(CPUState *cpu);
/* RR TCG loop, BQL held, between vCPU executions: issues a waiting sync once the global clock
 * reached its instant. */
void vnext_b_lockstep_sync_poll(void);
/* Called by the GPIO model right before it reads GPIO_IN/GPIO_IN1 for a guest load. May not
 * return: syncs with the Core and replays the load (cpu_loop_exit_restore). */
void vnext_b_lockstep_input_barrier(void);
/* Real-time lockstep: host time a vCPU just spent executing guest code (the RR TCG loop, around
 * each tcg_cpus_exec()). Only that time shrinks when instructions cost more virtual time. */
void vnext_b_lockstep_account_exec(int64_t host_ns);
/* accel/tcg/translate-all.c diagnostics: TBs generated (one_shot: from outside RAM, uncached). */
uint64_t lasec_tcg_tb_gen_count(bool one_shot, uint64_t *last_one_shot_pc);
VnextPublishResult vnext_b_gpio_write(uint64_t address, uint64_t value);
uint64_t vnext_b_gpio_read(uint64_t address);
uint64_t vnext_b_register_read(uint64_t address);
/* MMIO read of something the Core already produced but QEMU has not received yet: sync now and replay. */
void vnext_b_lockstep_sync_barrier(void);
/* A device timer needs what the Core produced up to now: hold the vCPUs at this instant until it caught up. */
void vnext_b_lockstep_hold_now(void);
/* Voltage on an ADC pad (0..7 = ADC1_CH0..7, 8..17 = ADC2_CH0..9) in tenths of mV, from the snapshot. */
uint32_t vnext_b_adc_pad_tenths_mv(unsigned pad);
/* Counter of PCNT unit 0..7 (signed 16 bits), from the snapshot. */
int32_t vnext_b_pcnt_count(unsigned unit);
/* MCPWM TIMERn_STATUS of timer unit * 3 + n, from the snapshot. */
uint32_t vnext_b_mcpwm_timer_status(unsigned index);
/* TWAI controller state from the snapshot: SR bits TBS..BS | TEC << 8 | REC << 16 (0x3C without vNext-B:
 * waiting for bus-free, there is no bus). */
uint32_t vnext_b_twai_state(void);
/* Touch sensor: external capacitance of a SENS channel (0.1 pF) and the last probe the Core finished. */
uint32_t vnext_b_touch_cap_tenths_pf(unsigned channel);
uint32_t vnext_b_touch_done_seq(void);
bool vnext_b_i2c_submit(uint32_t bus, uint32_t flags, uint64_t period_ns,
                        const uint8_t *tx, uint32_t tx_len, uint32_t rx_len);
uint64_t vnext_b_diag_lane0_exhaustion_count(void);
uint64_t vnext_b_diag_lane0_last_exhaustion_virtual_ns(void);
/* True once lane 0 has credit again after a non-vCPU producer observed VNEXT_WOULD_BLOCK there
 * (LASECSIMUL_VNEXT_B_LANE_DEPTH-friendly: works at any configured depth). A backlogged producer
 * (e.g. the ESP32 I2C continuation timer) may poll this from its own retry entry point in addition to
 * being notified via esp32_i2c_vnext_credit_available(); it is cheap (one load, no lock). */
bool vnext_b_lane_has_credit(uint32_t lane);
void vnext_b_note_nonvcpu_backlog(uint32_t lane);

/* E129 (EVIDENCE.md, 2026-09-05): hw/misc/esp32_dport.c's esp32_cache_ill_read() needs
 * cpu_stop_current()/cpu_loop_exit_restore() (the same VNEXT_B backpressure-replay idiom this file
 * already uses) to suspend only the specific load/fetch that lands on an externally-disabled
 * DROM0/IRAM0 region, without stalling the rest of APP CPU's execution (see EVIDENCE.md E128 for
 * the deadlock this replaces). esp32_dport.c is compiled into libcommon.fa (target-independent),
 * which cannot include exec/exec-all.h (pulls in the target's own cpu.h) -- this file is compiled
 * per-target already (softmmu/meson.build) and provides every other cpu_loop_exit_restore() call
 * site in this fork for exactly that reason. Never returns -- the caller's own state (mask bits,
 * diagnostics) must already be fully updated before calling this. (Not annotated G_NORETURN here:
 * that macro's own fallback definition, glib-compat.h, is not reliably in scope at every one of
 * this header's inclusion points -- confirmed by a failed build attempt via softmmu/simuliface.c.
 * The definition in vnext_b.c carries the annotation instead, where exec/exec-all.h -- already
 * required there for cpu_loop_exit_restore() itself -- guarantees it.) */
void vnext_cache_wait_suspend_current_cpu(void);
