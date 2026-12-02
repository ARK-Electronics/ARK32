

/*
  ELF section placement for the flash layout tooling (app signature,
  file name). Not meaningful for the SITL build and mach-o (macOS) has
  a different section syntax, so it becomes a no-op there
 */
#ifdef __APPLE__
#	define AM32_FLASH_SECTION(name)
#else
#	define AM32_FLASH_SECTION(name) __attribute__((section(name)))
#endif

#ifndef USE_MAKE
// convenience defines for IDE builds without make - pick one board
// #define ARK_4IN1_F051
// #define MR_ESC_ARK32_A133
// #define AM32_SITL_CAN
#endif

// used to hold a port/pin in a single 16 bit integer
#define GPIO_PORT_PIN(portnum, pinnum) ((portnum) << 8 | (pinnum))

// GLOBAL
// #define USE_ADC_INPUT
// #define USE_ALKAS_DEBUG_LED

/**************************** ARK-supported board targets ****************************/
/* This fork builds only the boards below; the build discovers its target list
   from the FILE_NAME defines in this file (get_targets in make/tools.mk).
   The full upstream board list lives in am32-firmware/AM32. */

/*
 * Host-native SITL for ARK firmware development. The production board is
 * ARK_4IN1_F051; this target keeps the classic SITL ADC/dead-time scale
 * (matched to the 160 MHz host timer plant) so ZC fault-injection and
 * closed-loop regression tests stay honest. ARK-specific sense gains,
 * ramp ceilings, and MOTOR_KV for a given motor live in sitl.param under
 * Mcu/SITL/data/ARK_* and are applied when those plants are loaded.
 * DroneCAN stays enabled for calibration tools / mcast CI.
 */
#ifdef AM32_SITL_CAN
#	define FIRMWARE_NAME "ARK SITL"
#	define FILE_NAME "AM32_SITL_CAN"
#	define DRONECAN_SUPPORT 1
#	define DRONECAN_NODE_NAME "org.am32.sitl"
#	define HARDWARE_GROUP_SITL_A
#	define DEAD_TIME 80
#	define TARGET_STALL_PROTECTION_INTERVAL 20000
#	define TARGET_VOLTAGE_DIVIDER 110
#	define MILLIVOLT_PER_AMP 20
#	define CURRENT_OFFSET 0
#	define CURRENT_AUTO_OFFSET
#	define TARGET_MIN_BEMF_COUNTS 3
/* Model the ARK protection envelope: the SITL seed image and a DroneCAN param
 * erase must land where a shipped ARK ESC does, or the duty-limit tests verify
 * a board nobody ships. Same values as the ARK_G431_CAN block below. */
#	define TARGET_DEFAULT_TEMPERATURE_LIMIT 90
#	define TARGET_DEFAULT_CURRENT_LIMIT 100
#	define TARGET_DEFAULT_TEMP_DERATE_BAND 15
#	define TARGET_DEFAULT_INPUT_TYPE 0
#endif

/*
 * ARK_G4_12S_SITL_CAN: the SITL running the ARK 12S CAN (G431) zero-crossing
 * front end. ZC_FRONTEND_G431 (Inc/zc_frontend.h) selects the G431 fragment
 * and the G431 branches of the shared motor code, which AM32_SITL_CAN runs
 * stock. Pair it with a model that sets the sim.comparator_offwin_* front end
 * (Mcu/SITL/models/ark_12s_360kv_13x10_6s.json) to reproduce the 12S board's
 * PWM-window dependent comparator; see Mcu/SITL/tests/test_g4_low_duty_starts.py.
 */
#ifdef ARK_G4_12S_SITL_CAN
#	define FIRMWARE_NAME "ARK 12S SITL"
#	define FILE_NAME "ARK_G4_12S_SITL_CAN"
#	define ZC_FRONTEND_G431 1
/* ARK_G431_CAN motor-path values (that block, below): ramp regime ceilings,
 * factory ramp, and the poll-to-interrupt changeover. */
#	define RAMP_SPEED_LOW_RPM 3
#	define RAMP_SPEED_HIGH_RPM 8
#	define TARGET_DEFAULT_MAX_RAMP 5
#	define POLLING_MODE_THRESHOLD 5000
#	define DRONECAN_SUPPORT 1
#	define DRONECAN_NODE_NAME "org.am32.sitl"
#	define HARDWARE_GROUP_SITL_A
#	define DEAD_TIME 80
#	define TARGET_STALL_PROTECTION_INTERVAL 20000
#	define TARGET_VOLTAGE_DIVIDER 110
#	define MILLIVOLT_PER_AMP 20
#	define CURRENT_OFFSET 0
#	define CURRENT_AUTO_OFFSET
#	define TARGET_MIN_BEMF_COUNTS 3
#	define TARGET_DEFAULT_TEMPERATURE_LIMIT 90
#	define TARGET_DEFAULT_CURRENT_LIMIT 100
#	define TARGET_DEFAULT_TEMP_DERATE_BAND 15
#	define TARGET_DEFAULT_INPUT_TYPE 0
#endif

#ifdef ARK_G431_CAN
#	define FIRMWARE_NAME "ARK_G431_CAN"
#	define FILE_NAME "ARK_G431_CAN"
#	define DRONECAN_SUPPORT 1
#	define DRONECAN_NODE_NAME "com.ark_12s.esc"
/* UAVCAN hw version: PX4 board_id = (major << 8) | minor.
 * 0.71 → 71. Away from stock AM32 2.3 (515), ARK cannode 0.80-0.93,
 * and ArduPilot/AP_Periph's reserved 1000-19999 block. */
#	define DRONECAN_HW_VERSION_MAJOR 0
#	define DRONECAN_HW_VERSION_MINOR 71
#	define DEAD_TIME 80 /* 500 ns @ 160 MHz TIM1 (CKD=1) */

#	define HARDWARE_GROUP_G4_E
#	define TARGET_STALL_PROTECTION_INTERVAL 20000
/*
 * Comparator output blanking window, in TIM1 ticks (6.25 ns @ 160 MHz).
 * The G4 COMP can gate its own output from TIM1 OC5 while OC5REF is high;
 * the F051's COMP cannot, so this has no 4IN1 equivalent. Armed per
 * commutation step in changeCompInput() — ST force-low blanking is only
 * safe on falling-BEMF steps (see doc/g431-comp-blanking.md).
 *
 * Sizing. OC5 with CCR5=N holds OC5REF high for CNT < N, so the window is
 * the first N ticks of every PWM period, and the question is where the
 * switching transient actually sits inside that period:
 *
 *   CNT == 0            OCxREF rises; the low side turns OFF immediately.
 *   CNT == DEAD_TIME    the high side turns ON. This is the hard event —
 *                       the phase node slews a 50 V bus in 55-81 ns
 *                       (measured), ~500 ns to settle including the gate
 *                       transition, into low-side body-diode recovery.
 *
 * So the transient is at 500 ns, not at 0. The original 80 ticks blanked
 * [0, 500 ns) — the quiet dead-time interval — and un-gated the comparator
 * at the exact instant of the edge it was meant to reject. 160 ticks =
 * 1.0 us = DEAD_TIME plus the ~500 ns edge-and-settle, which is the
 * smallest window that actually covers it.
 *
 * Upper bound. Crossings that physically occur in the PWM off-window are
 * invisible to the comparator and are registered after turn-on (see the
 * turn-on-pileup compensation in bemf_zc.c); bench puts that detection
 * peak at 1.3-2.6 us, so 1.0 us clears it. On the steps that blank at all,
 * a crossing inside the window is not suppressed anyway — it is delayed to
 * the window close, at most 1.0 us late.
 *
 * Duty headroom. At the target's default 24 kHz (arr 6665) the 6% startup
 * tier is 400 ticks of on-time, so the window is 40% of it and the
 * comparator is live over [1.0, 2.5] us — which only just contains the
 * pile-up peak. That tier is the first thing to check on the bench, and
 * this is the single knob to sweep.
 */
#	define COMP_BLANK_TICKS 160
/*
 * Post-commutation search blank, in 64ths of the commutation interval. An
 * edge before this is the freewheel demag clamp on the phase that was just
 * released, not a crossing, so COMP1_2_3_IRQHandler discards it.
 *
 * 32 (= interval/2) is the historical value and the default; this exists to
 * make it sweepable, because a longer software blank is the closest thing G4
 * offers to the "run the comparator slow during startup" trick that other
 * families get from a COMP power mode. G4 comparators are fixed ultra-fast
 * and there is no speed/consumption field to trade away, so rejecting noise
 * in TIME is the only remaining axis.
 *
 * There is a hard ceiling and it is worth knowing before turning this up.
 * The schedule commutates waitTime = interval/2 - advance after a crossing,
 * so the NEXT crossing is due at interval/2 + advance, i.e. (32 + advance)
 * 64ths after commutation. auto_advance runs 13..23, putting the expected
 * crossing at 45..55/64. A blank past ~40 starts eating the margin at the
 * low-advance end, and past 45 it rejects the crossing it is waiting for.
 * Raise this only with bench data, and only against the advance schedule
 * actually in use.
 *
 * #ifndef so an A/B sweep can override it with -DZC_SEARCH_BLANK_64THS=N
 * the same way the ZC_FILTER_* tiers are overridden (runtime_loop.c). The
 * bare #define collided with -Werror on redefinition, which is why the
 * knob this comment calls sweepable was not actually sweepable.
 *
 * A 32/36/40 sweep was attempted on the RCINPOWER GTS 4715-360KV + 14x5.5
 * at 12S and its result was WITHDRAWN as invalid - see below - so this
 * stays at the long-standing 32 until someone re-runs it properly.
 *
 * How it went wrong, because the trap is easy to repeat: the override was
 * applied with `make ARK_G431_CAN EXTRA_CFLAGS=-DZC_SEARCH_BLANK_64THS=N`
 * and the board was then programmed with `hwci flash`, which calls
 * build_firmware() -> plain `make <target>`. That recompiles WITHOUT the
 * override (verified: the .bin md5 reverts), so all three "different"
 * builds were the same default binary and the differences between runs
 * were run-to-run variance. Flash a swept build with
 *   hwci flash --bin obj/AM32_ARK_G431_CAN_<ver>.bin
 * which skips the rebuild, and confirm the value actually took before
 * trusting any comparison.
 *
 * Still valid from that session, measured on the default build: 13 cold
 * starts at 10/12/15/20% all acquired in 10-30 ms, and a 25% cold start
 * stalls (rotor reaches ~370 rpm, loses sync, 29-37 A while barely
 * turning). That stall is torque-vs-inertia at the open-loop handoff, not
 * crossing detection - the lever is startup_power / the startup duty
 * ceiling, and no blank value was ever shown to change it.
 */
#	ifndef ZC_SEARCH_BLANK_64THS
#		define ZC_SEARCH_BLANK_64THS 32
#	endif
/* USART2 TX on PB3 @ 115200 — matches bootloader USE_DEBUG_UART (AM32-bootloader#60). */
#	define USE_DEBUG_UART
#	define USE_SERIAL_TELEMETRY
#	define VOLTAGE_ADC_PIN LL_GPIO_PIN_11
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_14
#	define CURRENT_ADC_PIN LL_GPIO_PIN_3
#	define CURRENT_ADC_PORT GPIOC
#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_9
#	define VOLTAGE_ADC_PORT GPIOB
#	define USE_CURRENT_SENSE
#	define MILLIVOLT_PER_AMP 10
/* No CURRENT_OFFSET: idle sense is ~0 V (uses global default 0). */
#	define TARGET_VOLTAGE_DIVIDER 310
/* Regime ceilings: they only ever lower the stored max_ramp (EEPROM layout
 * 4 runs it exactly, with no pack-voltage scaling). Was 1/1 (SLO-style)
 * before the F051 ramp/governor work was ported to this target. */
#	define RAMP_SPEED_LOW_RPM 3
#	define RAMP_SPEED_HIGH_RPM 8
/* Unconfigured-eeprom (and DroneCAN erase) max_ramp default; matches the
	 * factory JSON. 5 = 0.5 %/ms, full scale in 200 ms - what larger 12S ESCs
	 * ship (APD/Hargrave default 50 % per 100 ms) rather than the 4IN1's
	 * 1.0 %/ms. Layout 4 runs it in every regime including startup, so
	 * spool-up slews at this rate too; that is the part to watch on the bench. */
#	define TARGET_DEFAULT_MAX_RAMP 5
/* Protection envelope a DroneCAN "restore defaults" must land on. Same
	 * values as factory/ARK_G431_CAN_eeprom_defaults.json, enforced by
	 * scripts/check-erase-defaults.py: an erase has to leave the ESC with the
	 * protection it shipped with, not the AM32 configurator's disabled pair.
	 * 90 C foldback onset over a 15 C band, so full derate lands at 105 C,
	 * the STM32G491xxI6 junction limit (6-suffix parts are rated to 105 C).
	 * 100 = 200 A. */
#	define TARGET_DEFAULT_TEMPERATURE_LIMIT 90
#	define TARGET_DEFAULT_CURRENT_LIMIT 100
#	define TARGET_DEFAULT_TEMP_DERATE_BAND 15
#	define TARGET_DEFAULT_INPUT_TYPE 0
/* Closed-loop earlier at low RPM (same bench rationale as ARK_4IN1_F051). */
#	ifndef POLLING_MODE_THRESHOLD
#		define POLLING_MODE_THRESHOLD 5000
#	endif
// #define NO_POLLING_START
#	define USE_RGB_LED
#	define RED_PORT GPIOC
#	define RED_PIN LL_GPIO_PIN_6
#	define GREEN_PORT GPIOC
#	define GREEN_PIN LL_GPIO_PIN_7
#	define BLUE_PORT GPIOC
#	define BLUE_PIN LL_GPIO_PIN_8

#	define CAN_TERM_PIN GPIO_PORT_PIN(2, 12) // PC12
#	define CAN_TERM_POLARITY 1		  // active high

#	define EEPROM_START_ADD (uint32_t)0x0801F800

#	define CAN_TX_PIN LL_GPIO_PIN_9
#	define CAN_TX_PORT GPIOB
#	define CAN_RX_PIN LL_GPIO_PIN_11
#	define CAN_RX_PORT GPIOA

/*
	 * DRV8350H (hardware interface):
	 *   ENABLE  = PC9  (DRV_ENABLE) — high = awake, low = sleep (~µA on VM).
	 *             Gated by gate_driver.c: asleep when disarmed / armed-idle,
	 *             awake for beeps, drive, and brake. Wake: PWM inactive →
	 *             ENABLE high → ~3 ms settle (charge pump) → then PWM.
	 *   nFAULT  = PA12 (FAULT_N) — open-drain, external 20k to 3.3V;
	 *             asserts on VDS OCP (resistor-set on VDS pin), UVLO, OTW,
	 *             OTSD, GDF (single wire OR — no SPI status). Firmware
	 *             reports warnings without interrupting drive (faults.c).
	 *             A BEMF failure during nFAULT inhibits further starts
	 *             until sustained zero throttle; pin release cannot restart.
	 * Mode / IDRIVE / VDS thresholds are hardwired on the board; firmware
	 * only enables the driver and reacts to FAULT_N.
	 */
#	define USE_DRV_ENABLE
#	define DRV_ENABLE_PORT GPIOC
#	define DRV_ENABLE_PIN LL_GPIO_PIN_9
#	define USE_DRV_NFAULT
#	define NFAULT_PORT GPIOA
#	define NFAULT_PIN LL_GPIO_PIN_12

#	define COM_TIMER TIM7
#	define COM_TIMER_IRQ TIM7_IRQn

#	define USE_HSE
#	undef HSE_VALUE
#	define HSE_VALUE 8000000
#	define USE_HSE_BYPASS 0
#endif

#ifdef ARK_4IN1_F051
#	define FILE_NAME "ARK_4IN1_F051"
#	define FIRMWARE_NAME "ARK 4IN1"
#	define DEAD_TIME 25
#	define HARDWARE_GROUP_F0_B
#	define MILLIVOLT_PER_AMP 10
#	define CURRENT_OFFSET 25 // millivolts
#	define TARGET_VOLTAGE_DIVIDER 210
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_6
#	define VOLTAGE_ADC_PIN LL_GPIO_PIN_6
#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_3
#	define CURRENT_ADC_PIN LL_GPIO_PIN_3
#	define USE_SERIAL_TELEMETRY
/* DRV8328 nSLEEP (PA15): high = awake. Sleep when idle via gate_driver.c.
	 * nFAULT (PB5): every assert Hi-Z's the FETs (no OTW-only / no VDS
	 * auto-retry). Firmware cuts PWM and latches until zero throttle;
	 * nSLEEP-low sleep is the fault reset. */
#	define USE_DRV8328_NSLEEP
#	define NSLEEP_PORT GPIOA
#	define NSLEEP_PIN LL_GPIO_PIN_15
#	define USE_DRV8328_NFAULT
#	define NFAULT_PORT GPIOB
#	define NFAULT_PIN LL_GPIO_PIN_5
#	define TARGET_MIN_BEMF_COUNTS 3
/* Unconfigured-eeprom max_ramp default (settings.c version-upgrade path).
	 * Production ships 1%%/ms via factory/ARK_4IN1_F051_eeprom_defaults.json
	 * (full-flash image). Until the exact-ramp change the factory 2%%/ms was
	 * truncated by voltage compensation to 1 count/tick on every pack above
	 * 14.8 V, so 1%%/ms is the rate 4S-6S vehicles actually flew and were
	 * validated on. The generic 160 (16%/ms) is a racing-quad value; heavy
	 * props desync on it (bench 2026-07-23 bracket on 900KV+10x5x3: snap
	 * 20->55%% breaks lock at max_ramp 5/10/20/40, clean at 1). An
	 * unconfigured page (layout < 3, settings.c) gets this; 10 matches the
	 * factory image. */
#	define TARGET_DEFAULT_MAX_RAMP 10
/*
	 * Ramp-regime ceilings stay the generic AM32 6/16 (startup 2). eeprom
	 * max_ramp can only lower them, so the factory 1%%/ms image
	 * flattens every regime to 1 - the production 5-10"+ vehicle preset.
	 * Raising the slider toward 16%%/ms restores the graded 2/6/16
	 * schedule so a high-kV 5-7" can match AM32 punch on this firmware.
	 * Do not raise it on large props: the 900KV+10" snap 20->55%% bench
	 * still desyncs at 4%%/ms. Heavy-prop vs sport is that config, not a
	 * second binary (see ARK_4IN1_RAMP_F051 note below).
	 */
/* Closed-loop when commutation_interval < this (0.5 us ticks). Default
	 * F051 fallback is 2000; noprop ~1k RPM has CI~2700 so the ESC stayed
	 * open-loop (rough low-speed sound). Bench sweep on 900KV noprop:
	 * T=2000 OL@5%; T=3200 CL@5%; T=5000 also CL@~4% with no demag/jitter
	 * regression. Stay-in-CL needs average_interval <= T+500 (~CI). */
#	ifndef POLLING_MODE_THRESHOLD
#		define POLLING_MODE_THRESHOLD 5000
#	endif
#endif

/*
 * MR-ESC-ARK32 (NXP MCXA133 mobile-robotics reference ESC).
 *
 * Board target for the NXP MR-ESC-ARK32 reference design. The MCU HAL and
 * the MCXA133 pin/comparator/ADC map are reused unchanged from upstream
 * AM32 (HARDWARE_GROUP_NXP_MCXA133 below); only the board-electrical scale
 * factors and feature flags live here. This block mirrors upstream AM32's
 * FRDM_A133 target, which is the same silicon.
 *
 * The FILE_NAME ends in _A133 so get_targets (make/tools.mk) discovers it
 * and builds it with a133makefile.mk - no Makefile edit is required.
 *
 * VERIFY-ON-HARDWARE: the three analog scale factors below
 * (TARGET_VOLTAGE_DIVIDER, MILLIVOLT_PER_AMP, CURRENT_OFFSET) are copied
 * from FRDM_A133 and are only correct if the MR-ESC-ARK32 shield uses the
 * same divider ratio and current-sense gain. Confirm against the
 * MR-ESC-ARK32 schematic (voltage divider ratio, shunt value + amp gain,
 * amp offset) before trusting telemetry/OV-OC behaviour. DEAD_TIME must
 * match the gate driver on the board; FRDM_A133 uses 70 (dead-time in
 * ns-equivalent ticks at the MCXA133 FlexPWM clock).
 */
#ifdef MR_ESC_ARK32_A133
#	define FILE_NAME "MR_ESC_ARK32_A133"
#	define FIRMWARE_NAME "MR-ESC-ARK32"
#	define NEED_INPUT_READY
#	define DEAD_TIME 70
#	define HARDWARE_GROUP_NXP_MCXA133
#	define TARGET_VOLTAGE_DIVIDER 100 // 10k / 100k, result in centivolts (VERIFY)
#	define CURRENT_OFFSET 0	   // millivolts (VERIFY)
#	define MILLIVOLT_PER_AMP 20	   // shunt + amp gain (VERIFY)
#	define USE_SERIAL_TELEMETRY
#	define USE_LED_STRIP
#	define NUM_LEDS 1   // APA102 RGB LED count
#	define BRIGHTNESS 3 // 0..31
#	define RESET 0	     // unused, required for a clean build
#	define TARGET_MIN_BEMF_COUNTS 3
#endif

/*
 * ARK_4IN1_RAMP_F051 ("ARK 4IN1 SLO") removed: its entire delta was a
 * compile-frozen 0.5%/ms ramp (RAMP_SPEED_LOW/HIGH_RPM 1 at a 10 kHz
 * loop). The regular firmware reaches the identical rate as an EEPROM
 * setting - max_ramp = 5 (0.5%/ms, all regimes, exact on every pack) - and
 * additionally bounds slip current with the
 * BEMF-headroom governor, and latches misconfiguration via the desync
 * rails. Heavy-prop builds are a config preset, not a second firmware.
 */

#ifndef FIRMWARE_NAME
/* if you get this then you have forgotten to add the section for your target above */
#	error "Missing defines for target"
#endif

/********************************** defaults if not set
 * ***************************/

#ifndef TARGET_VOLTAGE_DIVIDER
#	define TARGET_VOLTAGE_DIVIDER 110
#endif

#ifndef SINE_DIVIDER
#	define SINE_DIVIDER 2
#endif

#ifndef MILLIVOLT_PER_AMP
#	define MILLIVOLT_PER_AMP 20
#endif

#ifndef CURRENT_OFFSET
#	define CURRENT_OFFSET 0
#endif

#ifndef TARGET_STALL_PROTECTION_INTERVAL
#	define TARGET_STALL_PROTECTION_INTERVAL 6500
#endif

/* Blank-eeprom max_ramp fallback (settings.c default-restore). Targets may
 * override; upstream-equivalent 160 (16%/ms) otherwise. */
#ifndef TARGET_DEFAULT_MAX_RAMP
#	define TARGET_DEFAULT_MAX_RAMP 160
#endif

/*
 * Protection defaults restored by a DroneCAN param ERASE, and the single
 * source of truth for default_settings[] bytes 43/44 plus the
 * post-skeleton band byte (184). These must equal what the product's
 * factory eeprom defaults JSON ships, or "restore defaults" in the field
 * silently changes a shipped ESC's protection envelope - the one config
 * change nobody re-checks afterwards. check-factory-image-ark.sh gates the
 * JSON against the built image; scripts/check-erase-defaults.py gates
 * these macros against the JSON.
 *
 * Values are the eeprom storage encoding: temperature in C, current in
 * 2 A counts (so 100 = 200 A, the largest settings.c will arm), band in C.
 * 255 in the temperature slot means "no thermal derate".
 */
#ifndef TARGET_DEFAULT_TEMPERATURE_LIMIT
#	define TARGET_DEFAULT_TEMPERATURE_LIMIT 255
#endif
#ifndef TARGET_DEFAULT_CURRENT_LIMIT
#	define TARGET_DEFAULT_CURRENT_LIMIT 0
#endif
#ifndef TARGET_DEFAULT_TEMP_DERATE_BAND
#	define TARGET_DEFAULT_TEMP_DERATE_BAND THERMAL_DERATE_BAND_DEFAULT
#endif
/* Byte 46. The configurator skeleton carries upstream's DShot (1), which on a
 * CAN-only board would take the ESC off the bus after a param erase. */
#ifndef TARGET_DEFAULT_INPUT_TYPE
#	define TARGET_DEFAULT_INPUT_TYPE 0 /* AUTO_IN */
#endif

/*
 * Lowest thermal ceiling the firmware will arm. TWO independent places
 * enforce this and they must agree, or the one you did not change silently
 * wins: settings.c coerces an out-of-range limits.temperature to 255
 * (disabled), and the DroneCAN parameter table re-validates the same byte
 * at boot and substitutes TEMPERATURE_LIMIT's default
 * (TARGET_DEFAULT_TEMPERATURE_LIMIT) instead. A bench that lowered only
 * settings.c saw its 30 C write come back as the default.
 *
 * Build-time override for bench verification ONLY - the derate runs from
 * limits.temperature upward to +temp_derate_band_c, so exercising it at
 * the shipped 70 C floor needs the die driven past 70, which a propped ESC
 * in its own slipstream may never reach:
 *   make ARK_G431_CAN HWCI_PERF=1 EXTRA_CFLAGS=-DTHERMAL_LIMIT_MIN_C=30
 * Never lower it in a shipping build.
 */
#ifndef THERMAL_LIMIT_MIN_C
#	define THERMAL_LIMIT_MIN_C 70
#endif
/* Upper end of the same window. 255 is NOT part of it - that is the
 * explicit "no thermal derate" sentinel and is preserved on purpose. */
#ifndef THERMAL_LIMIT_MAX_C
#	define THERMAL_LIMIT_MAX_C 140
#endif
/* Value the temperature slot is disabled with. */
#define THERMAL_LIMIT_DISABLED 255

#ifndef RAMP_SPEED_STARTUP
#	define RAMP_SPEED_STARTUP 2 // adjusted 2.14 to match duty cycle change between mcu targets.
#endif

#ifndef RAMP_SPEED_LOW_RPM // below commutation interval of 250us
#	define RAMP_SPEED_LOW_RPM 6
#endif

#ifndef RAMP_SPEED_HIGH_RPM
#	define RAMP_SPEED_HIGH_RPM 16
#endif

/************************************ F051 Hardware Groups
 * ****************************/

#ifdef HARDWARE_GROUP_F0_A

#	define MCU_F051
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM15
#	define IC_TIMER_POINTER htim15
#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_5
#	define DMA_HANDLE_TYPE_DEF hdma_tim15_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel4_5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP COMP_PA5
#	define PHASE_B_COMP COMP_PA4
#	define PHASE_C_COMP COMP_PA0

#endif

#ifdef HARDWARE_GROUP_F0_B

#	define MCU_F051
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3
#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_4
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel4_5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP COMP_PA0
#	define PHASE_B_COMP COMP_PA4
#	define PHASE_C_COMP COMP_PA5

#endif

#ifdef HARDWARE_GROUP_F0_C

#	define MCU_F051
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM15
#	define IC_TIMER_POINTER htim15
#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_5
#	define DMA_HANDLE_TYPE_DEF hdma_tim15_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel4_5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_B_GPIO_PORT_LOW GPIOA
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_C_GPIO_PORT_LOW GPIOB
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP COMP_PA4
#	define PHASE_B_COMP COMP_PA5
#	define PHASE_C_COMP COMP_PA0

#endif

#ifdef HARDWARE_GROUP_F0_E

#	define MCU_F051
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM15
#	define IC_TIMER_POINTER htim15
#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_5
#	define DMA_HANDLE_TYPE_DEF hdma_tim15_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel4_5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_A_GPIO_PORT_LOW GPIOA
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_C_GPIO_PORT_LOW GPIOB
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP COMP_PA0
#	define PHASE_B_COMP COMP_PA4
#	define PHASE_C_COMP COMP_PA5

#endif

#ifdef HARDWARE_GROUP_F0_F

#	define MCU_F051
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3
#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_4
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel4_5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP COMP_PA5
#	define PHASE_B_COMP COMP_PA0
#	define PHASE_C_COMP COMP_PA4

#endif

#ifdef HARDWARE_GROUP_F0_G

#	define MCU_F051
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3
#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_4
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel4_5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP COMP_PA4
#	define PHASE_B_COMP COMP_PA0
#	define PHASE_C_COMP COMP_PA5

#	define USE_INVERTED_LOW
// #define USE_INVERTED_HIGH
#	define USE_OPEN_DRAIN_LOW
#	define USE_OPEN_DRAIN_HIGH

#endif

#ifdef HARDWARE_GROUP_F0_H

#	define MCU_F051
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3
#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_4
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel4_5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define HARDWARE_GROUP_F0_540

#endif

#ifdef HARDWARE_GROUP_F0_U

#	define MCU_F051
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3
#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_4
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel4_5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#endif

#ifdef HARDWARE_GROUP_F0_045
#	define PHASE_A_COMP COMP_PA0 // pa0
#	define PHASE_B_COMP COMP_PA4 // pa4
#	define PHASE_C_COMP COMP_PA5 // pa5
#endif
#ifdef HARDWARE_GROUP_F0_504
#	define PHASE_A_COMP COMP_PA5 // pa5
#	define PHASE_B_COMP COMP_PA0 // pa0
#	define PHASE_C_COMP COMP_PA4 // pa4
#endif
#ifdef HARDWARE_GROUP_F0_450
#	define PHASE_A_COMP COMP_PA4 // pa4
#	define PHASE_B_COMP COMP_PA5 // pa5
#	define PHASE_C_COMP COMP_PA0 // pa0
#endif
#ifdef HARDWARE_GROUP_F0_054
#	define PHASE_A_COMP COMP_PA0 // pa0
#	define PHASE_B_COMP COMP_PA5 // pa5
#	define PHASE_C_COMP COMP_PA4 // pa4
#endif
#ifdef HARDWARE_GROUP_F0_405
#	define PHASE_A_COMP COMP_PA4 // pa4
#	define PHASE_B_COMP COMP_PA0 // pa0
#	define PHASE_C_COMP COMP_PA5 // pa5
#endif
#ifdef HARDWARE_GROUP_F0_540
#	define PHASE_A_COMP COMP_PA5 // pa5
#	define PHASE_B_COMP COMP_PA4 // pa4
#	define PHASE_C_COMP COMP_PA0 // pa0
#endif

/************************************* G071 Hardware Groups
 * **********************************/

#ifdef HARDWARE_GROUP_G0_A

#	define MCU_G071
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 // pb3
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO3 // pa2

#endif

#ifdef HARDWARE_GROUP_G0_B

#	define MCU_G071
#	define PWM_ENABLE_BRIDGE
#	define USE_TIMER_3_CHANNEL_1

#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_PWM LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_PWM GPIOA
#	define PHASE_A_GPIO_ENABLE LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_ENABLE GPIOB

#	define PHASE_B_GPIO_PWM LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_PWM GPIOA
#	define PHASE_B_GPIO_ENABLE LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_ENABLE GPIOB

#	define PHASE_C_GPIO_PWM LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_PWM GPIOA
#	define PHASE_C_GPIO_ENABLE LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_ENABLE GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 // pb3
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO3 // pa2

#endif

#ifdef HARDWARE_GROUP_G0_C

#	define MCU_G071
#	define OPEN_DRAIN_PWM
#	define PWM_ENABLE_BRIDGE
#	define USE_TIMER_3_CHANNEL_1

#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_PWM LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_PWM GPIOA
#	define PHASE_A_GPIO_ENABLE LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_ENABLE GPIOB

#	define PHASE_B_GPIO_PWM LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_PWM GPIOA
#	define PHASE_B_GPIO_ENABLE LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_ENABLE GPIOB

#	define PHASE_C_GPIO_PWM LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_PWM GPIOA
#	define PHASE_C_GPIO_ENABLE LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_ENABLE GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 // pb3
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO3 // pa2

#endif

#ifdef HARDWARE_GROUP_G0_D

#	define MCU_G071
#	define OPEN_DRAIN_PWM
#	define PWM_ENABLE_BRIDGE
#	define USE_TIMER_3_CHANNEL_1

#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_PWM LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_PWM GPIOA
#	define PHASE_A_GPIO_ENABLE LL_GPIO_PIN_15
#	define PHASE_A_GPIO_PORT_ENABLE GPIOA

#	define PHASE_B_GPIO_PWM LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_PWM GPIOA
#	define PHASE_B_GPIO_ENABLE LL_GPIO_PIN_6
#	define PHASE_B_GPIO_PORT_ENABLE GPIOC

#	define PHASE_C_GPIO_PWM LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_PWM GPIOA
#	define PHASE_C_GPIO_ENABLE LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_ENABLE GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 // pb3
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO3 // pa2
#endif

#ifdef HARDWARE_GROUP_G0_F

#	define MCU_G071
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO1 // pb3
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO3 // pa2

#endif

#ifdef HARDWARE_GROUP_G0_G

#	define MCU_G071
#	define N_VARIANT
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_6
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_15
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO3 // pa2
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO3 // pa0

#	define PHASE_A_EXTI_LINE LL_EXTI_LINE_18
#	define PHASE_A_COMP_NUMBER COMP2

#	define PHASE_B_EXTI_LINE LL_EXTI_LINE_18
#	define PHASE_B_COMP_NUMBER COMP2

#	define PHASE_C_EXTI_LINE LL_EXTI_LINE_17
#	define PHASE_C_COMP_NUMBER COMP1

#	define VOLTAGE_ADC_PIN LL_GPIO_PIN_5
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_5

#	define CURRENT_ADC_PIN LL_GPIO_PIN_4
#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_4

#endif

#ifdef HARDWARE_GROUP_G0_H

#	define MCU_G071
#	define N_VARIANT
#	define USE_TIMER_16_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_6
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM16
#	define IC_TIMER_POINTER htim16

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim16_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_15
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO3 // pa2
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO3 // pa0

#	define PHASE_A_EXTI_LINE LL_EXTI_LINE_18
#	define PHASE_A_COMP_NUMBER COMP2

#	define PHASE_B_EXTI_LINE LL_EXTI_LINE_18
#	define PHASE_B_COMP_NUMBER COMP2

#	define PHASE_C_EXTI_LINE LL_EXTI_LINE_17
#	define PHASE_C_COMP_NUMBER COMP1

#	define VOLTAGE_ADC_PIN LL_GPIO_PIN_5
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_5

#	define CURRENT_ADC_PIN LL_GPIO_PIN_4
#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_4

#endif
#ifdef HARDWARE_GROUP_G0_N

#	define USE_LED_STRIP
#	define MCU_G071
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 // pb3
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO3 // pa2

#	define VOLTAGE_ADC_PIN LL_GPIO_PIN_6
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_6

#	define CURRENT_ADC_PIN LL_GPIO_PIN_4
#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_4

#endif

#ifdef HARDWARE_GROUP_G0_I

#	define MCU_G071
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	ifndef PHASE_A_COMP
#		define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO1 // pb3
#	endif
#	ifndef PHASE_B_COMP
#		define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	endif
#	ifndef PHASE_C_COMP
#		define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO3 // pa2
#	endif

#	define VOLTAGE_ADC_PIN LL_GPIO_PIN_1
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_1

#	define CURRENT_ADC_PIN LL_GPIO_PIN_5
#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_5

#endif

#ifdef HARDWARE_GROUP_G0_J

#	define MCU_G071
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_12
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_11
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO1 // pb3
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO3 // pa2

#endif

#ifdef HARDWARE_GROUP_G0_K

#	define MCU_G071
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO3 // pa2
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 // pb3
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO2 // pb7

#endif

#ifdef HARDWARE_GROUP_G0_L

#	define MCU_G071
#	define N_VARIANT
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_6
#	define INPUT_PIN_PORT GPIOC
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_15
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO3 // pa0
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO3 // pa2
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO2 // pb7

#	define PHASE_A_EXTI_LINE LL_EXTI_LINE_17
#	define PHASE_A_COMP_NUMBER COMP1

#	define PHASE_B_EXTI_LINE LL_EXTI_LINE_18
#	define PHASE_B_COMP_NUMBER COMP2

#	define PHASE_C_EXTI_LINE LL_EXTI_LINE_18
#	define PHASE_C_COMP_NUMBER COMP2

#endif

#ifdef HARDWARE_GROUP_SITL_A

#	define MCU_SITL

#endif

#ifdef HARDWARE_GROUP_G4_A

#	define MCU_G431
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM15
#	define IC_TIMER_POINTER htim15

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim15_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_A_GPIO_PORT_LOW GPIOF
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	ifdef COMP_OVERRIDE

#		define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 //
#		define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO1 //
#		define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO2 //

#		define PHASE_B_INPUT_PLUS LL_COMP_INPUT_PLUS_IO2 //pa3
#		define PHASE_A_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1
#		define PHASE_C_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1

#		define PHASE_B_EXTI_LINE LL_EXTI_LINE_22
#		define PHASE_B_COMP_NUMBER COMP2

#		define PHASE_A_EXTI_LINE LL_EXTI_LINE_21
#		define PHASE_A_COMP_NUMBER COMP1

#		define PHASE_C_EXTI_LINE LL_EXTI_LINE_21
#		define PHASE_C_COMP_NUMBER COMP1

#	else

#		define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO1 //
#		define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 //
#		define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO2 //

#		define PHASE_A_INPUT_PLUS LL_COMP_INPUT_PLUS_IO2 //pa3
#		define PHASE_B_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1
#		define PHASE_C_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1

#		define PHASE_A_EXTI_LINE LL_EXTI_LINE_22
#		define PHASE_A_COMP_NUMBER COMP2

#		define PHASE_B_EXTI_LINE LL_EXTI_LINE_21
#		define PHASE_B_COMP_NUMBER COMP1

#		define PHASE_C_EXTI_LINE LL_EXTI_LINE_21
#		define PHASE_C_COMP_NUMBER COMP1

#	endif

//#define VOLTAGE_ADC_PIN LL_GPIO_PIN_5
//#define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_5

//#define CURRENT_ADC_PIN LL_GPIO_PIN_4
//#define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_4

#endif

#ifdef HARDWARE_GROUP_G4_B

#	define MCU_G431
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM15
#	define IC_TIMER_POINTER htim15

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim15_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO1 // pa4
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 // pa5
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO2 // pa0

#	define PHASE_A_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1
#	define PHASE_B_INPUT_PLUS LL_COMP_INPUT_PLUS_IO2 //pa3
#	define PHASE_C_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1

#	define PHASE_A_EXTI_LINE LL_EXTI_LINE_21
#	define PHASE_A_COMP_NUMBER COMP1

#	define PHASE_B_EXTI_LINE LL_EXTI_LINE_22
#	define PHASE_B_COMP_NUMBER COMP2

#	define PHASE_C_EXTI_LINE LL_EXTI_LINE_21
#	define PHASE_C_COMP_NUMBER COMP1

#	define VOLTAGE_ADC_PIN LL_GPIO_PIN_5
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_5

#	define CURRENT_ADC_PIN LL_GPIO_PIN_4
#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_4

#endif

#ifdef HARDWARE_GROUP_G4_C

#	define MCU_G431
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM15
#	define IC_TIMER_POINTER htim15

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim15_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_A_GPIO_PORT_LOW GPIOF
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO2 // pa0
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 // pa4
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO1 // pa5

#	define PHASE_A_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1
#	define PHASE_B_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1
#	define PHASE_C_INPUT_PLUS LL_COMP_INPUT_PLUS_IO2 //pa3

#	define PHASE_A_EXTI_LINE LL_EXTI_LINE_21
#	define PHASE_A_COMP_NUMBER COMP1

#	define PHASE_B_EXTI_LINE LL_EXTI_LINE_21
#	define PHASE_B_COMP_NUMBER COMP1

#	define PHASE_C_EXTI_LINE LL_EXTI_LINE_22
#	define PHASE_C_COMP_NUMBER COMP2

#endif

#ifdef HARDWARE_GROUP_G4_D

#	define MCU_G431
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM15
#	define IC_TIMER_POINTER htim15

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim15_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_15
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define AF_A_LOW LL_GPIO_AF_4
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_14
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_13
#	define PHASE_C_GPIO_PORT_LOW GPIOB
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO2 // pa0
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 // pa4
#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO1 // pa5

#	define PHASE_C_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1
#	define PHASE_B_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1
#	define PHASE_A_INPUT_PLUS LL_COMP_INPUT_PLUS_IO2 //pa3

#	define PHASE_C_EXTI_LINE LL_EXTI_LINE_21
#	define PHASE_C_COMP_NUMBER COMP1

#	define PHASE_B_EXTI_LINE LL_EXTI_LINE_21
#	define PHASE_B_COMP_NUMBER COMP1

#	define PHASE_A_EXTI_LINE LL_EXTI_LINE_22
#	define PHASE_A_COMP_NUMBER COMP2

#endif

#ifdef HARDWARE_GROUP_G4_E

#	define MCU_G431
#	define USE_TIMER_16_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM16
#	define IC_TIMER_POINTER htim16

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim16_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_15
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define AF_A_LOW LL_GPIO_AF_4
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_14
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_13
#	define PHASE_C_GPIO_PORT_LOW GPIOB
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO2 // pa0
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO1 // pa4
#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO1 // pa5

/* Virtual neutral. B and C are on COMP1 and take it from PA1; A is on COMP2,
 * whose IO1 is not PA1, so it takes it from PA3. PA1 and PA3 are the same
 * SENS_COMMON net on the board, so all three phases share one reference -
 * the differing IO index is a pin-mux artifact, not a second divider. */
#	define PHASE_C_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1
#	define PHASE_B_INPUT_PLUS LL_COMP_INPUT_PLUS_IO1 //pa1
#	define PHASE_A_INPUT_PLUS LL_COMP_INPUT_PLUS_IO2 //pa3

#	define PHASE_C_EXTI_LINE LL_EXTI_LINE_21
#	define PHASE_C_COMP_NUMBER COMP1

#	define PHASE_B_EXTI_LINE LL_EXTI_LINE_21
#	define PHASE_B_COMP_NUMBER COMP1

#	define PHASE_A_EXTI_LINE LL_EXTI_LINE_22
#	define PHASE_A_COMP_NUMBER COMP2

#endif

/************************************ G031 Hardware Groups
 * ************************************************/

#ifdef HARDWARE_GROUP_F031_A

#	define EXTI_TYPE_BAC
#	define USE_TIMER_2_CHANNEL_3
#	define MCU_F031

#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH3
#	define IC_TIMER_REGISTER TIM2
#	define IC_TIMER_POINTER htim2

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim2_ch3
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_EXTI_PORT GPIOF
#	define PHASE_B_EXTI_PORT GPIOF
#	define PHASE_C_EXTI_PORT GPIOA

#	define PHASE_A_EXTI_PIN LL_GPIO_PIN_0
#	define PHASE_B_EXTI_PIN LL_GPIO_PIN_1
#	define PHASE_C_EXTI_PIN LL_GPIO_PIN_6

#	define PHASE_A_EXTI_LINE 0
#	define PHASE_B_EXTI_LINE 1
#	define PHASE_C_EXTI_LINE 6

#	define SYSCFG_EXTI_PORTA LL_SYSCFG_EXTI_PORTF
#	define SYSCFG_EXTI_PORTB LL_SYSCFG_EXTI_PORTF
#	define SYSCFG_EXTI_PORTC LL_SYSCFG_EXTI_PORTA

#	define SYSCFG_EXTI_LINEA LL_SYSCFG_EXTI_LINE0
#	define SYSCFG_EXTI_LINEB LL_SYSCFG_EXTI_LINE1
#	define SYSCFG_EXTI_LINEC LL_SYSCFG_EXTI_LINE6

#	define PHASE_A_LL_EXTI_LINE LL_EXTI_LINE_0
#	define PHASE_B_LL_EXTI_LINE LL_EXTI_LINE_1
#	define PHASE_C_LL_EXTI_LINE LL_EXTI_LINE_6

#	define EXTI_IRQ1_NAME EXTI0_1_IRQn
#	define EXTI_IRQ2_NAME EXTI4_15_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_14
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_13
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_15
#	define PHASE_C_GPIO_PORT_LOW GPIOB
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define CURRENT_SENSE_ADC_PIN LL_GPIO_PIN_5
#	define VOLTAGE_SENSE_ADC_PIN LL_GPIO_PIN_7

#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_5
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_7

#endif

#ifdef HARDWARE_GROUP_F031_B

#	define MCU_F031
#	define USE_TIMER_2_CHANNEL_3
#	define INPUT_PIN LL_GPIO_PIN_2
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH3
#	define IC_TIMER_REGISTER TIM2
#	define IC_TIMER_POINTER htim2

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim2_ch3
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_EXTI_PORT GPIOF
#	define PHASE_B_EXTI_PORT GPIOF
#	define PHASE_C_EXTI_PORT GPIOA

#	define PHASE_A_EXTI_PIN LL_GPIO_PIN_0
#	define PHASE_B_EXTI_PIN LL_GPIO_PIN_1
#	define PHASE_C_EXTI_PIN LL_GPIO_PIN_5

#	define PHASE_A_EXTI_LINE 0
#	define PHASE_B_EXTI_LINE 1
#	define PHASE_C_EXTI_LINE 5

#	define SYSCFG_EXTI_PORTA LL_SYSCFG_EXTI_PORTF
#	define SYSCFG_EXTI_PORTB LL_SYSCFG_EXTI_PORTF
#	define SYSCFG_EXTI_PORTC LL_SYSCFG_EXTI_PORTA

#	define SYSCFG_EXTI_LINEA LL_SYSCFG_EXTI_LINE0
#	define SYSCFG_EXTI_LINEB LL_SYSCFG_EXTI_LINE1
#	define SYSCFG_EXTI_LINEC LL_SYSCFG_EXTI_LINE5

#	define PHASE_A_LL_EXTI_LINE LL_EXTI_LINE_0
#	define PHASE_B_LL_EXTI_LINE LL_EXTI_LINE_1
#	define PHASE_C_LL_EXTI_LINE LL_EXTI_LINE_5

#	define EXTI_IRQ1_NAME EXTI0_1_IRQn
#	define EXTI_IRQ2_NAME EXTI4_15_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_14
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_13
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_15
#	define PHASE_C_GPIO_PORT_LOW GPIOB
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define CURRENT_SENSE_ADC_PIN LL_GPIO_PIN_3
#	define VOLTAGE_SENSE_ADC_PIN LL_GPIO_PIN_4

#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_3
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_4

#endif

#ifdef HARDWARE_GROUP_F031_C

#	define MCU_F031
#	define USE_TIMER_16
#	define INPUT_PIN LL_GPIO_PIN_6
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM16
#	define IC_TIMER_POINTER htim16

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_3
#	define DMA_HANDLE_TYPE_DEF hdma_tim16_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel2_3_IRQn

#	define PHASE_A_EXTI_PORT GPIOF
#	define PHASE_B_EXTI_PORT GPIOB
#	define PHASE_C_EXTI_PORT GPIOB

#	define PHASE_A_EXTI_PIN LL_GPIO_PIN_0
#	define PHASE_B_EXTI_PIN LL_GPIO_PIN_1
#	define PHASE_C_EXTI_PIN LL_GPIO_PIN_7

#	define PHASE_A_EXTI_LINE 0
#	define PHASE_B_EXTI_LINE 1
#	define PHASE_C_EXTI_LINE 7

#	define SYSCFG_EXTI_PORTA LL_SYSCFG_EXTI_PORTF
#	define SYSCFG_EXTI_PORTB LL_SYSCFG_EXTI_PORTB
#	define SYSCFG_EXTI_PORTC LL_SYSCFG_EXTI_PORTB

#	define SYSCFG_EXTI_LINEA LL_SYSCFG_EXTI_LINE0
#	define SYSCFG_EXTI_LINEB LL_SYSCFG_EXTI_LINE1
#	define SYSCFG_EXTI_LINEC LL_SYSCFG_EXTI_LINE7

#	define PHASE_A_LL_EXTI_LINE LL_EXTI_LINE_0
#	define PHASE_B_LL_EXTI_LINE LL_EXTI_LINE_1
#	define PHASE_C_LL_EXTI_LINE LL_EXTI_LINE_7

#	define EXTI_IRQ1_NAME EXTI0_1_IRQn
#	define EXTI_IRQ2_NAME EXTI4_15_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_14
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_13
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_15
#	define PHASE_C_GPIO_PORT_LOW GPIOB
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#endif

/***********************************************************************************************************/

#ifdef HARDWARE_GROUP_GD_A

#	define MCU_GDE23
#	define INPUT_PIN GPIO_PIN_4
#	define INPUT_PIN_AF GPIO_AF_1
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL TIMER_CH_0
#	define USE_TIMER_2_CHANNEL_0
#	define IC_TIMER_REGISTER TIMER2
#	define INPUT_DMA_CHANNEL DMA_CH3
#	define LED_TIMER_REGISTER TIMER14
#	define LED_DMA_CHANNEL DMA_CH4
#	define LED_USES_PA2
#	define IC_DMA_IRQ_NAME DMA_Channel3_4_IRQn

#	define PHASE_A_GPIO_LOW GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP 0x61 // CMP_PA0
#	define PHASE_B_COMP 0x41 // CMP_PA4
#	define PHASE_C_COMP 0x51 // CMP_PA5

#endif

#ifdef HARDWARE_GROUP_GD_B

#	define MCU_GDE23
#	define INPUT_PIN GPIO_PIN_4
#	define INPUT_PIN_AF GPIO_AF_1
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL TIMER_CH_0
#	define USE_TIMER_2_CHANNEL_0
#	define IC_TIMER_REGISTER TIMER2
#	define INPUT_DMA_CHANNEL DMA_CH3
#	define LED_TIMER_REGISTER TIMER14
#	define LED_DMA_CHANNEL DMA_CH4
#	define LED_USES_PA2
#	define IC_DMA_IRQ_NAME DMA_Channel3_4_IRQn

#	define PHASE_A_GPIO_LOW GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP 0x61 // CMP_PA0
#	define PHASE_B_COMP 0x41 // CMP_PA4
#	define PHASE_C_COMP 0x51 // CMP_PA5

#endif

#ifdef HARDWARE_GROUP_GD_C

#	define MCU_GDE23
#	define INPUT_PIN GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define INPUT_PIN_AF GPIO_AF_0
#	define IC_TIMER_CHANNEL TIMER_CH_0
#	define USE_TIMER_14_CHANNEL_0
#	define IC_TIMER_REGISTER TIMER14
#	define INPUT_DMA_CHANNEL DMA_CH4
#	define LED_TIMER_REGISTER TIMER2
#	define LED_DMA_CHANNEL DMA_CH3
#	define LED_USES_PB4
#	define IC_DMA_IRQ_NAME DMA_Channel3_4_IRQn

#	define PHASE_A_GPIO_LOW GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_COMP 0x61 // CMP_PA0
#	define PHASE_B_COMP 0x51 // CMP_PA5
#	define PHASE_C_COMP 0x41 // CMP_PA4

#endif

#ifdef HARDWARE_GROUP_AT_B

#	define MCU_AT421
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN GPIO_PINS_4
#	define INPUT_PIN_SOURCE GPIO_PINS_SOURCE4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL TMR_SELECT_CHANNEL_1
#	define IC_TIMER_REGISTER TMR3
#	define INPUT_DMA_CHANNEL DMA1_CHANNEL4
#	define IC_DMA_IRQ_NAME DMA1_Channel5_4_IRQn

#	define PHASE_A_GPIO_LOW GPIO_PINS_1
#	define PHASE_A_PIN_SOURCE_LOW GPIO_PINS_SOURCE1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH GPIO_PINS_10
#	define PHASE_A_PIN_SOURCE_HIGH GPIO_PINS_SOURCE10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW GPIO_PINS_0
#	define PHASE_B_PIN_SOURCE_LOW GPIO_PINS_SOURCE0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH GPIO_PINS_9
#	define PHASE_B_PIN_SOURCE_HIGH GPIO_PINS_SOURCE9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW GPIO_PINS_7
#	define PHASE_C_PIN_SOURCE_LOW GPIO_PINS_SOURCE7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH GPIO_PINS_8
#	define PHASE_C_PIN_SOURCE_HIGH GPIO_PINS_SOURCE8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#endif

#ifdef HARDWARE_GROUP_AT_C

#	define MCU_AT421
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN GPIO_PINS_2
#	define INPUT_PIN_SOURCE GPIO_PINS_SOURCE2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL TMR_SELECT_CHANNEL_1
#	define IC_TIMER_REGISTER TMR15
#	define INPUT_DMA_CHANNEL DMA1_CHANNEL5
#	define IC_DMA_IRQ_NAME DMA1_Channel5_4_IRQn

#	define PHASE_A_GPIO_LOW GPIO_PINS_1
#	define PHASE_A_PIN_SOURCE_LOW GPIO_PINS_SOURCE1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH GPIO_PINS_10
#	define PHASE_A_PIN_SOURCE_HIGH GPIO_PINS_SOURCE10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW GPIO_PINS_0
#	define PHASE_B_PIN_SOURCE_LOW GPIO_PINS_SOURCE0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH GPIO_PINS_9
#	define PHASE_B_PIN_SOURCE_HIGH GPIO_PINS_SOURCE9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW GPIO_PINS_7
#	define PHASE_C_PIN_SOURCE_LOW GPIO_PINS_SOURCE7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH GPIO_PINS_8
#	define PHASE_C_PIN_SOURCE_HIGH GPIO_PINS_SOURCE8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#endif

#ifdef HARDWARE_GROUP_AT_D

#	define MCU_AT415
#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN GPIO_PINS_4
#	define INPUT_PIN_PORT GPIOB
#	define IC_TIMER_CHANNEL TMR_SELECT_CHANNEL_1
#	define IC_TIMER_REGISTER TMR3
#	define INPUT_DMA_CHANNEL DMA1_CHANNEL6
#	define IC_DMA_IRQ_NAME DMA1_Channel6_IRQn

#	define PHASE_A_GPIO_LOW GPIO_PINS_1
#	define PHASE_A_PIN_SOURCE_LOW GPIO_PIN_SOURCE1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH GPIO_PINS_10
#	define PHASE_A_PIN_SOURCE_HIGH GPIO_PIN_SOURCE10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW GPIO_PINS_0
#	define PHASE_B_PIN_SOURCE_LOW GPIO_PIN_SOURCE0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH GPIO_PINS_9
#	define PHASE_B_PIN_SOURCE_HIGH GPIO_PIN_SOURCE9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW GPIO_PINS_7
#	define PHASE_C_PIN_SOURCE_LOW GPIO_PIN_SOURCE7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH GPIO_PINS_8
#	define PHASE_C_PIN_SOURCE_HIGH GPIO_PIN_SOURCE8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#endif

#ifdef HARDWARE_GROUP_AT_H

#	define MCU_AT415
#	define USE_TIMER_2_CHANNEL_3
#	define INPUT_PIN GPIO_PINS_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL TMR_SELECT_CHANNEL_3
#	define IC_TIMER_REGISTER TMR2
#	define INPUT_DMA_CHANNEL DMA1_CHANNEL6
#	define IC_DMA_IRQ_NAME DMA1_Channel6_IRQn

#	define PHASE_A_GPIO_LOW GPIO_PINS_1
#	define PHASE_A_PIN_SOURCE_LOW GPIO_PIN_SOURCE1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH GPIO_PINS_10
#	define PHASE_A_PIN_SOURCE_HIGH GPIO_PIN_SOURCE10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW GPIO_PINS_0
#	define PHASE_B_PIN_SOURCE_LOW GPIO_PIN_SOURCE0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH GPIO_PINS_9
#	define PHASE_B_PIN_SOURCE_HIGH GPIO_PIN_SOURCE9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW GPIO_PINS_7
#	define PHASE_C_PIN_SOURCE_LOW GPIO_PIN_SOURCE7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH GPIO_PINS_8
#	define PHASE_C_PIN_SOURCE_HIGH GPIO_PIN_SOURCE8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#endif

#ifdef HARDWARE_GROUP_AT_E

#	define MCU_AT421
#	define USE_TIMER_15_CHANNEL_1
// #define USE_PA14_TELEMETRY
#	define USE_PA6_TEMP
#	define INPUT_PIN GPIO_PINS_2
#	define INPUT_PIN_SOURCE GPIO_PINS_SOURCE2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL TMR_SELECT_CHANNEL_1
#	define IC_TIMER_REGISTER TMR15
#	define INPUT_DMA_CHANNEL DMA1_CHANNEL5
#	define IC_DMA_IRQ_NAME DMA1_Channel5_4_IRQn

#	define PHASE_A_GPIO_LOW GPIO_PINS_1
#	define PHASE_A_PIN_SOURCE_LOW GPIO_PINS_SOURCE1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH GPIO_PINS_10
#	define PHASE_A_PIN_SOURCE_HIGH GPIO_PINS_SOURCE10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW GPIO_PINS_0
#	define PHASE_B_PIN_SOURCE_LOW GPIO_PINS_SOURCE0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH GPIO_PINS_9
#	define PHASE_B_PIN_SOURCE_HIGH GPIO_PINS_SOURCE9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW GPIO_PINS_7
#	define PHASE_C_PIN_SOURCE_LOW GPIO_PINS_SOURCE7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH GPIO_PINS_8
#	define PHASE_C_PIN_SOURCE_HIGH GPIO_PINS_SOURCE8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#endif

#ifdef HARDWARE_GROUP_AT_F

#	define MCU_AT421
#	define USE_TIMER_15_CHANNEL_1
// #define USE_PA14_TELEMETRY
// #define USE_PA6_TEMP
#	define INPUT_PIN GPIO_PINS_2
#	define INPUT_PIN_SOURCE GPIO_PINS_SOURCE2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL TMR_SELECT_CHANNEL_1
#	define IC_TIMER_REGISTER TMR15
#	define INPUT_DMA_CHANNEL DMA1_CHANNEL5
#	define IC_DMA_IRQ_NAME DMA1_Channel5_4_IRQn

#	define PHASE_A_GPIO_LOW GPIO_PINS_1
#	define PHASE_A_PIN_SOURCE_LOW GPIO_PINS_SOURCE1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH GPIO_PINS_10
#	define PHASE_A_PIN_SOURCE_HIGH GPIO_PINS_SOURCE10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW GPIO_PINS_7
#	define PHASE_B_PIN_SOURCE_LOW GPIO_PINS_SOURCE7
#	define PHASE_B_GPIO_PORT_LOW GPIOA
#	define PHASE_B_GPIO_HIGH GPIO_PINS_9
#	define PHASE_B_PIN_SOURCE_HIGH GPIO_PINS_SOURCE9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW GPIO_PINS_0
#	define PHASE_C_PIN_SOURCE_LOW GPIO_PINS_SOURCE0
#	define PHASE_C_GPIO_PORT_LOW GPIOB
#	define PHASE_C_GPIO_HIGH GPIO_PINS_8
#	define PHASE_C_PIN_SOURCE_HIGH GPIO_PINS_SOURCE8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#endif

#ifdef HARDWARE_GROUP_AT_045
#	define PHASE_A_COMP 0x400000E5 // pa0 Medium Comp Power
#	define PHASE_B_COMP 0x400000C5 // pa4
#	define PHASE_C_COMP 0x400000D5 // pa5
#endif
#ifdef HARDWARE_GROUP_AT_504
#	define PHASE_A_COMP 0x400000D5 // pa5
#	define PHASE_B_COMP 0x400000E5 // pa0
#	define PHASE_C_COMP 0x400000C5 // pa4
#endif
#ifdef HARDWARE_GROUP_AT_450
#	define PHASE_A_COMP 0x400000C5 // pa4
#	define PHASE_B_COMP 0x400000D5 // pa5
#	define PHASE_C_COMP 0x400000E5 // pa0
#endif
#ifdef HARDWARE_GROUP_AT_054
#	define PHASE_A_COMP 0x400000E5 // pa0
#	define PHASE_B_COMP 0x400000D5 // pa5
#	define PHASE_C_COMP 0x400000C5 // pa4
#endif
#ifdef HARDWARE_GROUP_AT_405
#	define PHASE_A_COMP 0x400000C5 // pa4
#	define PHASE_B_COMP 0x400000E5 // pa0
#	define PHASE_C_COMP 0x400000D5 // pa5
#endif
#ifdef HARDWARE_GROUP_AT_540
#	define PHASE_A_COMP 0x400000D5 // pa5
#	define PHASE_B_COMP 0x400000C5 // pa4
#	define PHASE_C_COMP 0x400000E5 // pa0
#endif

#ifdef HARDWARE_GROUP_AT_245
#	define PHASE_A_COMP 0x400000F5 // pa2     // works for polling mode
#	define PHASE_B_COMP 0x400000C5 // pa4
#	define PHASE_C_COMP 0x400000D5 // pa5
#endif

#ifdef HARDWARE_GROUP_L4_A

#	define MCU_L431
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM15
#	define IC_TIMER_POINTER htim15

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_5
#	define DMA_HANDLE_TYPE_DEF hdma_tim15_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define USE_COMP_1

#	ifdef COMP_ORDER_L4_A_045
#		define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO3 // pa0
#		define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO4 // pa4
#		define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO5 // pa5
#	endif

#	ifdef COMP_ORDER_L4_A_540
#		define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO5 // pa5  /// THIS CONFIG FOR T-MOTOR
#		define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO4 // pa4
#		define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO3 // pa0
#	endif

#	define COMMON_COMP LL_COMP_INPUT_PLUS_IO3

#	define CURRENT_SENSE_ADC_PIN LL_GPIO_PIN_3
#	define VOLTAGE_SENSE_ADC_PIN LL_GPIO_PIN_6

#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_8
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_11

#endif

#ifdef HARDWARE_GROUP_L4_B

#	define MCU_L431
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA

#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM15
#	define IC_TIMER_POINTER htim15

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_5
#	define DMA_HANDLE_TYPE_DEF hdma_tim15_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define USE_COMP_2
#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO5 // pa5
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO4 // pa4
#	define COMMON_COMP LL_COMP_INPUT_PLUS_IO1
//#define USE_LED_STRIP
//#define WS2812_PIN LL_GPIO_PIN_3

#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_8
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_11
#	define ADC_CHANNEL_TEMP LL_ADC_CHANNEL_6

#endif

#ifdef HARDWARE_GROUP_L4_C

#	define MCU_L431
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM15
#	define IC_TIMER_POINTER htim15

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_5
#	define DMA_HANDLE_TYPE_DEF hdma_tim15_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define USE_COMP_1

#	define COMMON_COMP LL_COMP_INPUT_PLUS_IO3 //pa1

#	define CURRENT_SENSE_ADC_PIN LL_GPIO_PIN_3
#	define VOLTAGE_SENSE_ADC_PIN LL_GPIO_PIN_6

#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_8
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_11

#endif

#ifdef HARDWARE_GROUP_L4_045
#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO3 // pa0
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO4 // pa4
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO5 // pa5
#endif

#ifdef HARDWARE_GROUP_L4_054
#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO3 // pa0
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO5 // pa5
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO4 // pa4
#endif

#ifdef HARDWARE_GROUP_L4_N

#	define MCU_L431
#	define USE_TIMER_15_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_2
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM15
#	define IC_TIMER_POINTER htim15

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_5
#	define DMA_HANDLE_TYPE_DEF hdma_tim15_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel5_IRQn

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define USE_COMP_2
#	define PHASE_A_COMP LL_COMP_INPUT_MINUS_IO2 // pb7
#	define PHASE_B_COMP LL_COMP_INPUT_MINUS_IO5 // pa5
#	define PHASE_C_COMP LL_COMP_INPUT_MINUS_IO4 // pa4
#	define COMMON_COMP LL_COMP_INPUT_PLUS_IO1

#	define CURRENT_SENSE_ADC_PIN LL_GPIO_PIN_3
#	define VOLTAGE_SENSE_ADC_PIN LL_GPIO_PIN_6

#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_8
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_11

#endif

//NXP hardware group of the MCXA133
#ifdef HARDWARE_GROUP_NXP_MCXA133

#	define MCU_A133

//This is the Dshot/PWM input pin
#	define INPUT_PIN 2 //P1.2
#	define INPUT_PIN_PORT PORT1
#	define INPUT_PIN_GPIO GPIO1
#	define INPUT_PIN_CAPTURE_INP 1 //CT_INP0, check datasheet for correct value
#	define INPUT_PIN_ALT_FUNC 5	//CTIMER Capture input

//This is the Dshot/PWM timer
#	define IC_TIMER_REGISTER CTIMER0

//This is the DMA used for the Dshot/PWM data transfer
#	define INPUT_DMA_CHANNEL 0 //DMA channel 0
#	define IC_DMA_IRQ_NAME DMA_CH0_IRQn

//Assign the pins/PORTs/GPIOs for each gate signal
#	define PHASE_A_PIN_LOW 0      //Pin number
#	define PHASE_A_PORT_LOW PORT3 //PORT number
#	define PHASE_A_GPIO_LOW GPIO3 //GPIO number
#	define PHASE_A_PIN_HIGH 1
#	define PHASE_A_PORT_HIGH PORT3
#	define PHASE_A_GPIO_HIGH GPIO3

#	define PHASE_B_PIN_LOW 8
#	define PHASE_B_PORT_LOW PORT3
#	define PHASE_B_GPIO_LOW GPIO3
#	define PHASE_B_PIN_HIGH 9
#	define PHASE_B_PORT_HIGH PORT3
#	define PHASE_B_GPIO_HIGH GPIO3

#	define PHASE_C_PIN_LOW 10
#	define PHASE_C_PORT_LOW PORT3
#	define PHASE_C_GPIO_LOW GPIO3
#	define PHASE_C_PIN_HIGH 11
#	define PHASE_C_PORT_HIGH PORT3
#	define PHASE_C_GPIO_HIGH GPIO3

#	define PHASE_A_COMP_INP 3 //P1.0 COMP0_IN3
#	define PHASE_A_COMP_UNIT CMP0
#	define PHASE_B_COMP_INP 3 //P1.1 COMP1_IN3
#	define PHASE_B_COMP_UNIT CMP1
#	define PHASE_C_COMP_INP 1 //P1.3 COMP0_IN1
#	define PHASE_C_COMP_UNIT CMP0

#	define COMMON_COMP0_INP 0 //P2.2 COMP0_IN0
#	define COMMON_COMP1_INP 0 //P2.3 COMP1_IN0

//Assign UART pins and module
#	define SERIAL_TELEMETRY LPUART1
#	define SERIAL_TELEMETRY_MODULE 1
#	define SERIAL_TELEMETRY_TX_PORT PORT1 //P1.9
#	define SERIAL_TELEMETRY_TX_PIN 9
#	define SERIAL_TELEMETRY_TX_ALT_FUNC 2

//Assign ADC pins and channels
#	define CURRENT_SENSE_ADC_PIN 7	 //P2.7
#	define VOLTAGE_SENSE_ADC_PIN 16 //P2.16
#	define SENSE_ADC_PORT PORT2

#	define CURRENT_ADC_CHANNEL 7
#	define VOLTAGE_ADC_CHANNEL 6
#	define TEMP_ADC_CHANNEL 26

//#define LOOP_FREQUENCY_HZ 10000
#endif
/************************************ G031 Hardware Groups
 * ************************************************/

#ifdef HARDWARE_GROUP_G031_A

#	define MCU_G031
//#define EXTI_TYPE_BAC            // ??

#	define USE_TIMER_3_CHANNEL_1
#	define INPUT_PIN LL_GPIO_PIN_6
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL LL_TIM_CHANNEL_CH1
#	define IC_TIMER_REGISTER TIM3
#	define IC_TIMER_POINTER htim3

#	define INPUT_DMA_CHANNEL LL_DMA_CHANNEL_1
#	define DMA_HANDLE_TYPE_DEF hdma_tim3_ch1
#	define IC_DMA_IRQ_NAME DMA1_Channel1_IRQn

#	define PHASE_A_EXTI_PORT GPIOC
#	define PHASE_B_EXTI_PORT GPIOB
#	define PHASE_C_EXTI_PORT GPIOB

#	define PHASE_A_EXTI_PIN LL_GPIO_PIN_14
#	define PHASE_B_EXTI_PIN LL_GPIO_PIN_7
#	define PHASE_C_EXTI_PIN LL_GPIO_PIN_1

#	define PHASE_A_EXTI_LINE 14
#	define PHASE_B_EXTI_LINE 7
#	define PHASE_C_EXTI_LINE 1

#	define SYSCFG_EXTI_PORTA LL_EXTI_CONFIG_PORTC
#	define SYSCFG_EXTI_PORTB LL_EXTI_CONFIG_PORTB
#	define SYSCFG_EXTI_PORTC LL_EXTI_CONFIG_PORTB

#	define SYSCFG_EXTI_LINEA LL_EXTI_CONFIG_LINE14
#	define SYSCFG_EXTI_LINEB LL_EXTI_CONFIG_LINE7
#	define SYSCFG_EXTI_LINEC LL_EXTI_CONFIG_LINE1

#	define PHASE_A_LL_EXTI_LINE LL_EXTI_LINE_14
#	define PHASE_B_LL_EXTI_LINE LL_EXTI_LINE_7
#	define PHASE_C_LL_EXTI_LINE LL_EXTI_LINE_1

#	define EXTI_IRQ1_NAME EXTI0_1_IRQn
#	define EXTI_IRQ2_NAME EXTI4_15_IRQn

//#define PHASE_A_GPIO_LOW LL_GPIO_PIN_15
//#define PHASE_A_GPIO_PORT_LOW GPIOB
//#define PHASE_A_GPIO_HIGH LL_GPIO_PIN_10
//#define PHASE_A_GPIO_PORT_HIGH GPIOA

//#define PHASE_B_GPIO_LOW LL_GPIO_PIN_14
//#define PHASE_B_GPIO_PORT_LOW GPIOB
//#define PHASE_B_GPIO_HIGH LL_GPIO_PIN_9
//#define PHASE_B_GPIO_PORT_HIGH GPIOA

//#define PHASE_C_GPIO_LOW LL_GPIO_PIN_13
//#define PHASE_C_GPIO_PORT_LOW GPIOB
//#define PHASE_C_GPIO_HIGH LL_GPIO_PIN_8
//#define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define PHASE_A_GPIO_LOW LL_GPIO_PIN_14
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH LL_GPIO_PIN_9
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW LL_GPIO_PIN_13
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH LL_GPIO_PIN_8
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW LL_GPIO_PIN_15
#	define PHASE_C_GPIO_PORT_LOW GPIOB
#	define PHASE_C_GPIO_HIGH LL_GPIO_PIN_10
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#	define VOLTAGE_ADC_PIN LL_GPIO_PIN_5
#	define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_5

#	define CURRENT_ADC_PIN LL_GPIO_PIN_4
#	define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_4

#endif

#ifdef HARDWARE_GROUP_CH_A

#	define MCU_CH32V203
#	define USE_TIMER_15_CHANNEL_1

#	define INPUT_PIN GPIO_Pin_0
#	define INPUT_PIN_PORT GPIOA
#	define IC_TIMER_CHANNEL (1 - 1)
#	define IC_TIMER_REGISTER TIM2
#	define INPUT_DMA_CHANNEL DMA1_Channel5
#	define IC_DMA_IRQ_NAME DMA1_Channel5_IRQn

#	define PHASE_A_GPIO_LOW GPIO_Pin_1
#	define PHASE_A_GPIO_PORT_LOW GPIOB
#	define PHASE_A_GPIO_HIGH GPIO_Pin_10
#	define PHASE_A_GPIO_PORT_HIGH GPIOA

#	define PHASE_B_GPIO_LOW GPIO_Pin_0
#	define PHASE_B_GPIO_PORT_LOW GPIOB
#	define PHASE_B_GPIO_HIGH GPIO_Pin_9
#	define PHASE_B_GPIO_PORT_HIGH GPIOA

#	define PHASE_C_GPIO_LOW GPIO_Pin_7
#	define PHASE_C_GPIO_PORT_LOW GPIOA
#	define PHASE_C_GPIO_HIGH GPIO_Pin_8
#	define PHASE_C_GPIO_PORT_HIGH GPIOA

#endif

/************************************ MCU COMMON PERIPHERALS
 * **********************************************/

#ifdef MCU_F051
#	define STMICRO
#	define CPU_FREQUENCY_MHZ 48
#	define EEPROM_START_ADD (uint32_t)0x08007C00
#	define INTERVAL_TIMER TIM2
#	define TEN_KHZ_TIMER TIM6
#	define UTILITY_TIMER TIM17
#	define COM_TIMER TIM14
#	define APPLICATION_ADDRESS 0x08001000
#	define MAIN_COMP COMP1
#	define EXTI_LINE LL_EXTI_LINE_21
#	ifndef TARGET_MIN_BEMF_COUNTS
#		define TARGET_MIN_BEMF_COUNTS 2
#	endif
#	define COMPARATOR_IRQ ADC1_COMP_IRQn
#	define USE_ADC
#	ifndef CURRENT_ADC_PIN
#		define CURRENT_ADC_PIN LL_GPIO_PIN_6
#		define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_6
#	endif
#	ifndef VOLTAGE_ADC_PIN
#		define VOLTAGE_ADC_PIN LL_GPIO_PIN_3
#		define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_3
#	endif
#	define COM_TIMER_IRQ TIM14_IRQn
#	define DSHOT_PRIORITY_THRESHOLD 120
#	define COMP_PA0 0b1100001
#	define COMP_PA4 0b1000001
#	define COMP_PA5 0b1010001
#endif

#ifdef MCU_F031
#	define NEED_INPUT_READY
#	define STMICRO
#	define CPU_FREQUENCY_MHZ 48
#	define EEPROM_START_ADD (uint32_t)0x08007C00
#	define INTERVAL_TIMER TIM3
#	ifdef USE_TIMER_16
#		define TEN_KHZ_TIMER TIM2
#	else
#		define TEN_KHZ_TIMER TIM16
#	endif
#	define UTILITY_TIMER TIM17
#	define COM_TIMER TIM14
#	define APPLICATION_ADDRESS 0x08001000
#	define TARGET_MIN_BEMF_COUNTS 2
// #define USE_SERIAL_TELEMETRY // moved to individual ESCs
#	define USE_ADC
#	define LOOP_FREQUENCY_HZ 20000
#	define POLLING_MODE_THRESHOLD 500
#endif

#ifdef MCU_G071
#	define STMICRO
#	define CPU_FREQUENCY_MHZ 64
#	ifdef SIXTY_FOUR_KB_MEMORY
#		define EEPROM_START_ADD (uint32_t)0x0800F800
#	else
#		define EEPROM_START_ADD (uint32_t)0x0801F800
#	endif
#	define INTERVAL_TIMER TIM2
#	define TEN_KHZ_TIMER TIM6
#	define UTILITY_TIMER TIM17
#	define COM_TIMER TIM14
#	define APPLICATION_ADDRESS 0x08001000
#	define MAIN_COMP COMP2
#	define EXTI_LINE LL_EXTI_LINE_18

#	ifndef TARGET_MIN_BEMF_COUNTS
#		define TARGET_MIN_BEMF_COUNTS 2
#	endif
#	define COMPARATOR_IRQ ADC1_COMP_IRQn
#	define USE_ADC
#	ifndef CURRENT_ADC_CHANNEL
#		define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_5
#	endif
#	ifndef VOLTAGE_ADC_CHANNEL
#		define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_6
#	endif
#	ifndef CURRENT_ADC_PIN
#		define CURRENT_ADC_PIN LL_GPIO_PIN_5
#	endif
#	ifndef VOLTAGE_ADC_PIN
#		define VOLTAGE_ADC_PIN LL_GPIO_PIN_6
#	endif
#	define DSHOT_PRIORITY_THRESHOLD 60
#	define COM_TIMER_IRQ TIM14_IRQn
#endif

#ifdef MCU_G031
#	define STMICRO
#	define CPU_FREQUENCY_MHZ 64
#	define EEPROM_START_ADD (uint32_t)0x0800F800
#	define INTERVAL_TIMER TIM2
#	define TEN_KHZ_TIMER TIM16
#	define UTILITY_TIMER TIM17
#	define COM_TIMER TIM14
#	define APPLICATION_ADDRESS 0x08001000

#	ifndef TARGET_MIN_BEMF_COUNTS
#		define TARGET_MIN_BEMF_COUNTS 2
#	endif
//#define COMPARATOR_IRQ ADC1_COMP_IRQn
#	define USE_ADC
#	ifndef CURRENT_ADC_CHANNEL
#		define CURRENT_ADC_CHANNEL LL_ADC_CHANNEL_4
#	endif
#	ifndef VOLTAGE_ADC_CHANNEL
#		define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_5
#	endif
#	ifndef CURRENT_ADC_PIN
#		define CURRENT_ADC_PIN LL_GPIO_PIN_4
#	endif
#	ifndef VOLTAGE_ADC_PIN
#		define VOLTAGE_ADC_PIN LL_GPIO_PIN_5
#	endif
#	define DSHOT_PRIORITY_THRESHOLD 60
#	define COM_TIMER_IRQ TIM14_IRQn
#endif

#ifdef MCU_G431
#	define STMICRO
#	define CPU_FREQUENCY_MHZ 160
#	ifndef EEPROM_START_ADD
#		define EEPROM_START_ADD (uint32_t)0x0800F800
#	endif
#	define INTERVAL_TIMER TIM2
#	define TEN_KHZ_TIMER TIM6
#	define UTILITY_TIMER TIM17
#	ifndef COM_TIMER
#		define COM_TIMER TIM16
#	endif
#	define APPLICATION_ADDRESS 0x08001000
#	define MAIN_COMP COMP2
#	define EXTI_LINE LL_EXTI_LINE_22
#	define TARGET_MIN_BEMF_COUNTS 3
#	define COMPARATOR_IRQ COMP1_2_3_IRQn
#	define USE_ADC
#	ifndef VOLTAGE_ADC_CHANNEL
#		define VOLTAGE_ADC_CHANNEL LL_ADC_CHANNEL_6
#	endif
#	ifndef VOLTAGE_ADC_PIN
#		define VOLTAGE_ADC_PIN LL_GPIO_PIN_6
#	endif
#	ifndef AF_A_LOW
#		define AF_A_LOW LL_GPIO_AF_6
#	endif
#	ifndef AF_B_LOW
#		define AF_B_LOW LL_GPIO_AF_6
#	endif
#	ifndef AF_C_LOW
#		define AF_C_LOW LL_GPIO_AF_6
#	endif
#	ifndef CAN_TX_PIN
#		define CAN_TX_PIN LL_GPIO_PIN_12
#		define CAN_TX_PORT GPIOA
#	endif
#	ifndef CAN_RX_PIN
#		define CAN_RX_PIN LL_GPIO_PIN_11
#		define CAN_RX_PORT GPIOA
#	endif
#	ifndef VOLTAGE_ADC_PORT
#		define VOLTAGE_ADC_PORT GPIOA
#	endif
#	ifndef CURRENT_ADC_PORT
#		define CURRENT_ADC_PORT GPIOA
#	endif

#	define DSHOT_PRIORITY_THRESHOLD 60
#	ifndef COM_TIMER_IRQ
#		define COM_TIMER_IRQ TIM1_UP_TIM16_IRQn
#	endif
#endif

#ifdef MCU_GDE23
#	define GIGADEVICES
#	define CPU_FREQUENCY_MHZ 72

#	define EEPROM_START_ADD (uint32_t)0x08007C00

#	define INTERVAL_TIMER TIMER5
#	define TEN_KHZ_TIMER TIMER13
#	define UTILITY_TIMER TIMER16
#	define COM_TIMER TIMER15
#	define APPLICATION_ADDRESS 0x08001000
#	define EXTI_LINE EXTI_21
#	define TARGET_MIN_BEMF_COUNTS 4
#	define USE_ADC
#	define COMPARATOR_IRQ ADC_CMP_IRQn
#	define COM_TIMER_IRQ TIMER15_IRQn
#	ifndef CURRENT_ADC_CHANNEL
#		define CURRENT_ADC_CHANNEL ADC_CHANNEL_6
#		define CURRENT_ADC_PIN GPIO_PIN_6
#	endif
#	ifndef VOLTAGE_ADC_CHANNEL
#		define VOLTAGE_ADC_CHANNEL ADC_CHANNEL_3
#		define VOLTAGE_ADC_PIN GPIO_PIN_3
#	endif
#	define DSHOT_PRIORITY_THRESHOLD 50
#endif

#ifdef MCU_AT421
#	define ARTERY
#	define CPU_FREQUENCY_MHZ 120
#	define EEPROM_START_ADD (uint32_t)0x08007C00
#	define INTERVAL_TIMER TMR6
#	define TEN_KHZ_TIMER TMR14
#	define UTILITY_TIMER TMR17
#	define COM_TIMER TMR16
#	define APPLICATION_ADDRESS 0x08001000
#	define EXTI_LINE EXINT_LINE_21
#	ifndef TARGET_MIN_BEMF_COUNTS
#		define TARGET_MIN_BEMF_COUNTS 3
#	endif
#	define COMPARATOR_IRQ ADC1_CMP_IRQn
#	define USE_ADC
#	ifndef CURRENT_ADC_CHANNEL
#		define CURRENT_ADC_CHANNEL ADC_CHANNEL_6
#	endif
#	ifndef CURRENT_ADC_PIN
#		define CURRENT_ADC_PIN GPIO_PINS_6
#	endif
#	ifndef VOLTAGE_ADC_CHANNEL
#		define VOLTAGE_ADC_CHANNEL ADC_CHANNEL_3
#	endif
#	ifndef VOLTAGE_ADC_PIN
#		define VOLTAGE_ADC_PIN GPIO_PINS_3
#	endif
#	ifndef TEMP_ADC_CHANNEL
#		define TEMP_ADC_CHANNEL ADC_CHANNEL_16
#	endif
#	define DSHOT_PRIORITY_THRESHOLD 50
#	define COM_TIMER_IRQ TMR16_GLOBAL_IRQn
#endif

#ifdef MCU_AT415
#	define ARTERY
#	define CPU_FREQUENCY_MHZ 144
#	ifndef EEPROM_START_ADD
#		define EEPROM_START_ADD (uint32_t)0x08007C00
#	endif
#	define INTERVAL_TIMER TMR4
#	define TEN_KHZ_TIMER TMR9
#	define UTILITY_TIMER TMR10
#	define COM_TIMER TMR11
#	define APPLICATION_ADDRESS 0x08001000
#	define EXTI_LINE EXINT_LINE_19
#	define TARGET_MIN_BEMF_COUNTS 3
#	define USE_ADC
#	define COMPARATOR_IRQ CMP1_IRQn
// #define DSHOT_PRE            95
#	define DSHOT_PRIORITY_THRESHOLD 50
#	define COM_TIMER_IRQ TMR1_TRG_HALL_TMR11_IRQn
#endif

#ifdef MCU_L431
#	define STMICRO
#	define CPU_FREQUENCY_MHZ 80
#	ifndef EEPROM_START_ADD
#		define EEPROM_START_ADD (uint32_t)0x0800F800
#	endif
#	define INTERVAL_TIMER TIM2
#	define TEN_KHZ_TIMER TIM6
#	define UTILITY_TIMER TIM7
#	define COM_TIMER TIM16
#	define APPLICATION_ADDRESS 0x08001000
#	ifdef USE_COMP_2
#		define MAIN_COMP COMP2
#		define EXTI_LINE LL_EXTI_LINE_22
#	endif
#	ifdef USE_COMP_1
#		define MAIN_COMP COMP1
#		define EXTI_LINE LL_EXTI_LINE_21
#	endif
#	ifndef TARGET_MIN_BEMF_COUNTS
#		define TARGET_MIN_BEMF_COUNTS 3
#	endif
#	define COM_TIMER_IRQ TIM1_UP_TIM16_IRQn
#	define DSHOT_PRIORITY_THRESHOLD 60
#	define COMPARATOR_IRQ COMP_IRQn
#	define USE_ADC
#endif

//NXP MCXA133/133
#ifdef MCU_A133
//#define STMICRO
#	define NXP
#	define CPU_FREQUENCY_MHZ 96 //Is the CPU/System clock, main_clk is 192MHz
#	ifndef EEPROM_START_ADD
#		define EEPROM_START_ADD (uint32_t)0xE000 //Flash is 128kB, sector is 8kB, we use 64kB flash
#	endif

//Assign correct timer functions to timers
#	define INTERVAL_TIMER CTIMER2
#	define TEN_KHZ_TIMER LPTMR0
#	define UTILITY_TIMER SysTick
#	define COM_TIMER CTIMER1
#	define TIM1_AUTORELOAD 8000 //Reloads the PWM at 24kHz. 192MHz clock for FlexPWM

//Define the DMA channels used
#	define DMA_CH_DshotPWM 0
#	define DMA_CH_DshotPWM_IRQ DMA_CH0_IRQn
#	define DMA_CH_ADC 1
#	define DMA_CH_ADC_IRQ DMA_CH1_IRQn
#	define DMA_CH_UART 2
#	define DMA_CH_UART_IRQ DMA_CH2_IRQn

#	ifndef TARGET_MIN_BEMF_COUNTS
#		define TARGET_MIN_BEMF_COUNTS 3
#	endif

//Assign interrupt routines
#	define COM_TIMER_IRQ CTIMER1_IRQn
#	define DSHOT_PRIORITY_THRESHOLD 60
#	define COMP0_IRQ CMP0_IRQn
#	define COMP1_IRQ CMP1_IRQn
#	define USE_ADC
#endif

#ifdef MCU_CH32V203
#	define WCH
#	define NEED_INPUT_READY
#	define ERASED_FLASH_BYTE 0x39
#	define CPU_FREQUENCY_MHZ 48 //PWM freq is 48MHz, CPU freq is 96MHz
#	define EEPROM_START_ADD (uint32_t)0x0800f800
#	define INTERVAL_TIMER TIM4
#	define TEN_KHZ_TIMER SysTick
#	define UTILITY_TIMER TIM4
#	define COM_TIMER TIM3
#	define TIM1_AUTORELOAD 1999
#	define APPLICATION_ADDRESS 0x08001000

#	define TARGET_MIN_BEMF_COUNTS 3
#	define USE_ADC
#	define DSHOT_PRIORITY_THRESHOLD 50
#	define COM_TIMER_IRQ TIM3_IRQn

#	ifndef USE_PA2_AS_COMP
#		define COMPARATOR_IRQ EXTI3_IRQn
#		define COMPARATOR_IRQ_2 EXTI4_IRQn
#	else
#		define COMPARATOR_IRQ EXTI2_IRQn
#	endif

#endif

#ifdef MCU_SITL
// Host-native SITL MCU layer: timers/IRQ/ADC are emulated in Mcu/SITL while
// the vehicle policy (sense gains, ramp, ZC handoff) comes from the
// AM32_SITL_CAN target block above and matches ARK_4IN1_F051. CPU_FREQUENCY
// stays at 160 so the sim timer scale matches the existing plant models;
// the F051's 48 MHz is a silicon detail the native port does not need.
#	define STMICRO
#	define CPU_FREQUENCY_MHZ 160
#	ifndef EEPROM_START_ADD
#		define EEPROM_START_ADD (uint32_t)0x0800F800
#	endif
#	define INTERVAL_TIMER TIM2
#	define TEN_KHZ_TIMER TIM6
#	define UTILITY_TIMER TIM17
#	define COM_TIMER TIM16
#	define APPLICATION_ADDRESS 0x08001000
#	ifndef TARGET_MIN_BEMF_COUNTS
#		define TARGET_MIN_BEMF_COUNTS 3
#	endif
#	define COMPARATOR_IRQ SITL_IRQ_COMP
#	define COM_TIMER_IRQ SITL_IRQ_COM
#	define IC_DMA_IRQ_NAME SITL_IRQ_DMA
#	define USE_ADC
#	define DSHOT_PRIORITY_THRESHOLD 60
// the SITL harness provides the real main(), the firmware main() is
// started by the harness under this name
#	define main am32_main
#endif

#ifndef LOOP_FREQUENCY_HZ
#	define LOOP_FREQUENCY_HZ 20000
#endif

#define PID_LOOP_DIVIDER (LOOP_FREQUENCY_HZ / 1000)

// default to no DroneCAN support
#ifndef DRONECAN_SUPPORT
#	define DRONECAN_SUPPORT 0
#elif DRONECAN_SUPPORT == 1
// all DroneCAN ESCs use 128k flash layout
#	undef EEPROM_START_ADD
#	define EEPROM_START_ADD (uint32_t)0x0801F800
#endif

#ifndef NOMINAL_PWM
// use a nominal PWM for commutation via TIM1 of 24kHz
#	define NOMINAL_PWM 24000U
#endif

#ifndef ZC_SEARCH_BLANK_64THS
// half the commutation interval - the long-standing post-commutation blank
#	define ZC_SEARCH_BLANK_64THS 32
#endif
// 64ths of the interval. The default is spelled as the shift it replaces so
// that leaving the knob alone is provably a no-op - and so the general form's
// intermediate product cannot overflow on an interval it never sees anyway.
#if ZC_SEARCH_BLANK_64THS == 32
#	define ZC_SEARCH_BLANK(interval) ((interval) >> 1)
#else
#	define ZC_SEARCH_BLANK(interval) (((uint32_t)(interval) * ZC_SEARCH_BLANK_64THS) >> 6)
#endif

#ifndef TIM1_AUTORELOAD
// calculate commutation timer ARR based on a nominal 24kHz PWM
#	define TIM1_AUTORELOAD ((uint16_t)(CPU_FREQUENCY_MHZ * 1000U * 1000U / NOMINAL_PWM) - 1)
#endif

#ifndef POLLING_MODE_THRESHOLD
#	define POLLING_MODE_THRESHOLD 2000
#endif

// Place hot functions in RAM on MCUs that execute flash with wait states and
// have spare RAM. The F051 runs flash at 1WS, RAM at 0WS, so commutation and
// PWM interrupt code runs noticeably faster from RAM. With gcc the .ramfunc
// input section is placed inside .data so the startup data-init copy loads
// it; with Keil/armclang the scatter file places it and scatter-loading
// copies it before main. noclone keeps gcc LTO constant-propagation clones
// from escaping the section and is unknown to armclang, so it is gcc-only.
//
// optimize("O3"): firmware is built with global -Os; keep ISR/commutation
// paths speed-optimized without lifting every translation unit to -O3.
#ifdef MCU_F051
#	if defined(__GNUC__) && !defined(__clang__)
#		define RAM_FUNC __attribute__((section(".ramfunc"), noclone, optimize("O3")))
#	else
#		define RAM_FUNC __attribute__((section(".ramfunc"), optimize("O3")))
#	endif
#else
#	if defined(__GNUC__) && !defined(__clang__)
#		define RAM_FUNC __attribute__((optimize("O3")))
#	else
#		define RAM_FUNC
#	endif
#endif

/*
 * Zero-crossing front end selection (Inc/zc_frontend.h has the rationale).
 * Defined here so every file that includes targets.h sees it: a shared
 * branch on ZC_FRONTEND_G431 in a file without Inc/zc_frontend.h must not
 * silently compile the other branch. ZC_FRONTEND_G431 may be set by a target
 * only on the G431 or on SITL (ARK_G4_12S_SITL_CAN).
 */
#ifndef ZC_FRONTEND_SELECTED
#	define ZC_FRONTEND_SELECTED
#	if defined(ZC_FRONTEND_G431) && defined(MCU_F051)
#		error "ZC_FRONTEND_G431 on an F051 build would mix the F051 front end with the G431 shared branches"
#	endif
#	if defined(ZC_FRONTEND_G431) && !(defined(MCU_G431) || defined(MCU_SITL))
#		error "ZC_FRONTEND_G431 is only supported on MCU_G431 and on SITL"
#	endif
#	if defined(MCU_F051)
#		define ZC_FRONTEND_F051 1
#	elif defined(MCU_G431) || defined(ZC_FRONTEND_G431)
#		undef ZC_FRONTEND_G431
#		define ZC_FRONTEND_G431 1
#	else
#		define ZC_FRONTEND_STOCK 1
#	endif
#endif
