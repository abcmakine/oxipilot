/* SPDX-License-Identifier: BSD-3-Clause */
/* The core's hot path in internal RAM (IRAM) instead of flash: esp-hal
   includes this file inside its `.rwtext` output section when
   ESP_HAL_CONFIG_USE_RWTEXT_LD_HOOK is set (.cargo/config.toml). The
   ESP32 runs flash code through a 32 KB cache; the step misses it, and
   IRAM has no wait states. Only placement: no source of the core changes.
   The functions are chosen by name from the image's symbol sizes (the
   step with what LTO inlined into it, the estimator, the controllers and
   libm's trigonometry); IRAM holds about 120 KB for code. Each function's
   literal pool comes with it, so its L32R loads stay in reach. */
*(.literal.*Autopilot4step* .text.*Autopilot4step*)
*(.literal.*14core_estimator* .text.*14core_estimator*)
*(.literal.*12core_control* .text.*12core_control*)
*(.literal.*position_attitude_setpoint* .text.*position_attitude_setpoint*)
*(.literal.*4libm4math7sincosf* .text.*4libm4math7sincosf*)
*(.literal.*4libm4math9rem_pio2f* .text.*4libm4math9rem_pio2f*)
*(.literal.*4libm4math4cosf* .text.*4libm4math4cosf*)
