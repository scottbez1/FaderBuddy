/*
 * Copyright 2026 Scott Bezek
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <Arduino.h>
#include <util/delay.h>
#include <Wire.h>
#include <ptc_touch.h>
#include <EEPROM.h>

#include "shared/i2c_data.h"
#include "shared/bootloader_protocol.h"
#include "util.h"
#include "motor_cal.h"
#include "motor_control.h"

// App metadata footer for the I2C bootloader host (see BL_APP_META_ADDR):
// the two bytes at the fixed end-of-flash address, always equal to the same
// FW_VERSION reported at runtime via REG_FW_VERSION below. Linked to that
// fixed address by -Wl,--section-start=.fw_meta=... in platformio.ini
// (env:fb_app_only); the bootloader does not read this.
extern "C" __attribute__((section(".fw_meta"), used))
const uint8_t FW_VERSION_FOOTER[2] = {
    (uint8_t)((FW_VERSION >> 8) & 0xFF),
    (uint8_t)(FW_VERSION & 0xFF),
};

#define PIN_LED (PIN_PB2)
#define LED_bm (1 << 2)  // PIN_LED on VPORTB, for direct port access

// Heartbeat blink period for PIN_LED, in ms (25% duty cycle). Overridable via
// build flag (-DDEBUG_LED_BLINK_PERIOD_MS=N) -- e.g. the fixed "old firmware"
// factory test image (see production_tools/programAndTest/factory_test_images/
// old_app_fw0.hex) is built with this halved so it's visually
// distinguishable from current firmware by blink rate alone.
#ifndef DEBUG_LED_BLINK_PERIOD_MS
#define DEBUG_LED_BLINK_PERIOD_MS (512)
#endif

#define PIN_MOTOR_nSLEEP (PIN_PB3)
#define MOTOR_nSLEEP_bm (1 << 3)  // PIN_MOTOR_nSLEEP on VPORTB, for direct port access

// Energizing pin A moves fader toward the motor end
#define PIN_MOTOR_A (PIN_PA4)
#define PIN_MOTOR_B (PIN_PA5)

// Value increases as fader approaches the motor end
#define PIN_FADER (PIN_PA6)

#define PIN_TOUCH (PIN_PC3)

#define PIN_ADDR_0 (PIN_PC2)
#define PIN_ADDR_1 (PIN_PC1)
#define PIN_ADDR_2 (PIN_PC0)

// PWM configuration
#if defined(MILLIS_USE_TIMERA0) || defined(__AVR_ATtinyxy2__)
  #error "This sketch takes over TCA0, don't use for millis here.  Pin mappings on 8-pin parts are different"
#endif

#define MOVEMENT_TIMEOUT_MILLIS (8000)
#define TOUCH_OVERRIDE_DURATION_THRESHOLD (50)
#define REMOTE_MOVEMENT_STEADY_THRESHOLD (300)
#define IDLE_DURATION_THRESHOLD (1000)

// Haptic parameters. Haptics pull toward a target through the same control law
// as remote moves (move_toward()), so there is no separate force model here -
// just where to pull to, and how hard it may push.
#define HAPTIC_MIN_PWM (110)            // Drive cap at strength 0 (slow decay)
#define HAPTIC_MAGNET_RANGE (60)        // Active range for magnetic endpoints (ADC units)

// Tap detection timing
#define TAP_MAX_DURATION (200)            // Maximum tap press duration (ms)
#define DOUBLE_TAP_MAX_INTERVAL (200)     // Maximum time between taps (ms)
#define TAP_MAX_MOVEMENT (10)             // Maximum position change during tap (ADC units)

// Tap detection state machine
enum TapState : uint8_t {
  TAP_NONE = 0,                // No tap in progress
  TAP_FIRST_PRESSED,           // First tap touch detected
  TAP_WAITING_FOR_DOUBLE,      // Waiting to see if second tap occurs
  TAP_SECOND_PRESSED,          // Second tap touch detected
};

// Fixed-rate control tick, so gains and filter time constants keep the same
// meaning regardless of how long touch processing takes on a given loop().
#define CONTROL_TICK_US (500)           // 2 kHz (leaves loop headroom for touch)
#define VELOCITY_TAU_S (0.004f)         // velocity estimate smoothing, seconds

// Live gains - declared in motor_control.h, derived by motor_cal.cpp, defined
// here alongside the control law that consumes them. DEBUG_DRIVE builds let a
// host overwrite them at runtime via REG_DEBUG_GAINS.
float move_bd[2];
float move_inv_k[2];
float move_kv = MOVE_KV;
int16_t move_takeup_duty = MOVE_TAKEUP_DUTY;
float move_deadband = MOVE_DEADBAND;
float move_vel_min = MOVE_VEL_MIN;
#if DEBUG_DRIVE
// Runtime-tunable copies, so gain sweeps don't need a reflash per trial.
float move_vref_slope = MOVE_VREF_SLOPE;
float move_ramp_rate = MOVE_RAMP_RATE;
float move_takeup_ramp_rate = MOVE_TAKEUP_RAMP_RATE;
#else
#define move_vref_slope MOVE_VREF_SLOPE
#define move_ramp_rate MOVE_RAMP_RATE
#define move_takeup_ramp_rate MOVE_TAKEUP_RAMP_RATE
#endif

const float ALPHA = 0.05;
float input_ewma = 0;
float stiction_ramp = 0;                // extra drive ramped in while stalled
float move_max_velocity = MOVE_VEL_UNLIMITED;  // 0 = unlimited
float drive_ceiling = MOVE_MAX_DUTY;    // take-up ceiling, re-armed on direction change
int8_t move_direction = 0;              // commanded direction of the move in progress
float velocity_ewma = 0;                // ADC counts/sec, + toward the motor end
float last_control_ewma = 0;
uint32_t last_control_tick_us = 0;
uint32_t last_control_exec_us = 0;
uint32_t control_dt_us = CONTROL_TICK_US;  // measured interval of the current tick
#if DEBUG_DRIVE
uint16_t control_tick_period_us = CONTROL_TICK_US;  // runtime-tunable for sweeps
#else
#define control_tick_period_us CONTROL_TICK_US
#endif

// Touch state
cap_sensor_t touch_sensor;
uint16_t touch_recal_count = 0;  // Count of touch recalibrations since boot

// I2C slave base address (before A0/A1/A2 jumpers are applied)
const uint8_t I2C_BASE_ADDRESS = 0x20;

// EEPROM calibration storage. The magic changes whenever the layout does; an
// older record simply fails validation and the unit falls back to defaults
// until self-calibration is run again, which it needs anyway.
#define EEPROM_CALIBRATION_ADDR 0
#define EEPROM_CALIBRATION_MAGIC 0xCAF1  // Magic number to validate EEPROM data

struct CalibrationData {
  uint16_t magic;         // Magic number for validation
  uint16_t calib_min;     // Minimum ADC value (fader at one end)
  uint16_t calib_max;     // Maximum ADC value (fader at other end)
  MotorCalData motor;     // Per-unit motor characterisation (valid=0 if absent)
  uint16_t checksum;      // Simple checksum for data integrity
};

uint16_t input_calib_min = 40;
uint16_t input_calib_max = 1010;

int16_t target_adc = 512;
uint8_t current_register = REG_VERSION;  // Track which register was last accessed

// Haptic configuration storage
uint16_t haptic_config = 0;  // Bit-packed haptic configuration register (currently active layer's config)

// Layer state storage (27 bytes total) - Protocol v5+
uint16_t layer_haptic_configs[8];      // 16 bytes - 16-bit haptic config per layer
uint8_t layer_haptic_start[8];         // 8 bytes - haptic range start, 0-255 position (see HAPTIC_RANGE_*)
uint8_t layer_haptic_end[8];           // 8 bytes - haptic range end, 0-255 position
uint8_t layer_haptic_snap[8];          // 8 bytes - detent snap point, 1/256ths of a gap
uint8_t layer_restore_positions[8];    // 8 bytes - restore position per layer (0-255)
uint8_t layer_speeds[8];               // 8 bytes - per-layer move speed (see LAYER_SPEED_*)
uint8_t active_layer = 0;              // 1 byte - currently active layer (0-7)
uint8_t pending_layer_change = 0xFF;   // 1 byte - deferred layer change (0xFF = none, 0-7 = layer)
uint8_t queried_layer = 0;             // 1 byte - for layer-addressed read protocol

const int16_t WINDOW_SIZE = 8;
int16_t position_window_upper = WINDOW_SIZE;
int16_t position_window_lower = 0;
int16_t position = 0;

uint32_t state = (Mode::MODE_INPUT_IDLE << STATE_MODE_bp);

// ============================================================================
// ISR <-> Main Loop Communication
// ============================================================================
// All variables used to pass data between ISR and main loop are prefixed with i2c_

// Main loop -> ISR communication (outgoing state for I2C reads)
volatile uint32_t i2c_outgoing_state = state;

// ISR -> Main loop communication (incoming requests from I2C writes)
volatile bool i2c_clear_error_request = false;
volatile bool i2c_self_cal_request = false;
volatile bool i2c_enter_bootloader_request = false;  // set when a valid REG_ENTER_BOOTLOADER arrives
volatile uint8_t i2c_layer_change_request = 0xFF;  // 0xFF = none, 0-7 = layer

struct LayerTargetWrite {
  uint8_t layer;
  uint8_t target;
  uint8_t speed;     // optional move speed (see LAYER_SPEED_*)
  bool has_speed;    // false = 3-byte write, leave the layer's speed as-is
  bool valid;
};
volatile LayerTargetWrite i2c_layer_target_write = {0, 0, LAYER_SPEED_FULL, false, false};

struct LayerHapticWrite {
  uint8_t layer;
  uint16_t config;
  uint8_t start;     // optional range/snap; defaults on a 4-byte write
  uint8_t end;
  uint8_t snap;
  bool valid;
};
volatile LayerHapticWrite i2c_layer_haptic_write = {0, 0, 0, 0, 0, false};

#if DEBUG_DRIVE
// ---------------------------------------------------------------------------
// Open-loop drive register (system identification only; not built into the
// production firmware). Lets a host command a raw duty/decay/PWM-frequency
// combination so duty->velocity and friction breakaway can be measured
// directly instead of inferred from closed-loop behaviour.
// ---------------------------------------------------------------------------
#define DEBUG_DRIVE_WATCHDOG_MS (400)  // Auto-coast if the host stops refreshing
#define DEBUG_DRIVE_EDGE_MARGIN (30)   // ADC counts of endstop keep-out

volatile bool i2c_debug_gain_valid = false;
volatile uint8_t i2c_debug_gain_index = 0;
volatile int16_t i2c_debug_gain_value = 0;

volatile bool i2c_debug_drive_valid = false;
volatile uint8_t i2c_debug_drive_flags = 0;
volatile uint8_t i2c_debug_drive_duty = 0;

bool debug_drive_active = false;
int16_t debug_drive_value = 0;
bool debug_drive_slow_decay = false;
bool debug_drive_brake = false;
uint32_t debug_drive_last_update = 0;

// Snapshot of control-loop internals for REG_DEBUG_STATUS
float debug_status_velocity = 0;
float debug_status_error = 0;
uint16_t debug_status_loop_hz = 0;
uint16_t debug_status_tick_hz = 0;
uint16_t debug_loop_count = 0;
uint16_t debug_tick_count = 0;
uint32_t debug_rate_window_start = 0;
#endif

uint32_t remote_movement_start = 0;
uint32_t touch_state_change_millis = 0;
uint32_t remote_movement_steady_start = 0;
uint32_t input_last_change_millis = 0;
uint16_t remote_movement_start_position = 0;

// Tap detection state
TapState tap_state = TAP_NONE;
uint32_t tap_timestamp = 0;          // Timestamp of last tap-related event for duration/timeout tracking
uint16_t tap_position_start = 0;     // Raw ADC value when first touch started
uint8_t double_tap_nonce = 0;

bool pending_report_on_idle = false;

bool pending_calibrate_touch = false;
void calibrate_touch();
void reset_tap_detection();

// Forward declarations for layer management functions (Protocol v5+)
void request_layer_change(uint8_t new_layer);
void apply_layer_change(uint8_t new_layer);
void write_layer_target(uint8_t layer, uint8_t target);
void apply_move_speed(uint8_t speed);
void write_layer_haptic_config(uint8_t layer, uint16_t config, uint8_t start, uint8_t end, uint8_t snap);

Mode get_mode() {
  return static_cast<Mode>((state & STATE_MODE_bm) >> STATE_MODE_bp);
}

void set_mode(Mode mode) {
  state = (state & ~STATE_MODE_bm) | (mode << STATE_MODE_bp);

  if (mode != MODE_REMOTE_MOVEMENT_IN_PROGRESS) {
    // Any fresh movement starts without accumulated stiction ramp.
    stiction_ramp = 0;
  } else {
    // A commanded move is not local input, so drop any pending position-nonce
    // report - the host must not see the echo of its own command as a user move.
    pending_report_on_idle = false;
  }

  // Reset tap detection when entering modes where taps shouldn't be detected
  if (mode != MODE_INPUT_IDLE && mode != MODE_INPUT_ACTIVE) {
    reset_tap_detection();
  }
}

// ============================================================================
// Motor drive
// ============================================================================
// Declared in motor_control.h, which carries the bridge's truth table.
#define MOTOR_A_bm (1 << 4)
#define MOTOR_B_bm (1 << 5)

int16_t motor_drive_value = 0;  // Last applied signed drive, for status/LED

// Apply a signed motor drive.
//   drive > 0 pushes toward the motor end (rising ADC), < 0 toward the low end.
//   |drive| is 0..254, matching the TCA0 split-mode period.
//
// slow_decay selects how the off-portion of each PWM cycle is handled:
//   false (fast decay): PWM alternates drive <-> coast. Winding current decays
//     through the body diodes each cycle, so at high PWM frequency the average
//     current is far below what the duty implies and low-duty torque collapses.
//   true (slow decay): PWM alternates drive <-> brake, keeping current
//     circulating through the bridge. Average current (and torque) tracks duty
//     much more linearly, which is what lets us run an inaudible carrier
//     without losing low-speed authority.
void motor_set(int16_t drive, bool slow_decay, MotorIdle idle_mode) {
  if (drive > 254) drive = 254;
  if (drive < -254) drive = -254;
  motor_drive_value = drive;

  if (drive == 0) {
    // Set the static pin levels before releasing the pins from the timer, so
    // handover can't briefly present a drive combination.
    if (idle_mode == MOTOR_IDLE_BRAKE) {
      VPORTA.OUT |= (MOTOR_A_bm | MOTOR_B_bm);
    } else {
      VPORTA.OUT &= ~(MOTOR_A_bm | MOTOR_B_bm);
    }
    TCA0.SPLIT.CTRLB = 0;
    return;
  }

  uint8_t mag = (drive > 0) ? (uint8_t)drive : (uint8_t)(-drive);

  if (!slow_decay) {
    TCA0.SPLIT.HCMP1 = (drive > 0) ? mag : 0;
    TCA0.SPLIT.HCMP2 = (drive > 0) ? 0 : mag;
    TCA0.SPLIT.CTRLB = (TCA_SPLIT_HCMP1EN_bm | TCA_SPLIT_HCMP2EN_bm);
  } else {
    // Hold the leading pin high from PORT and PWM the trailing pin between
    // drive (low) and brake (high), so its high fraction is the inverse duty.
    if (drive > 0) {
      VPORTA.OUT |= MOTOR_A_bm;
      TCA0.SPLIT.HCMP2 = 254 - mag;
      TCA0.SPLIT.CTRLB = TCA_SPLIT_HCMP2EN_bm;
    } else {
      VPORTA.OUT |= MOTOR_B_bm;
      TCA0.SPLIT.HCMP1 = 254 - mag;
      TCA0.SPLIT.CTRLB = TCA_SPLIT_HCMP1EN_bm;
    }
  }
}

// At zero drive both the decay mode and the duty are irrelevant, so these two
// are the whole vocabulary of "stop": coast leaves the fader free to move,
// brake holds it against motion.
void motor_coast() { motor_set(0, false, MOTOR_IDLE_COAST); }
void motor_brake() { motor_set(0, false, MOTOR_IDLE_BRAKE); }

// Configure TCA0 for a single, permanently inaudible PWM carrier.
// Movement used to drop to DIV256 (306 Hz) because at 19.6 kHz with drive/coast
// PWM the motor needed ~190 duty to break away at all. Slow-decay drive (see
// motor_set) restores low-duty torque at the high carrier, so the audible
// carrier is no longer needed anywhere.
void setup_tca0() {
  // TakeOver TCA0 for PWM
  takeOverTCA0();

  // Enable split mode
  TCA0.SPLIT.CTRLD = TCA_SPLIT_SPLITM_bm;
  
  // Configure TCA0 for single-slope PWM
  // HCMPnEN bit: port output register for the corresponding WO[n+3] pin
  // PA4=WO4=HCMP1, PA5=WO5=HCMP2
  TCA0.SPLIT.CTRLB = (TCA_SPLIT_HCMP1EN_bm | TCA_SPLIT_HCMP2EN_bm);
  TCA0.SPLIT.HPER  = 254;
  TCA0.SPLIT.HCMP1 = 0;
  TCA0.SPLIT.HCMP2 = 0;

  TCA0.SPLIT.CTRLA = TCA_SPLIT_ENABLE_bm | TCA_SPLIT_CLKSEL_DIV4_gc;  // 19.6 kHz
}

// Big-endian multi-byte replies. Consolidating these into helpers rather than
// writing the bytes out at each call site is worth real flash on this part -
// every Wire.write() is a call, and the register handler has a lot of them.
void i2c_write_u16(uint16_t v) {
  uint8_t b[2] = {(uint8_t)(v >> 8), (uint8_t)v};
  Wire.write(b, 2);
}

void i2c_write_u32(uint32_t v) {
  uint8_t b[4] = {(uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v};
  Wire.write(b, 4);
}

// I2C request handler - called when master requests data
// IMPORTANT: This runs in ISR context - only read i2c_ prefixed state!
void onI2cRequest() {
  uint8_t r = current_register;
  if (r == REG_VERSION) {
      Wire.write(I2C_PROTOCOL_VERSION);
  } else if (r == REG_FW_VERSION) {
      i2c_write_u16(FW_VERSION);
  } else if (r == REG_STATE) {
      // Snapshot once: the main loop can update i2c_outgoing_state between
      // byte writes, which would hand the controller a torn value.
      i2c_write_u32(i2c_outgoing_state);
  } else if (r == REG_UPTIME) {
      i2c_write_u32(millis());
  } else if (r == REG_TOUCH_RAW) {
      i2c_write_u16(touch_sensor.sensorData);
  } else if (r == REG_SERIAL) {
      // Read 10-byte serial number from SIGROW
      Wire.write((const uint8_t *)&SIGROW.SERNUM0, 10);
  } else if (r == REG_TOUCH_DELTA) {
      // Touch delta (signed 16-bit): sensorData - reference
      i2c_write_u16((uint16_t)ptc_get_node_delta(&touch_sensor));
  } else if (r == REG_TOUCH_REF) {
      // Touch reference value (unsigned 16-bit)
      i2c_write_u16(touch_sensor.reference);
  } else if (r == REG_TOUCH_RECAL) {
      // Touch recalibration count (unsigned 16-bit)
      i2c_write_u16(touch_recal_count);
#if DEBUG_DRIVE
  } else if (r == REG_DEBUG_STATUS) {
      int16_t vel = (int16_t)debug_status_velocity;
      int16_t err_x8 = (int16_t)(debug_status_error * 8);
      const uint16_t vals[9] = {
        input_calib_min, input_calib_max, (uint16_t)target_adc,
        (uint16_t)motor_drive_value, (uint16_t)vel, (uint16_t)err_x8,
        debug_status_loop_hz, debug_status_tick_hz,
        (uint16_t)move_max_velocity,
      };
      for (uint8_t i = 0; i < 9; i++) i2c_write_u16(vals[i]);
#endif
  } else if (r == REG_MOTOR_CAL) {
      const uint8_t vals[12] = {
        motor_cal.valid,
        motor_cal.bd[MOTORCAL_RISING], motor_cal.bd[MOTORCAL_FALLING],
        motor_cal.k[MOTORCAL_RISING], motor_cal.k[MOTORCAL_FALLING],
        (uint8_t)(motor_cal.vjump[MOTORCAL_RISING] >> 8),
        (uint8_t)motor_cal.vjump[MOTORCAL_RISING],
        (uint8_t)(motor_cal.vjump[MOTORCAL_FALLING] >> 8),
        (uint8_t)motor_cal.vjump[MOTORCAL_FALLING],
        // What the control law actually runs with, derived or default, so a
        // host can see the outcome without knowing how it is derived.
        (uint8_t)(((uint16_t)move_vel_min) >> 8), (uint8_t)move_vel_min,
        (uint8_t)move_deadband,
      };
      Wire.write(vals, 12);
  } else if (r == REG_ACTIVE_LAYER) {
      Wire.write(active_layer);
  } else if (r == REG_LAYER_TARGET) {
      // Return restore position for the previously queried layer
      Wire.write(layer_restore_positions[queried_layer]);
  } else if (r == REG_LAYER_HAPTIC_CONFIG) {
      // Return haptic config for the previously queried layer (16 bits, big-endian)
      // followed by the range and snap bytes (FW_VERSION_HAPTIC_RANGE); a host
      // reading only 2 bytes never sees them.
      uint16_t config = layer_haptic_configs[queried_layer];
      Wire.write((config >> 8) & 0xFF);  // High byte
      Wire.write(config & 0xFF);          // Low byte
      Wire.write(layer_haptic_start[queried_layer]);
      Wire.write(layer_haptic_end[queried_layer]);
      Wire.write(layer_haptic_snap[queried_layer]);
  } else if (r == REG_FW_VERSION) {
      // Application firmware version (16 bits, big-endian)
      Wire.write((FW_VERSION >> 8) & 0xFF);  // High byte
      Wire.write(FW_VERSION & 0xFF);         // Low byte
  }
}

// I2C receive handler - called when master sends data
// IMPORTANT: This runs in ISR context - only set flags/copy data, no state changes!
void onI2cReceive(int howMany) {
  if (howMany == 0) return;

  // First byte is always the register address
  current_register = Wire.read();

  switch (current_register) {
    case REG_CAL_TOUCH:
      pending_calibrate_touch = true;
      break;
    case REG_CLEAR_ERROR:
      // Set flag for main loop to process
      i2c_clear_error_request = true;
      break;
    case REG_SELF_CAL:
      // Set flag for main loop to process
      i2c_self_cal_request = true;
      break;
    case REG_ACTIVE_LAYER:
      if (howMany == 2) {  // register + 1 byte layer index
        uint8_t new_layer = Wire.read() & 0x07;  // Clamp to 0-7
        i2c_layer_change_request = new_layer;
      }
      break;
    case REG_LAYER_TARGET:
      if (howMany == 2) {
        // Read setup: register + layer index
        queried_layer = Wire.read() & 0x07;
      } else if (howMany == 3 || howMany == 4) {
        // Write: register + layer + target position [+ optional speed].
        // The 3-byte form is the original protocol and leaves the layer's
        // existing speed alone, so old controllers are unaffected.
        i2c_layer_target_write.layer = Wire.read() & 0x07;
        i2c_layer_target_write.target = Wire.read();
        i2c_layer_target_write.has_speed = (howMany == 4);
        i2c_layer_target_write.speed = (howMany == 4) ? Wire.read() : LAYER_SPEED_FULL;
        i2c_layer_target_write.valid = true;
      }
      break;
    case REG_LAYER_HAPTIC_CONFIG:
      if (howMany == 2) {
        // Read setup: register + layer index
        queried_layer = Wire.read() & 0x07;
      } else if (howMany == 4 || howMany == 7) {
        // Write: register + layer + 2 bytes config (big-endian)
        // [+ range start, range end, snap]. The 4-byte form resets those to
        // their defaults - see HAPTIC_RANGE_* in i2c_data.h.
        // Copy data to volatile struct for main loop to process
        i2c_layer_haptic_write.layer = Wire.read() & 0x07;
        i2c_layer_haptic_write.config = ((uint16_t)Wire.read() << 8) | Wire.read();
        uint8_t start = HAPTIC_RANGE_START_DEFAULT;
        uint8_t end = HAPTIC_RANGE_END_DEFAULT;
        uint8_t snap = HAPTIC_SNAP_CENTER;
        if (howMany == 7) {
          start = Wire.read();
          end = Wire.read();
          snap = Wire.read();
        }
        i2c_layer_haptic_write.start = start;
        i2c_layer_haptic_write.end = end;
        i2c_layer_haptic_write.snap = snap;
        i2c_layer_haptic_write.valid = true;
      }
      break;
    case REG_ENTER_BOOTLOADER:
      // Reboot into the I2C bootloader, but only if the exact magic payload is
      // present (register + 4 big-endian magic bytes). Only set a flag here; the
      // token write + software reset happen in the main loop (see §8/§9 of
      // ABOUT_I2C_BOOTLOADER.md) -- never touch NVM/reset from ISR context.
      if (howMany == 5) {
        uint32_t magic = ((uint32_t)Wire.read() << 24) |
                         ((uint32_t)Wire.read() << 16) |
                         ((uint32_t)Wire.read() << 8) |
                         ((uint32_t)Wire.read());
        if (magic == ENTER_BOOTLOADER_MAGIC) {
          i2c_enter_bootloader_request = true;
        }
      } else {
        while (Wire.available()) Wire.read();
      }
      break;
#if DEBUG_DRIVE
    case REG_DEBUG_GAINS:
      if (howMany == 4) {
        i2c_debug_gain_index = Wire.read();
        i2c_debug_gain_value = (int16_t)(((uint16_t)Wire.read() << 8) | Wire.read());
        i2c_debug_gain_valid = true;
      }
      break;
    case REG_DEBUG_DRIVE:
      if (howMany == 3) {
        i2c_debug_drive_flags = Wire.read();
        i2c_debug_drive_duty = Wire.read();
        i2c_debug_drive_valid = true;
      }
      break;
#endif
    case REG_VERSION:
    case REG_FW_VERSION:
    case REG_STATE:
    case REG_UPTIME:
    case REG_TOUCH_RAW:
    case REG_SERIAL:
    case REG_TOUCH_DELTA:
    case REG_TOUCH_REF:
    case REG_TOUCH_RECAL:
      // Read-only registers, ignore writes
      // Discard any excess data
      while (Wire.available()) Wire.read();
      break;

    default:
      // Unknown register, discard data
      // Discard any excess data
      while (Wire.available()) Wire.read();
      break;
  }

}

// Checksum over everything in the record except the checksum itself.
uint16_t calibration_checksum(const CalibrationData &cal) {
  uint16_t sum = cal.magic + cal.calib_min + cal.calib_max + cal.motor.valid;
  for (uint8_t i = 0; i < 2; i++) {
    sum += cal.motor.bd[i] + cal.motor.k[i] + cal.motor.vjump[i];
  }
  return sum;
}

// Save calibration data to EEPROM
void saveCalibration() {
  CalibrationData cal;
  cal.magic = EEPROM_CALIBRATION_MAGIC;
  cal.calib_min = input_calib_min;
  cal.calib_max = input_calib_max;
  cal.motor = motor_cal;
  cal.checksum = calibration_checksum(cal);

  EEPROM.put(EEPROM_CALIBRATION_ADDR, cal);
}

// Load calibration data from EEPROM
// Returns true if valid calibration was loaded, false otherwise
bool loadCalibration() {
  CalibrationData cal;
  EEPROM.get(EEPROM_CALIBRATION_ADDR, cal);

  // Validate magic number
  if (cal.magic != EEPROM_CALIBRATION_MAGIC) {
    return false;
  }

  // Validate checksum
  if (cal.checksum != calibration_checksum(cal)) {
    return false;
  }

  // Validate calibration values are reasonable
  if (cal.calib_min >= cal.calib_max) {
    return false;
  }

  if (cal.calib_max - cal.calib_min < 900) {
    // Span is too small, likely invalid
    return false;
  }

  // Load calibration values
  input_calib_min = cal.calib_min;
  input_calib_max = cal.calib_max;
  motor_cal = cal.motor;

  return true;
}

void setup_i2c() {
  // Straight to the port. The three address jumpers are PC0-PC2, read once at
  // boot, and going through pinMode()/digitalRead() for them links both
  // functions (~120 bytes) for no benefit.
  PORTC.PIN0CTRL |= PORT_PULLUPEN_bm;
  PORTC.PIN1CTRL |= PORT_PULLUPEN_bm;
  PORTC.PIN2CTRL |= PORT_PULLUPEN_bm;
  _delay_us(10);  // let the pullups settle before sampling

  // A fitted jumper pulls its pin low, so the bits are inverted. Note the
  // address pins run the opposite way round from the port bits: PIN_ADDR_0 is
  // PC2 and PIN_ADDR_2 is PC0, so the three bits are reversed, not copied.
  uint8_t fitted = (~VPORTC.IN) & 0x07;  // bit n set = jumper on PCn
  uint8_t address = I2C_BASE_ADDRESS +
    ((fitted & (1 << 0)) << 2) +  // PC0 -> A2
    ((fitted & (1 << 1))) +       // PC1 -> A1
    ((fitted & (1 << 2)) >> 2);   // PC2 -> A0

  // Initialize I2C as slave
  Wire.begin(address);
  Wire.onRequest(onI2cRequest);
  Wire.onReceive(onI2cReceive);
}

void increment_position_nonce() {
  uint8_t position_nonce = (state & STATE_POSITION_NONCE_bm) >> STATE_POSITION_NONCE_bp;
  position_nonce++;
  position_nonce &= ((1 << STATE_POSITION_NONCE_bs) - 1);
  state &= ~STATE_POSITION_NONCE_bm;
  state |= ((uint32_t)position_nonce << STATE_POSITION_NONCE_bp);// & STATE_POSITION_NONCE_bm;
}

void increment_double_tap_nonce() {
  double_tap_nonce++;
  double_tap_nonce &= ((1 << STATE_DOUBLE_TAP_NONCE_bs) - 1);
  state &= ~STATE_DOUBLE_TAP_NONCE_bm;
  state |= ((uint32_t)double_tap_nonce << STATE_DOUBLE_TAP_NONCE_bp);// & STATE_DOUBLE_TAP_NONCE_bm;
}

void reset_tap_detection() {
  tap_state = TAP_NONE;
}

// How far the carriage has moved since the tap started. Raw ADC deliberately,
// not input_ewma: the filter's lag is comparable to the tap timings being
// judged here, so a filtered value would report movement that already ended.
uint16_t tap_position_delta() {
  uint16_t current_adc = ADC1.RES;
  return (current_adc > tap_position_start) ? (current_adc - tap_position_start)
                                            : (tap_position_start - current_adc);
}

// Drive cap for a 3-bit haptic strength (0-7), in slow-decay duty. Strength 0
// still sits well above breakaway, so the weakest setting can always return
// the carriage to its detent.
int16_t get_strength_max_pwm(uint8_t strength) {
  return HAPTIC_MIN_PWM + (strength * (MOVE_MAX_DUTY - HAPTIC_MIN_PWM)) / 7;
}

// A 0-255 position (LAYER_TARGET, haptic range) in ADC counts across the
// calibrated span. Out of line on purpose: it is a 32-bit multiply and divide,
// and inlined at each of its call sites it costs flash the app doesn't have.
__attribute__((noinline)) uint16_t position_to_adc(uint8_t pos) {
  return BOUNDED_LERP_UINT16(pos, 0, 255, input_calib_min, input_calib_max);
}

// The detent the haptics pull toward, in ADC units.
// detent_count: number of detents (1-10), spaced evenly from lo to hi inclusive
// lo, hi: the active layer's haptic range in ADC units (lo < hi)
// snap: where between two detents the pull flips upward, in 1/256ths of the
//       gap from the lower one (HAPTIC_SNAP_CENTER = nearest detent)
// current_position: current fader position in ADC units
uint16_t get_detent_position(uint8_t detent_count, uint16_t lo, uint16_t hi,
                             uint8_t snap, uint16_t current_position) {
  uint16_t range = hi - lo;
  // A single detent sits mid-range. A zero range can't happen from a validated
  // config on a calibrated fader, but would divide by zero below.
  if (detent_count == 1 || range == 0) {
    return lo + range / 2;
  }

  // Below the range is reachable - the range may sit well inside the travel,
  // and self-calibration leaves a buffer inside the physical ends anyway - and
  // the unsigned arithmetic below would wrap a negative offset into a huge
  // index, clamping to the TOP detent and yanking the fader the wrong way at
  // full haptic strength. Clamping to 0 pulls it to the bottom detent instead,
  // so outside the range the end detents act as soft end stops.
  int16_t offset = current_position - lo;
  if (offset < 0) offset = 0;

  // detent_index = floor(offset * (detent_count - 1) / range + (256 - snap) / 256)
  // i.e. the index of the detent below, plus one once the fader is more than
  // snap/256 of the way to the next. snap = 128 is round-to-nearest. Scaled by
  // 256 to stay in integers: offset <= 1023 and detent_count <= 10, so the
  // numerator stays under 2.4M.
  uint8_t detent_index = ((uint32_t)offset * (detent_count - 1) * 256 + (uint32_t)range * (256 - snap)) /
                         ((uint32_t)range * 256);

  // Clamp to valid range [0, detent_count-1] (above the range)
  if (detent_index >= detent_count) {
    detent_index = detent_count - 1;
  }

  // Calculate position of that detent
  return lo + ((uint32_t)detent_index * range) / (detent_count - 1);
}

// ============================================================================
// Layer Management Functions (Protocol v5+)
// ============================================================================

// Request layer change - may be deferred based on current mode
void request_layer_change(uint8_t new_layer) {
  if (new_layer > 7) return;  // Invalid layer
  if (new_layer == active_layer) return;  // Already on this layer

  Mode mode = get_mode();
  if (mode == MODE_ERROR) {
    return;  // Ignore - no deferral
  }

  pending_layer_change = new_layer;  // Defer until appropriate to apply
}

// Enter (or restart) a remote move toward the current target_adc. Every caller
// needs the same three timestamps reset together - a half-reset move either
// times out early or never does.
void begin_remote_move() {
  uint32_t now = millis();
  // The take-up ceiling exists for belt slack on a direction reversal, so it is
  // re-armed when the commanded direction flips - not on every retarget, which
  // would otherwise pin a host that streams position updates at the take-up duty
  // forever.
  int8_t dir = (target_adc > input_ewma) ? 1 : -1;
  if (get_mode() != MODE_REMOTE_MOVEMENT_IN_PROGRESS || dir != move_direction) {
    drive_ceiling = move_takeup_duty;
  }
  move_direction = dir;
  remote_movement_start = now;
  remote_movement_start_position = input_ewma;
  remote_movement_steady_start = now;
  set_mode(MODE_REMOTE_MOVEMENT_IN_PROGRESS);
}

// Apply layer change and start movement to new layer's restore position
void apply_layer_change(uint8_t new_layer) {
  // Start movement to new layer's restore position
  target_adc = position_to_adc(layer_restore_positions[new_layer]);
  apply_move_speed(layer_speeds[new_layer]);
  begin_remote_move();

  // Load new layer's haptic config
  haptic_config = layer_haptic_configs[new_layer];

  pending_layer_change = 0xFF;
  active_layer = new_layer;
}

// Write target position to a specific layer
void write_layer_target(uint8_t layer, uint8_t target) {
  if (layer > 7) return;

  if (layer == active_layer) {
    // Starting a move and retargeting one already under way are the same
    // thing. Anything else - the user has control, an error is latched, a
    // calibration is running - leaves the fader alone.
    Mode mode = get_mode();
    if (mode == MODE_INPUT_IDLE || mode == MODE_REMOTE_MOVEMENT_IN_PROGRESS) {
      layer_restore_positions[layer] = target;
      target_adc = position_to_adc(target);
      apply_move_speed(layer_speeds[layer]);
      begin_remote_move();
    }
  } else {
    // Non-active layer - just update restore position
    layer_restore_positions[layer] = target;
  }
}

// Write haptic configuration to a specific layer (16-bit format, plus the
// range and snap bytes - defaults when the host sent the 4-byte form)
void write_layer_haptic_config(uint8_t layer, uint16_t config, uint8_t start, uint8_t end, uint8_t snap) {
  if (layer > 7) return;
  // start >= end has no span to work over, and snap 0 would flip every gap
  // toward its upper detent the moment the fader left the lower one.
  if (start >= end || snap == 0) return;

  // Validate haptic configuration
  HapticMode haptic_mode = static_cast<HapticMode>((config & HAPTIC_MODE_bm) >> HAPTIC_MODE_bp);
  if (haptic_mode == HAPTIC_DETENTS) {
    uint8_t detent_count = (config & HAPTIC_DETENT_COUNT_bm) >> HAPTIC_DETENT_COUNT_bp;
    if (detent_count < 1 || detent_count > 10) {
      return;  // Invalid config - reject
    }
  }

  // Store config for layer
  layer_haptic_configs[layer] = config;
  layer_haptic_start[layer] = start;
  layer_haptic_end[layer] = end;
  layer_haptic_snap[layer] = snap;

  // If active layer, apply immediately (even during MODE_INPUT_ACTIVE)
  if (layer == active_layer) {
    haptic_config = config;
  }
}

// Fold every completed free-running ADC1 conversion into the position filter.
// Draining on the RESRDY flag rather than sampling RES whenever the main loop
// happens to come around means the filter runs at the ADC's own constant rate
// and never re-uses or tears a result.
uint16_t adc_last_raw = 0;
void adc_drain() {
  while (ADC1.INTFLAGS & ADC_RESRDY_bm) {
    uint16_t adc_val = ADC1.RES;  // reading RES clears RESRDY
    adc_last_raw = adc_val;
    // 2x accumulation, so halve to get ADC counts
    input_ewma = adc_val * ALPHA / 2 + input_ewma * (1 - ALPHA);
  }
}

// Translate a layer's unitless speed byte into the velocity limit used by the
// control law. LAYER_SPEED_FULL means no limit; below that the byte maps
// linearly in VELOCITY (not in move time) across the validated window, so the
// host-facing scale is a speed dial and equal steps feel like equal changes.
// The window is expressed as full-travel times, so the endpoints are stated in
// the same terms the measurements were taken in; the calibrated span converts
// each to a velocity.
void apply_move_speed(uint8_t speed) {
  if (speed >= LAYER_SPEED_FULL) {
    move_max_velocity = MOVE_VEL_UNLIMITED;
    return;
  }
  // Integer throughout: the result is an ADC-counts/sec limit that the plant
  // only honours to within ~15% anyway, so sub-count precision here would buy
  // nothing and float on this part is not free.
  uint16_t span = input_calib_max - input_calib_min;
  uint16_t slowest = ((uint32_t)span * 1000) / MOVE_SPEED_SLOWEST_MS;
  // The fast endpoint divides 1000 exactly, so it stays in 16-bit arithmetic
  // (span is at most 1023, so span * 4 cannot overflow). The static_asserts
  // keep that true if the endpoint is ever re-measured and changed.
  static_assert(1000 % MOVE_SPEED_FASTEST_MS == 0,
                "MOVE_SPEED_FASTEST_MS must divide 1000 exactly, or use 32-bit math here");
  static_assert(1023UL * (1000 / MOVE_SPEED_FASTEST_MS) <= 65535UL, "span scaling overflows");
  uint16_t fastest = span * (1000 / MOVE_SPEED_FASTEST_MS);
  uint16_t adc_per_sec =
      slowest + (uint16_t)(((uint32_t)(fastest - slowest) * speed) / (LAYER_SPEED_FULL - 1));
  // No floor here: the control law re-applies move_vel_min every tick, which is
  // the authoritative clamp and can't go stale if calibration moves it.
  move_max_velocity = adc_per_sec;
}

// Cascade control law, shared by remote moves and haptics: the position loop
// turns error into a velocity reference, the velocity loop delivers it via
// feedforward (plant inverted) plus feedback. Returns signed slow-decay duty,
// unclamped; the caller owns the deadband and the drive ceiling. See "The
// control law" in ABOUT_MOTOR_CONTROL.md for the derivation.
static float control_law(float error, float max_velocity) {
  float sign = (error > 0) ? 1.0f : -1.0f;
  float mag = move_vref_slope * error * sign;   // |v_ref|
  if (max_velocity > MOVE_VEL_UNLIMITED && mag > max_velocity) mag = max_velocity;
  // Never ask for less than the mechanism can actually sustain: below the
  // Stribeck floor it stick-slips rather than moving, and holding the
  // reference here is also what keeps the feedforward clear of breakaway when
  // the error is small.
  if (mag < move_vel_min) mag = move_vel_min;

  uint8_t d = (error > 0) ? MOTORCAL_RISING : MOTORCAL_FALLING;
  return sign * (move_bd[d] + mag * move_inv_k[d]) + move_kv * (sign * mag - velocity_ewma);
}

// Haptic restoring force toward `target`, capped at `limit` duty. Because the
// control law asks for less speed the closer the carriage gets, a released
// fader decelerates into the detent instead of overshooting it; the user
// holding it just feels the pull saturate at the cap. Coasts in the deadband so
// the fader is free at rest.
static void haptic_pull(float target, int16_t limit) {
  float error = target - input_ewma;
  int16_t drive = 0;
  if (error > move_deadband || error < -move_deadband) {
    drive = (int16_t)control_law(error, MOVE_VEL_UNLIMITED);
    if (drive > limit) drive = limit;
    if (drive < -limit) drive = -limit;
  }
  motor_set(drive, true, MOTOR_IDLE_COAST);
}

void motor_update() {
  uint32_t now = millis();

  uint16_t adc_val = adc_last_raw;

  // Velocity for the damping term: differentiate the filtered position, then
  // smooth with a fixed time constant. Dividing by the measured interval
  // rather than the nominal tick keeps the estimate correct even when a tick
  // lands late, and input_ewma is a float fed by a dithered ADC, so its
  // differences stay meaningful well below one ADC count.
  float dt = control_dt_us * 1e-6f;
  if (dt > 0.0f) {
    float dv = (input_ewma - last_control_ewma) / dt;
    float alpha_v = dt / VELOCITY_TAU_S;
    if (alpha_v > 1.0f) alpha_v = 1.0f;
    velocity_ewma += alpha_v * (dv - velocity_ewma);
  }
  last_control_ewma = input_ewma;

#if DEBUG_DRIVE
  debug_status_velocity = velocity_ewma;
  debug_status_error = target_adc - input_ewma;
  debug_tick_count++;
  if (now - debug_rate_window_start >= 500) {
    debug_status_loop_hz = debug_loop_count * 2;
    debug_status_tick_hz = debug_tick_count * 2;
    debug_loop_count = 0;
    debug_tick_count = 0;
    debug_rate_window_start = now;
  }
#endif

  Mode mode = get_mode();

  // If we didn't get a second tap start in time, reset tap detection
  if (tap_state == TAP_WAITING_FOR_DOUBLE) {
    if (now - tap_timestamp > DOUBLE_TAP_MAX_INTERVAL) {
      reset_tap_detection();
    }
  }

  // Hysteresis window: `position` only follows input_ewma once it leaves the
  // window, so ADC noise at rest can't read as user input.
  int16_t new_position = position;
  if (input_ewma > position_window_upper) {
    position_window_upper = input_ewma;
    position_window_lower = position_window_upper - WINDOW_SIZE;
    new_position = position_window_upper;
  } else if (input_ewma < position_window_lower) {
    position_window_lower = input_ewma;
    position_window_upper = position_window_lower + WINDOW_SIZE;
    new_position = position_window_lower;
  }
  if (new_position != position && mode != MODE_REMOTE_MOVEMENT_IN_PROGRESS) {
    // Movement we didn't command is local input: restart the idle timer, and
    // flag a position-nonce bump for when it settles, so the host can tell a
    // user move from the echo of its own command even when the reported 8-bit
    // position ends up unchanged.
    input_last_change_millis = now;
    pending_report_on_idle = true;
  }
  position = new_position;

#if DEBUG_DRIVE
  if (debug_drive_active) {
    int16_t d = debug_drive_value;
    if (now - debug_drive_last_update > DEBUG_DRIVE_WATCHDOG_MS) {
      // Host stopped refreshing - never leave the motor driven unattended
      debug_drive_active = false;
      d = 0;
    } else if ((d > 0 && input_ewma > input_calib_max - DEBUG_DRIVE_EDGE_MARGIN) ||
               (d < 0 && input_ewma < input_calib_min + DEBUG_DRIVE_EDGE_MARGIN)) {
      // Don't drive into the endstops
      d = 0;
    }
    motor_set(d, debug_drive_slow_decay,
              debug_drive_brake ? MOTOR_IDLE_BRAKE : MOTOR_IDLE_COAST);
  } else
#endif
  switch (mode) {
    case MODE_REMOTE_MOVEMENT_IN_PROGRESS:
      if (now > remote_movement_start + MOVEMENT_TIMEOUT_MILLIS) {
        // Distinguish a real fault (jam, dead motor, unreachable target) from a
        // fader that arrived but kept dithering across the deadband. The latter
        // is a tuning mismatch, not a failure, and reporting it as an error
        // leaves the fader dead until the host clears it.
        float timeout_error = target_adc - input_ewma;
        if (timeout_error < 0) timeout_error = -timeout_error;
        if (timeout_error <= MOVE_TIMEOUT_TOLERANCE) {
          motor_coast();
          input_last_change_millis = now - IDLE_DURATION_THRESHOLD;
          set_mode(Mode::MODE_INPUT_IDLE);
        } else {
          set_mode(Mode::MODE_ERROR);
        }
      } else if ((state & STATE_TOUCH_bm) && now > touch_state_change_millis + TOUCH_OVERRIDE_DURATION_THRESHOLD) {
        set_mode(Mode::MODE_INPUT_ACTIVE);
      } else {
        // Apply pending layer change
        if (pending_layer_change != 0xFF) {
          apply_layer_change(pending_layer_change);
          break;  // Exit switch since state may change
        }
        float error = target_adc - input_ewma;
        if (error > move_deadband || error < -move_deadband) {
          // Ramp in extra drive only while stalled. The feedforward is derived
          // to sit above breakaway, so this should now be rare - it covers
          // measurement error, a cold or stiff unit, and the uncharacterised
          // case.
          float speed = velocity_ewma < 0 ? -velocity_ewma : velocity_ewma;
          if (speed < MOVE_STALL_VELOCITY) {
            stiction_ramp += move_ramp_rate * dt;
            if (stiction_ramp > MOVE_RAMP_MAX) stiction_ramp = MOVE_RAMP_MAX;
          } else if (stiction_ramp > 0) {
            // Shed it quickly once the carriage breaks free, but not in one
            // step: dropping up to MOVE_RAMP_MAX of drive instantly is itself a
            // relay, and around the stall threshold it chatters. A few tens of
            // ms is far shorter than the coast time, so it still cannot
            // contribute to overshoot.
            stiction_ramp -= MOVE_RAMP_DECAY_RATE * dt;
            if (stiction_ramp < 0) stiction_ramp = 0;
          }
          // The shared control law plus stall escape, signed toward the target.
          float u = control_law(error, move_max_velocity) +
                    ((error > 0) ? stiction_ramp : -stiction_ramp);

          // Drive ceiling opens up over time from the take-up value, easing
          // the motor through belt backlash instead of stepping to full duty.
          drive_ceiling += move_takeup_ramp_rate * dt;
          if (drive_ceiling > MOVE_MAX_DUTY) drive_ceiling = MOVE_MAX_DUTY;
          int16_t limit = (int16_t)drive_ceiling + (int16_t)stiction_ramp;
          if (limit > MOVE_MAX_DUTY) limit = MOVE_MAX_DUTY;

          int16_t drive = (int16_t)u;
          if (drive > limit) drive = limit;
          if (drive < -limit) drive = -limit;
          motor_set(drive, true, MOTOR_IDLE_BRAKE);
          remote_movement_steady_start = now;
        } else {
          // On target: hold with the bridge braked until we declare the move
          // finished, so a loose carriage can't drift back out of the window.
          stiction_ramp = 0;
          motor_brake();
          if (now > remote_movement_steady_start + REMOTE_MOVEMENT_STEADY_THRESHOLD) {
            // Re-centre the hysteresis window on where we stopped. A move
            // that ends with the carriage near a window bound would otherwise
            // let ADC noise read as immediate user input.
            if (input_ewma < WINDOW_SIZE / 2) {
              position_window_lower = 0;
              position_window_upper = WINDOW_SIZE;
            } else if (input_ewma > 1023 - WINDOW_SIZE / 2) {
              position_window_upper = 1023;
              position_window_lower = 1023 - WINDOW_SIZE;
            } else {
              position_window_lower = input_ewma - WINDOW_SIZE / 2;
              position_window_upper = position_window_lower + WINDOW_SIZE;
            }
            input_last_change_millis = now - IDLE_DURATION_THRESHOLD;
            set_mode(Mode::MODE_INPUT_IDLE);
          }
        }
      }
      break;
    case MODE_INPUT_ACTIVE:
      // Continuously update active layer's restore position
      {
        uint8_t current_pos = BOUNDED_LERP_UINT16(position, input_calib_min, input_calib_max, 0, 255);
        layer_restore_positions[active_layer] = current_pos;
      }

      if (now > input_last_change_millis + IDLE_DURATION_THRESHOLD && (state & STATE_TOUCH_bm) == 0 && now > touch_state_change_millis + IDLE_DURATION_THRESHOLD) {
        motor_coast();
        if (pending_report_on_idle) {
          pending_report_on_idle = false;
          increment_position_nonce();
        }
        set_mode(Mode::MODE_INPUT_IDLE);
      } else {
        // Haptics - extract current mode from haptic_config
        HapticMode haptic_mode = static_cast<HapticMode>((haptic_config & HAPTIC_MODE_bm) >> HAPTIC_MODE_bp);

        int16_t limit = get_strength_max_pwm((haptic_config & HAPTIC_DETENT_STRENGTH_bm) >> HAPTIC_DETENT_STRENGTH_bp);

        // The layer's haptic range in ADC units. Mapped every tick rather than
        // when the config is written, so it follows a recalibration.
        uint16_t lo = position_to_adc(layer_haptic_start[active_layer]);
        uint16_t hi = position_to_adc(layer_haptic_end[active_layer]);

        if (haptic_mode == HAPTIC_SMOOTH_WITH_MAGNET_ENDS) {
          // Magnetic endpoints - pull toward the range ends when near, or
          // anywhere beyond them
          if (input_ewma < lo + HAPTIC_MAGNET_RANGE) {
            haptic_pull(lo, limit);
          } else if (input_ewma > hi - HAPTIC_MAGNET_RANGE) {
            haptic_pull(hi, limit);
          } else {
            motor_coast();
          }
        } else if (haptic_mode == HAPTIC_DETENTS) {
          uint8_t detent_count = (haptic_config & HAPTIC_DETENT_COUNT_bm) >> HAPTIC_DETENT_COUNT_bp;
          haptic_pull(get_detent_position(detent_count, lo, hi, layer_haptic_snap[active_layer], input_ewma), limit);
        } else {
          // No haptics for NO_HAPTICS mode
          motor_coast();
        }
      }
      break;
    case MODE_INPUT_IDLE:
      motor_coast();

      // Apply pending layer change
      if (pending_layer_change != 0xFF) {
        apply_layer_change(pending_layer_change);
        break;  // Exit switch since state may change
      }

      if (now < input_last_change_millis + IDLE_DURATION_THRESHOLD || ((state & STATE_TOUCH_bm) != 0 && now > touch_state_change_millis + TOUCH_OVERRIDE_DURATION_THRESHOLD)) {
        set_mode(Mode::MODE_INPUT_ACTIVE);
      }
      break;
    case MODE_ERROR:
      motor_coast();
      break;
    case MODE_SELF_CALIBRATION:
      switch (motorcal_tick(now, adc_val)) {
        case MOTORCAL_RUNNING:
          break;
        case MOTORCAL_BAD_SPAN:
          // No plausible travel between the endpoints - a disconnected motor or
          // pot, not something a retry fixes.
          set_mode(Mode::MODE_ERROR);
          break;
        case MOTORCAL_DONE:
          // Endpoints and motor characterisation are persisted together, then
          // the carriage goes back to where the layer wanted it - re-lerped,
          // since target_adc came from the bounds we have just replaced.
          saveCalibration();
          target_adc = position_to_adc(layer_restore_positions[active_layer]);
          begin_remote_move();
          break;
      }
      break;
  }

  // TODO: lerp bounds...
  uint8_t pos = BOUNDED_LERP_UINT16(position, input_calib_min, input_calib_max, 0, 255);
  state &= ~STATE_POSITION_bm;
  state |= pos << STATE_POSITION_bp;

  state &= ~(uint32_t)STATE_RAW_ADC_bm;
  state |= ((uint32_t)adc_val << STATE_RAW_ADC_bp) & (uint32_t)STATE_RAW_ADC_bm;

  // Pack active layer into state (bits 4-6, replacing haptic_config_nonce in v5)
  state &= ~STATE_ACTIVE_LAYER_bm;
  state |= ((uint32_t)active_layer << STATE_ACTIVE_LAYER_bp) & STATE_ACTIVE_LAYER_bm;

#if SERIAL_ENABLED
  static uint32_t last_print;
  if (now - last_print > 200) {
    last_print = now;
    Serial.println("");
    Serial.println(delta, DEC);
    Serial.println(get_position(), DEC);
  }
#endif
}

void setup_touch() {
  ptc_add_selfcap_node(&touch_sensor, PIN_TO_PTC(PIN_TOUCH), 0);
  ptc_node_set_thresholds(&touch_sensor, 200, 50);
  ptc_node_set_gain(&touch_sensor, ADC_SAMPNUM_ACC1_gc, ADC_SAMPNUM_ACC1_gc);

  ptc_lib_sm_set_t* settings = ptc_get_sm_settings();
  settings->drift_down_nom = 50;
  settings->drift_up_nom = 50;
  settings->force_recal_delta = 200; // Increase drift recalibration delta?
  settings->touched_max_nom = 255; // Disable automatic recalibration on very long touch
  settings->touched_detect_nom = 2;
  settings->untouched_detect_nom = 2;
}

void setup() {
#if SERIAL_ENABLED
  Serial.swap(1); // RX/TX on alternate pins
  Serial.begin(115200);
  Serial.println("Hello world!");
#endif

  // Load calibration from EEPROM if available; defaults stand if there is none.
  bool have_calibration = loadCalibration();
  // Unconditional, and after the load either way: the derived gains have no
  // compile-time initialiser, so a unit with no stored calibration still has to
  // run the derivation to pick up the default plant model.
  apply_motor_calibration();
#if SERIAL_ENABLED
  if (have_calibration) {
    Serial.print("Loaded calibration from EEPROM: min=");
    Serial.print(input_calib_min);
    Serial.print(", max=");
    Serial.println(input_calib_max);
  } else {
    Serial.println("No valid calibration found, using defaults");
  }
#else
  (void)have_calibration;
#endif

  // Initialize all layers with default configuration (Protocol v5+)
  for (uint8_t i = 0; i < 8; i++) {
    layer_haptic_configs[i] = 0;  // Default: HAPTIC_NO_HAPTICS (smooth mode), all bits 0
    layer_haptic_start[i] = HAPTIC_RANGE_START_DEFAULT;
    layer_haptic_end[i] = HAPTIC_RANGE_END_DEFAULT;
    layer_haptic_snap[i] = HAPTIC_SNAP_CENTER;
    layer_restore_positions[i] = 128;  // Default: midpoint
    layer_speeds[i] = LAYER_SPEED_FULL;
  }
  active_layer = 0;
  pending_layer_change = 0xFF;  // No pending change
  queried_layer = 0;

  // Load active layer's haptic config into global haptic_config
  haptic_config = layer_haptic_configs[0];

  setup_i2c();

  // Direct port setup, for the same reason as the address pins above.
  // PB2 LED, PB3 nSLEEP out; PA4/PA5 motor out; PA6 fader in.
  VPORTB.DIR |= LED_bm | MOTOR_nSLEEP_bm;
  VPORTA.DIR |= MOTOR_A_bm | MOTOR_B_bm;
  VPORTA.DIR &= ~(1 << 6);

  // Set up TCA0 for high-frequency PWM
  setup_tca0();
  
  // Direct to the port, as in loop(): these two calls are the only reason
  // digitalWrite() would be linked in at all, and it costs 160 bytes.
  VPORTB.OUT |= MOTOR_nSLEEP_bm | LED_bm;

  // Init ADC1 for free-running motor fader input.
  // Using ADC1 with raw setup rather than megaTinyCore's analogRead helpers since
  // we need to leave ADC0 free for the PTC touch library.
  init_ADC1();
  ADC1.MUXPOS=0x02; //reads from PA6, ADC1 channel 2
  ADC1.CTRLB = ADC_SAMPNUM_ACC2_gc; // Accumulate 2 readings
  ADC1.CTRLA=ADC_ENABLE_bm|ADC_FREERUN_bm; //start in freerun
  ADC1.COMMAND=ADC_STCONV_bm; //start first conversion!

  // Prime the position filter from a real conversion, so the first control
  // tick doesn't see a huge phantom velocity as the filter slews up from zero.
  while (!(ADC1.INTFLAGS & ADC_RESRDY_bm)) { }
  adc_last_raw = ADC1.RES;
  input_ewma = adc_last_raw / 2.0f;
  last_control_ewma = input_ewma;
  last_control_tick_us = micros();
  last_control_exec_us = last_control_tick_us;

  setup_touch();
  pending_calibrate_touch = true;
}

// Reboot into the I2C bootloader. Stops the motor, writes the entry token to
// the fixed .noinit RAM location the bootloader reads, and issues a software
// reset. Must run outside ISR context. Never returns.
void enter_bootloader_now() {
  cli();
  // Stop the motor so it doesn't keep driving across the reset.
  TCA0.SPLIT.HCMP1 = 0;
  TCA0.SPLIT.HCMP2 = 0;
  digitalWrite(PIN_MOTOR_A, LOW);
  digitalWrite(PIN_MOTOR_B, LOW);

  BL_ENTRY_TOKEN = BL_ENTRY_TOKEN_MAGIC;
  _PROTECTED_WRITE(RSTCTRL.SWRR, RSTCTRL_SWRE_bm);  // software reset (CCP IOREG protected)
  for (;;) {}  // wait for the reset to take effect
}

// Process I2C requests that were queued by ISR callbacks
// This must be called from main loop (non-ISR context) before motor_update()
void process_i2c_requests() {
  // Local copies of all i2c requests
  bool clear_error = false;
  bool self_cal = false;
  bool enter_bootloader = false;
  uint8_t layer_change = 0xFF;
  bool has_layer_target = false;
  uint8_t layer_target_layer = 0;
  uint8_t layer_target_target = 0;
  uint8_t layer_target_speed = LAYER_SPEED_FULL;
  bool layer_target_has_speed = false;
  bool has_layer_haptic = false;
  uint8_t layer_haptic_layer = 0;
  uint16_t layer_haptic_config = 0;
  uint8_t layer_haptic_start_in = 0;
  uint8_t layer_haptic_end_in = 0;
  uint8_t layer_haptic_snap_in = 0;
#if DEBUG_DRIVE
  bool has_debug_gain = false;
  uint8_t debug_gain_index = 0;
  int16_t debug_gain_value = 0;
  bool has_debug_drive = false;
  uint8_t debug_drive_flags = 0;
  uint8_t debug_drive_duty = 0;
#endif

  // Atomically copy all i2c requests in a single critical section
  noInterrupts();

  clear_error = i2c_clear_error_request;
  i2c_clear_error_request = false;

  self_cal = i2c_self_cal_request;
  i2c_self_cal_request = false;

  enter_bootloader = i2c_enter_bootloader_request;
  i2c_enter_bootloader_request = false;

  layer_change = i2c_layer_change_request;
  i2c_layer_change_request = 0xFF;

  if (i2c_layer_target_write.valid) {
    has_layer_target = true;
    layer_target_layer = i2c_layer_target_write.layer;
    layer_target_target = i2c_layer_target_write.target;
    layer_target_speed = i2c_layer_target_write.speed;
    layer_target_has_speed = i2c_layer_target_write.has_speed;
    i2c_layer_target_write.valid = false;
  }

#if DEBUG_DRIVE
  if (i2c_debug_gain_valid) {
    has_debug_gain = true;
    debug_gain_index = i2c_debug_gain_index;
    debug_gain_value = i2c_debug_gain_value;
    i2c_debug_gain_valid = false;
  }
  if (i2c_debug_drive_valid) {
    has_debug_drive = true;
    debug_drive_flags = i2c_debug_drive_flags;
    debug_drive_duty = i2c_debug_drive_duty;
    i2c_debug_drive_valid = false;
  }
#endif

  if (i2c_layer_haptic_write.valid) {
    has_layer_haptic = true;
    layer_haptic_layer = i2c_layer_haptic_write.layer;
    layer_haptic_config = i2c_layer_haptic_write.config;
    layer_haptic_start_in = i2c_layer_haptic_write.start;
    layer_haptic_end_in = i2c_layer_haptic_write.end;
    layer_haptic_snap_in = i2c_layer_haptic_write.snap;
    i2c_layer_haptic_write.valid = false;
  }

  interrupts();

  // Process all requests outside critical section

  if (enter_bootloader) {
    // Stash the entry token in .noinit RAM and trigger a software reset. The
    // bootloader (which owns the reset vector) sees the software-reset flag plus
    // the token and stays resident. This call never returns.
    enter_bootloader_now();
  }

  if (clear_error) {
    if (get_mode() == MODE_ERROR) {
      set_mode(MODE_INPUT_IDLE);
    }
  }

  if (self_cal) {
    if (get_mode() != MODE_ERROR) {
      motorcal_begin(millis());
      set_mode(MODE_SELF_CALIBRATION);
    }
  }

  if (has_layer_target) {
    if (layer_target_has_speed) {
      layer_speeds[layer_target_layer & 0x07] = layer_target_speed;
    }
    write_layer_target(layer_target_layer, layer_target_target);
  }

  if (layer_change != 0xFF) {
    request_layer_change(layer_change);
  }

  if (has_layer_haptic) {
    write_layer_haptic_config(layer_haptic_layer, layer_haptic_config,
                              layer_haptic_start_in, layer_haptic_end_in, layer_haptic_snap_in);
  }

#if DEBUG_DRIVE
  if (has_debug_gain) {
    switch (debug_gain_index) {
      case DEBUG_GAIN_VREF_SLOPE: move_vref_slope = debug_gain_value / 1000.0f; break;
      case DEBUG_GAIN_KV:         move_kv = debug_gain_value / 1000.0f; break;
      case DEBUG_GAIN_BD_RISING:  move_bd[MOTORCAL_RISING] = debug_gain_value; break;
      case DEBUG_GAIN_BD_FALLING: move_bd[MOTORCAL_FALLING] = debug_gain_value; break;
      case DEBUG_GAIN_K:
        move_inv_k[0] = move_inv_k[1] = 1.0f / (float)(debug_gain_value ? debug_gain_value : 1);
        break;
      case DEBUG_GAIN_VEL_MIN:    move_vel_min = debug_gain_value; break;
      case DEBUG_GAIN_DEADBAND:   move_deadband = debug_gain_value / 1000.0f; break;
      case DEBUG_GAIN_RAMP_RATE:  move_ramp_rate = debug_gain_value; break;
      case DEBUG_GAIN_TAKEUP:     move_takeup_duty = debug_gain_value; break;
      case DEBUG_GAIN_TAKEUP_RAMP: move_takeup_ramp_rate = debug_gain_value; break;
      // Override the calibration bounds (RAM only, not persisted) so a
      // miscalibrated fader - one whose stored range exceeds its physical
      // travel - can be reproduced on a good unit.
      case DEBUG_GAIN_CALIB_MIN:  input_calib_min = debug_gain_value; break;
      case DEBUG_GAIN_CALIB_MAX:  input_calib_max = debug_gain_value; break;
      case DEBUG_GAIN_TICK_US:
        if (debug_gain_value >= 100 && debug_gain_value <= 5000) {
          control_tick_period_us = debug_gain_value;
        }
        break;
    }
  }

  if (has_debug_drive) {
    if (debug_drive_flags == DEBUG_DRIVE_FLAGS_EXIT) {
      debug_drive_active = false;
      debug_drive_value = 0;
      motor_coast();
      // Hand both pins back to the timer, since the closed-loop paths drive
      // HCMPn directly and assume both compare outputs stay enabled.
      TCA0.SPLIT.CTRLB = (TCA_SPLIT_HCMP1EN_bm | TCA_SPLIT_HCMP2EN_bm);
      set_mode(MODE_INPUT_IDLE);
    } else {
      uint8_t dir = debug_drive_flags & DEBUG_DRIVE_DIR_bm;
      debug_drive_slow_decay = (debug_drive_flags & DEBUG_DRIVE_SLOW_DECAY_bm) != 0;
      debug_drive_value = (dir == DEBUG_DRIVE_DIR_A) ? (int16_t)debug_drive_duty
                        : (dir == DEBUG_DRIVE_DIR_B) ? -(int16_t)debug_drive_duty
                        : 0;
      debug_drive_brake = (dir == DEBUG_DRIVE_DIR_BRAKE);
      // PWM prescaler select, so fast/slow decay can be compared at each carrier
      uint8_t clk = (debug_drive_flags & DEBUG_DRIVE_CLK_bm) >> DEBUG_DRIVE_CLK_bp;
      uint8_t clksel = (clk == 0) ? TCA_SPLIT_CLKSEL_DIV4_gc
                     : (clk == 1) ? TCA_SPLIT_CLKSEL_DIV256_gc
                     : (clk == 2) ? TCA_SPLIT_CLKSEL_DIV2_gc
                                  : TCA_SPLIT_CLKSEL_DIV8_gc;
      TCA0.SPLIT.CTRLA = TCA_SPLIT_ENABLE_bm | clksel;
      debug_drive_active = true;
      debug_drive_last_update = millis();
    }
  }
#endif
}

void loop() {
  // Process any I2C requests that were queued by ISR callbacks
  process_i2c_requests();

  if (pending_calibrate_touch) {
    pending_calibrate_touch = false;
    motor_coast();
    delay(10);
    ptc_node_request_recal(&touch_sensor);
    // for (uint8_t i = 0; i < 4; i++) {
    //   digitalWrite(PIN_LED, HIGH);
    //   delay(100);
    //   digitalWrite(PIN_LED, LOW);
    //   delay(100);
    // }
  }
  // Keep the position filter fed from the free-running ADC on every pass, but
  // run the control law on a fixed tick so gains and filter constants have
  // real units instead of being per-loop-iteration.
  adc_drain();
#if DEBUG_DRIVE
  debug_loop_count++;
#endif

  uint32_t now_us = micros();
  if (now_us - last_control_tick_us >= control_tick_period_us) {
    // dt must be the interval since the previous *execution*, not since the
    // scheduled tick time: when the loop can't keep up, the schedule falls
    // behind real time and using it would skew the velocity estimate.
    control_dt_us = now_us - last_control_exec_us;
    last_control_exec_us = now_us;
    last_control_tick_us += control_tick_period_us;
    // If we fell far behind (e.g. a long blocking call), resynchronise rather
    // than running a burst of catch-up ticks.
    if (now_us - last_control_tick_us >= (uint32_t)control_tick_period_us * 4) {
      last_control_tick_us = now_us;
    }
    motor_update();

    // Copy state to i2c_outgoing_state atomically for ISR reads
    noInterrupts();
    i2c_outgoing_state = state;
    interrupts();
  }

  ptc_process(millis());

  // Straight to the port: digitalWrite() is ~180 bytes of pin lookup for a
  // heartbeat LED on a part with no flash to spare.
  if ((motor_drive_value != 0) ||
      (millis() % DEBUG_LED_BLINK_PERIOD_MS < DEBUG_LED_BLINK_PERIOD_MS / 4)) {
    VPORTB.OUT |= LED_bm;
  } else {
    VPORTB.OUT &= ~LED_bm;
  }

}

// callback that is called by ptc_process at different points to ease user interaction
void ptc_event_callback(const ptc_cb_event_t eventType, cap_sensor_t* node) {
  if (PTC_CB_EVENT_TOUCH_DETECT == eventType) {
    // MySerial.print("node touched:");
    // MySerial.println(ptc_get_node_id(node));

    // touch = true;
    touch_state_change_millis = millis();
    state |= STATE_TOUCH_bm;

    // Tap detection
    if (tap_state == TAP_NONE) {
      // First tap touch detected
      tap_timestamp = millis();
      tap_position_start = ADC1.RES;  // Store raw ADC value (no EWMA latency)
      tap_state = TAP_FIRST_PRESSED;
    } else if (tap_state == TAP_WAITING_FOR_DOUBLE) {
      uint32_t now = millis();
      if (now - tap_timestamp <= DOUBLE_TAP_MAX_INTERVAL &&
          tap_position_delta() <= TAP_MAX_MOVEMENT) {
        tap_timestamp = now;
        tap_state = TAP_SECOND_PRESSED;
      } else {
        // Too slow for double-tap, reset
        reset_tap_detection();
      }
    }
  } else if (PTC_CB_EVENT_TOUCH_RELEASE == eventType) {
    // MySerial.print("node released:");
    // MySerial.println(ptc_get_node_id(node));

    // touch = false;
    touch_state_change_millis = millis();
    state &= ~STATE_TOUCH_bm;

    // Tap detection: validate tap on release
    if (tap_state == TAP_FIRST_PRESSED || tap_state == TAP_SECOND_PRESSED) {
      uint32_t now = millis();
      uint32_t tap_duration = now - tap_timestamp;

      // Validate tap duration and movement
      if (tap_duration <= TAP_MAX_DURATION && tap_position_delta() <= TAP_MAX_MOVEMENT) {
        // Valid tap!
        if (tap_state == TAP_FIRST_PRESSED) {
          // First tap complete, wait for possible double-tap
          tap_timestamp = now;
          tap_state = TAP_WAITING_FOR_DOUBLE;
        } else if (tap_state == TAP_SECOND_PRESSED) {
          // Double-tap complete!

          // // Haptic kick for double-tap confirmation
          // TCA0.SPLIT.HCMP1 = 250;  // Motor direction A
          // TCA0.SPLIT.HCMP2 = 0;
          // delay(6);
          // TCA0.SPLIT.HCMP1 = 0;
          // TCA0.SPLIT.HCMP2 = 250;  // Motor direction B
          // delay(6);
          // TCA0.SPLIT.HCMP1 = 0;    // Stop
          // TCA0.SPLIT.HCMP2 = 0;

          increment_double_tap_nonce();
          reset_tap_detection();

          // Force state to idle after double-tap completion
          input_last_change_millis = now - IDLE_DURATION_THRESHOLD;
          set_mode(MODE_INPUT_IDLE);
        }
      } else {
        // Invalid tap (too long or too much movement)
        reset_tap_detection();
      }
    }
  } else if (PTC_CB_EVENT_CONV_SELF_CMPL == eventType) {
    // Do more complex things here
  } else if (PTC_CB_EVENT_CONV_CALIB & eventType) {
    // Increment recalibration counter on successful calibration
    if (eventType == PTC_CB_EVENT_CONV_CALIB) {
      touch_recal_count++;
    }
    // if (PTC_CB_EVENT_ERR_CALIB_LOW == eventType) {
    //   MySerial.print("Calib error, Cc too low.");
    // } else if (PTC_CB_EVENT_ERR_CALIB_HIGH == eventType) {
    //   MySerial.print("Calib error, Cc too high.");
    // } else if (PTC_CB_EVENT_ERR_CALIB_TO == eventType) {
    //   MySerial.print("Calib error, calculation timeout.");
    // } else {
    //   MySerial.print("Calib Successful.");
    // }
    // MySerial.print(" Node: ");
    // MySerial.println(ptc_get_node_id(node));
  }
}
