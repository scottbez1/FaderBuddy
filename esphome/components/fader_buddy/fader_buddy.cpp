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

#include "fader_buddy.h"

#include <cstdio>

#include "esphome/core/application.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome {
namespace fader_buddy {

static const char *const TAG = "fader_buddy";

bool FaderBuddy::s_update_in_progress = false;

// The library's levels are ESPHome's, offset by one (ESPHome's 0 is NONE).
void EsphomePlatform::log(::faderbuddy::LogLevel level, const char *format, va_list args) {
  int esphome_level = (int) level + ESPHOME_LOG_LEVEL_ERROR;
  if (esphome_level > ESPHOME_LOG_LEVEL) {
    return;
  }
  esp_log_vprintf_(esphome_level, TAG, __LINE__, format, args);
}

FaderBuddy::FaderBuddy() { fader_.set_listener(this); }

void FaderBuddy::setup() {
  ESP_LOGCONFIG(TAG, "Setting up FaderBuddy (component %s) at 0x%02X...", FADER_BUDDY_COMPONENT_VERSION,
                this->get_i2c_address());

#ifdef USE_UPDATE
  // Take the latest version from the packaged image's FW_VERSION footer rather
  // than from codegen, so there's only one source for it.
  if (this->update_entity_ != nullptr && fader_.has_firmware_image()) {
    char buf[16];
    uint16_t v = fader_.get_packaged_firmware_version();
    snprintf(buf, sizeof(buf), "%d.%d", v >> 8, v & 0xFF);
    this->update_entity_->set_latest_version(buf);
    this->update_entity_->set_title("FaderBuddy fader firmware");
  }
#endif

  // Done before the probe, not after, so it still happens for a fader that
  // doesn't answer yet: the loop rate is a property of this config, not of the
  // fader.
  if (this->get_update_interval() < App.get_loop_interval()) {
    high_freq_.start();
  }

  fader_.begin();
}

// PollingComponent drives update() from the scheduler, not from here, so this
// costs nothing when no update is running.
void FaderBuddy::loop() {
  fader_.loop();
  if (update_pending_ && !s_update_in_progress) {
    update_pending_ = false;
    start_update_(update_pending_force_);
  }
}

void FaderBuddy::update() { fader_.poll(); }

void FaderBuddy::clear_error() {
  if (!fader_.is_error_locked()) {
    return;
  }
  if (update_pending_ || s_update_in_progress) {
    clear_error_note_ = "Clear blocked by firmware update";
  } else if (!fader_.clear_error()) {
    clear_error_note_ = "Clear Error command could not be sent";
  } else {
    clear_error_note_ = "Clear requested; fader has not confirmed recovery";
  }
  publish_status_();
}

void FaderBuddy::dump_config() {
  LOG_I2C_DEVICE(this);
  if (this->is_failed()) {
    ESP_LOGE(TAG, "Communication failed");
  }

  ESP_LOGCONFIG(TAG, "  Component Version: %s", FADER_BUDDY_COMPONENT_VERSION);
  ESP_LOGCONFIG(TAG, "  Host Library Version: %s", FADER_BUDDY_HOSTLIB_VERSION);
  if (fader_.is_awaiting_device()) {
    ESP_LOGW(TAG, "  Not responding - re-probing");
  }
  ESP_LOGCONFIG(TAG, "  Status: %s", this->status_text_().c_str());
  if (fader_.has_firmware_image()) {
    uint16_t v = fader_.get_packaged_firmware_version();
    ESP_LOGCONFIG(TAG, "  Packaged Firmware: %d.%d (%u bytes)", v >> 8, v & 0xFF,
                  (unsigned) fader_.get_packaged_firmware_length());
  }

  std::string serial = this->get_serial_number();
  if (!serial.empty()) {
    ESP_LOGCONFIG(TAG, "  Serial Number: %s", serial.c_str());
  }
  LOG_TEXT_SENSOR("  ", "Serial Number", this->serial_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Status", this->status_text_sensor_);

  LOG_UPDATE_INTERVAL(this);
}

float FaderBuddy::get_setup_priority() const { return setup_priority::DATA; }

// --- Library events ---

void FaderBuddy::on_serial_number(const char *serial) {
  if (this->serial_text_sensor_ != nullptr) {
    this->serial_text_sensor_->publish_state(serial);
  }
}

void FaderBuddy::on_status_changed() {
  if (!fader_.is_error_locked()) {
    clear_error_note_ = nullptr;
  }
  this->publish_firmware_state_();
  // ESPHome never calls loop() or update() on a failed component, which is
  // right for a fader whose protocol is too old to talk to at all - but only
  // for that. A fader that merely isn't answering stays live, so the library
  // keeps re-probing it and an update can still recover it.
  if (fader_.is_incompatible() && !this->is_failed()) {
    this->mark_failed();
  }
}

// Report an update stage that has no percentage yet. The status sensor gets the
// label, and the update entity switches to installing right away rather than
// waiting for the first page to be written.
void FaderBuddy::on_firmware_update_stage(const char *label) {
  firmware_activity_ = std::string("Updating: ") + label;
  publish_status_();
#ifdef USE_UPDATE
  if (this->update_entity_ != nullptr) {
    this->update_entity_->publish_installing();
  }
#endif
}

// Coarse progress, already thinned to 5% steps by the library.
//
// Whether Home Assistant sees each step depends on `api: batch_delay:`. States
// are batched per entity and deduplicated, so with the default 100ms delay HA
// sees only the steps that happen to straddle a flush. The log always shows all
// of them, and the terminal states always get through.
void FaderBuddy::on_firmware_update_progress(const char *label, uint8_t percent) {
  char buf[48];
  snprintf(buf, sizeof(buf), "Updating: %s %u%%", label, percent);
  firmware_activity_ = buf;
  publish_status_();
#ifdef USE_UPDATE
  if (this->update_entity_ != nullptr) {
    this->update_entity_->publish_progress(percent);
  }
#endif
}

void FaderBuddy::on_firmware_update_result(bool success, const char *error) {
  // Only the attempt this fader started frees the bus. The library also
  // reports "already in progress" for a second request mid-update, and that
  // one must leave the bus held.
  bool attempt_finished = holds_bus_ && !fader_.firmware_update_in_progress();
  if (attempt_finished) {
    holds_bus_ = false;
    s_update_in_progress = false;
    firmware_activity_.clear();
    publish_firmware_state_();
    if (!success && this->status_text_sensor_ != nullptr) {
      this->status_text_sensor_->publish_state(status_text_() + " - update failed: " + error);
    }
  }
  on_firmware_update_result_->trigger(success, std::string(error));
}

// --- Firmware update, serialized across faders ---

void FaderBuddy::update_firmware(bool force) {
  if (update_pending_) {
    // The waiting request will report the result.
    ESP_LOGD(TAG, "update_firmware: already pending");
    return;
  }
  // Wait for the bus rather than refuse: Home Assistant's "update all" asks
  // for every fader at once, so this is the normal case. loop() starts it. A
  // request the library refuses (no image, an incompatible fader) is refused
  // on its turn.
  if (s_update_in_progress) {
    ESP_LOGI(TAG, "update_firmware: another fader is updating, pending");
    update_pending_ = true;
    update_pending_force_ = force;
    publish_firmware_state_();
    return;
  }
  start_update_(force);
}

void FaderBuddy::start_update_(bool force) {
  // Claim the bus before the first tick, so a second request landing later in
  // the same loop iteration waits rather than interleaves. A request the
  // library refuses reports its result from inside this call, which frees the
  // bus again.
  s_update_in_progress = true;
  holds_bus_ = true;
  fader_.update_firmware(force);
}

// --- Status text and the update entity ---

std::string FaderBuddy::firmware_version_string_() const {
  if (fader_.is_awaiting_device()) {
    return "0.0+unreachable";
  }
  if (fader_.is_bootloader_resident()) {
    return "0.0+bootloader";
  }
  // Flag a fader that can't be updated over I2C here as well as in the status
  // text, since the update entity is where a user will look first.
  const char *suffix = ::faderbuddy::fw_supports_bootloader_entry(this->get_firmware_version()) ? "" : "+updi-required";
  char version[8];
  // FW_VERSION_NONE formats as "1.0": no version register means 1.0 or older.
  ::faderbuddy::format_fw_version(this->get_firmware_version(), version, sizeof(version));
  return std::string(version) + suffix;
}

std::string FaderBuddy::status_text_() const {
  const bool updating = holds_bus_ && !firmware_activity_.empty();
  std::string text = update_pending_ ? "Update pending" : (updating ? firmware_activity_ : firmware_status_text_());
  const auto calibration = fader_.get_calibration_status();
  switch (update_pending_ || updating ? ::faderbuddy::FaderBuddy::CALIBRATION_UNKNOWN : calibration) {
    case ::faderbuddy::FaderBuddy::CALIBRATION_UNKNOWN:
      break;
    case ::faderbuddy::FaderBuddy::CALIBRATION_NEEDED:
      text += " - motor not calibrated, run Self Calibration";
      break;
    case ::faderbuddy::FaderBuddy::CALIBRATION_RUNNING:
      text += " - calibrating";
      break;
    case ::faderbuddy::FaderBuddy::CALIBRATION_REQUESTED:
      text += " - calibration requested";
      break;
    case ::faderbuddy::FaderBuddy::CALIBRATION_SUCCEEDED:
      text += " - calibration succeeded";
      break;
    case ::faderbuddy::FaderBuddy::CALIBRATION_MOTOR_DEFAULTS:
      text += " - calibration incomplete: motor measurement failed, using default motor tuning";
      break;
    case ::faderbuddy::FaderBuddy::CALIBRATION_FAILED:
      text += " - calibration failed: no fader travel detected, check motor and potentiometer wiring";
      break;
    case ::faderbuddy::FaderBuddy::CALIBRATION_START_UNCONFIRMED:
      text += " - calibration start not confirmed";
      break;
    case ::faderbuddy::FaderBuddy::CALIBRATION_RESULT_UNCONFIRMED:
      text += " - calibration result not confirmed";
      break;
  }
  if (fader_.is_error_locked()) {
    text += " - Error: movement locked. Check travel, then Clear Error";
  }
  if (const char *note = fader_.get_calibration_request_note()) {
    text += " - ";
    text += note;
  }
  if (fader_.is_error_locked() && clear_error_note_ != nullptr) {
    text += " - ";
    text += clear_error_note_;
  }
  return text;
}

// Human-readable firmware version, for the status text sensor. Also says
// whether an update is available, or why it can't be installed over I2C.
std::string FaderBuddy::firmware_status_text_() const {
  if (fader_.is_awaiting_device()) {
    return "Not responding";
  }
  if (fader_.is_bootloader_resident()) {
    return "Bootloader - no application installed";
  }

  std::string text;
  uint16_t version = this->get_firmware_version();
  if (!::faderbuddy::fw_version_known(version)) {
    text = "Firmware 1.0 or older";
  } else {
    char buf[8];
    ::faderbuddy::format_fw_version(version, buf, sizeof(buf));
    text = std::string("Firmware ") + buf;
  }

  char packaged[8];
  ::faderbuddy::format_fw_version(fader_.get_packaged_firmware_version(), packaged, sizeof(packaged));
  switch (fader_.firmware_update_status()) {
    case ::faderbuddy::FaderBuddy::UpdateStatus::NO_IMAGE:  // no packaged image, so no update to mention
    case ::faderbuddy::FaderBuddy::UpdateStatus::UP_TO_DATE:
      return text;
    case ::faderbuddy::FaderBuddy::UpdateStatus::AVAILABLE:
      return text + " - update to " + packaged + " available";
    case ::faderbuddy::FaderBuddy::UpdateStatus::UPDI_REQUIRED:
      return text + " - cannot update to " + packaged + " over I2C, needs a one-time UPDI reflash";
  }
  return text;
}

void FaderBuddy::publish_status_() {
  if (this->status_text_sensor_ != nullptr) {
    this->status_text_sensor_->publish_state(status_text_());
  }
}

// Called whenever the fader's firmware state changes, so the status sensor and
// the update entity stay in sync.
void FaderBuddy::publish_firmware_state_() {
  publish_status_();
  // A waiting fader keeps showing as pending, whatever else changes while it
  // waits (a re-probe, a check for updates), until its turn comes.
  if (update_pending_) {
#ifdef USE_UPDATE
    if (this->update_entity_ != nullptr) {
      this->update_entity_->publish_pending();
    }
#endif
    return;
  }
  if (holds_bus_) {
    return;
  }
#ifdef USE_UPDATE
  if (this->update_entity_ != nullptr) {
    // UPDI_REQUIRED still shows as out of date, so the user sees it needs attention.
    auto status = fader_.firmware_update_status();
    bool out_of_date = status == ::faderbuddy::FaderBuddy::UpdateStatus::AVAILABLE ||
                       status == ::faderbuddy::FaderBuddy::UpdateStatus::UPDI_REQUIRED;
    this->update_entity_->publish_versions(firmware_version_string_(), out_of_date);
  }
#endif
}

}  // namespace fader_buddy
}  // namespace esphome
