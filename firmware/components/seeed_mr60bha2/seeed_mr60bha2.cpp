#include "seeed_mr60bha2.h"

#include "esphome/core/log.h"

#include <cmath>
#include <cinttypes>
#include <cstring>
#include <limits>
#include <utility>
#include <cstdarg>
#include <cstdio>
#include <string>

namespace esphome {
namespace seeed_mr60bha2 {

static const char *const TAG = "seeed_mr60bha2";

// ESPHome removed str_sprintf from core helpers; local equivalent.
static std::string str_sprintf(const char *format, ...) {
  char buffer[256];
  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  return std::string(buffer);
}
static constexpr size_t MR60BHA2_MAX_LOG_BYTES = 96;
static constexpr size_t MR60BHA2_MAX_FRAME_LENGTH = 128;
static constexpr size_t MR60BHA2_TARGET_RECORD_LENGTH = 16;

static uint8_t calculate_checksum(const uint8_t *data, size_t len) {
  uint8_t checksum = 0;
  for (size_t i = 0; i < len; i++) {
    checksum ^= data[i];
  }
  return ~checksum;
}

static bool validate_checksum(const uint8_t *data, size_t len, uint8_t expected_checksum) {
  return calculate_checksum(data, len) == expected_checksum;
}

#ifdef USE_SENSOR
// Publish only on a meaningful change: at ~8 Hz frame rate, republishing
// every sensor every frame floods the HA API and Recorder for no gain.
static void publish_if_changed(sensor::Sensor *sensor, float value, float epsilon) {
  if (sensor == nullptr) {
    return;
  }
  float current = sensor->state;
  bool current_nan = std::isnan(current);
  bool value_nan = std::isnan(value);
  if (current_nan && value_nan) {
    return;
  }
  if (!current_nan && !value_nan && std::fabs(current - value) < epsilon) {
    return;
  }
  sensor->publish_state(value);
}
#endif

float MR60BHA2Component::extract_float_(const uint8_t *data) {
  uint32_t raw = encode_uint32(data[3], data[2], data[1], data[0]);
  float value;
  memcpy(&value, &raw, sizeof(float));
  return value;
}

uint32_t MR60BHA2Component::extract_uint32_(const uint8_t *data) {
  return encode_uint32(data[3], data[2], data[1], data[0]);
}

int32_t MR60BHA2Component::extract_int32_(const uint8_t *data) {
  return static_cast<int32_t>(extract_uint32_(data));
}

float MR60BHA2Component::compute_distance_(const TargetState &target) {
  return std::sqrt(target.x * target.x + target.y * target.y);
}

float MR60BHA2Component::compute_angle_(const TargetState &target) {
  static constexpr float RAD_TO_DEG = 57.29577951308232f;
  return std::atan2(target.x, target.y) * RAD_TO_DEG;
}

void MR60BHA2Component::dump_config() {
  ESP_LOGCONFIG(TAG, "MR60BHA2:");
#ifdef USE_BINARY_SENSOR
  LOG_BINARY_SENSOR("  ", "People Exist Binary Sensor", this->has_target_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Primary Target Active Binary Sensor", this->primary_target_active_binary_sensor_);
  for (size_t i = 0; i < MR60BHA2_MAX_TARGETS; i++) {
    auto label = str_sprintf("Target %u Active Binary Sensor", static_cast<unsigned>(i + 1));
    LOG_BINARY_SENSOR("  ", label.c_str(), this->target_active_binary_sensors_[i]);
  }
#endif
#ifdef USE_SENSOR
  LOG_SENSOR("  ", "Breath Rate Sensor", this->breath_rate_sensor_);
  LOG_SENSOR("  ", "Heart Rate Sensor", this->heart_rate_sensor_);
  LOG_SENSOR("  ", "Vital Distance Sensor", this->distance_sensor_);
  LOG_SENSOR("  ", "Target Count Sensor", this->num_targets_sensor_);
  LOG_SENSOR("  ", "Total Phase Sensor", this->total_phase_sensor_);
  LOG_SENSOR("  ", "Breath Phase Sensor", this->breath_phase_sensor_);
  LOG_SENSOR("  ", "Heart Phase Sensor", this->heart_phase_sensor_);
  LOG_SENSOR("  ", "Primary Target X Sensor", this->primary_target_x_sensor_);
  LOG_SENSOR("  ", "Primary Target Y Sensor", this->primary_target_y_sensor_);
  LOG_SENSOR("  ", "Primary Target Distance Sensor", this->primary_target_distance_sensor_);
  LOG_SENSOR("  ", "Primary Target Angle Sensor", this->primary_target_angle_sensor_);
  LOG_SENSOR("  ", "Primary Target Doppler Index Sensor", this->primary_target_doppler_index_sensor_);
  LOG_SENSOR("  ", "Primary Target Cluster Index Sensor", this->primary_target_cluster_index_sensor_);
  for (size_t i = 0; i < MR60BHA2_MAX_TARGETS; i++) {
    auto x_label = str_sprintf("Target %u X Sensor", static_cast<unsigned>(i + 1));
    auto y_label = str_sprintf("Target %u Y Sensor", static_cast<unsigned>(i + 1));
    auto distance_label = str_sprintf("Target %u Distance Sensor", static_cast<unsigned>(i + 1));
    auto angle_label = str_sprintf("Target %u Angle Sensor", static_cast<unsigned>(i + 1));
    auto doppler_label = str_sprintf("Target %u Doppler Index Sensor", static_cast<unsigned>(i + 1));
    auto cluster_label = str_sprintf("Target %u Cluster Index Sensor", static_cast<unsigned>(i + 1));
    LOG_SENSOR("  ", x_label.c_str(), this->target_x_sensors_[i]);
    LOG_SENSOR("  ", y_label.c_str(), this->target_y_sensors_[i]);
    LOG_SENSOR("  ", distance_label.c_str(), this->target_distance_sensors_[i]);
    LOG_SENSOR("  ", angle_label.c_str(), this->target_angle_sensors_[i]);
    LOG_SENSOR("  ", doppler_label.c_str(), this->target_doppler_index_sensors_[i]);
    LOG_SENSOR("  ", cluster_label.c_str(), this->target_cluster_index_sensors_[i]);
  }
#endif
#ifdef USE_TEXT_SENSOR
  LOG_TEXT_SENSOR("  ", "Targets JSON Text Sensor", this->targets_json_text_sensor_);
#endif
}

void MR60BHA2Component::loop() {
  size_t avail = this->available();
  uint8_t buf[64];
  while (avail > 0) {
    size_t to_read = std::min(avail, sizeof(buf));
    if (!this->read_array(buf, to_read)) {
      break;
    }
    avail -= to_read;

    for (size_t i = 0; i < to_read; i++) {
      this->rx_message_.push_back(buf[i]);
      this->frame_processed_ = false;
      if (!this->validate_message_()) {
        if (this->frame_processed_) {
          this->rx_message_.clear();
        } else {
          // Resynchronise: keep any suffix starting at the next frame
          // header instead of dropping the whole buffer on one bad byte.
          size_t next = 1;
          while (next < this->rx_message_.size() && this->rx_message_[next] != FRAME_HEADER_BUFFER) {
            next++;
          }
          if (next < this->rx_message_.size()) {
            this->rx_message_.erase(this->rx_message_.begin(), this->rx_message_.begin() + next);
          } else {
            this->rx_message_.clear();
          }
        }
      }
    }
  }

  this->check_timeouts_();
}

bool MR60BHA2Component::validate_message_() {
  if (this->rx_message_.empty()) {
    return false;
  }

  size_t at = this->rx_message_.size() - 1;
  auto *data = this->rx_message_.data();
  uint8_t new_byte = data[at];

  if (at == 0) {
    return new_byte == FRAME_HEADER_BUFFER;
  }

  if (at <= 2) {
    return true;
  }
  uint16_t frame_id = encode_uint16(data[1], data[2]);

  if (at <= 4) {
    return true;
  }

  uint16_t length = encode_uint16(data[3], data[4]);
  if (length > MR60BHA2_MAX_FRAME_LENGTH) {
    ESP_LOGW(TAG, "Dropping oversized frame id=0x%04x length=%u", frame_id, length);
    return false;
  }

  if (at <= 6) {
    return true;
  }
  uint16_t frame_type = encode_uint16(data[5], data[6]);

  if (at == 7) {
    if (!validate_checksum(data, 7, new_byte)) {
      ESP_LOGW(TAG, "Header checksum failed for frame id=0x%04x type=0x%04x", frame_id, frame_type);
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
      char hex_buf[format_hex_pretty_size(MR60BHA2_MAX_LOG_BYTES)];
      ESP_LOGV(TAG, "Header bytes: %s", format_hex_pretty_to(hex_buf, sizeof(hex_buf), data, 8));
#endif
      return false;
    }
    return true;
  }

  if (at - 8 < length) {
    return true;
  }

  if (at > 8 + length) {
    return false;
  }

  if (!validate_checksum(data + 8, length, new_byte)) {
    ESP_LOGW(TAG, "Data checksum failed for frame id=0x%04x type=0x%04x", frame_id, frame_type);
#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
    char hex_buf[format_hex_pretty_size(MR60BHA2_MAX_LOG_BYTES)];
    ESP_LOGV(TAG, "Frame bytes: %s", format_hex_pretty_to(hex_buf, sizeof(hex_buf), data, this->rx_message_.size()));
#endif
    return false;
  }

#if ESPHOME_LOG_LEVEL >= ESPHOME_LOG_LEVEL_VERBOSE
  char data_hex[format_hex_pretty_size(MR60BHA2_MAX_LOG_BYTES)];
  char raw_hex[format_hex_pretty_size(MR60BHA2_MAX_LOG_BYTES)];
  ESP_LOGV(TAG, "Received frame id=0x%04x type=0x%04x data=[%s] raw=[%s]", frame_id, frame_type,
           format_hex_pretty_to(data_hex, sizeof(data_hex), data + 8, length),
           format_hex_pretty_to(raw_hex, sizeof(raw_hex), this->rx_message_.data(), this->rx_message_.size()));
#endif

  this->process_frame_(frame_id, frame_type, data + 8, length);
  this->frame_processed_ = true;
  return false;
}

void MR60BHA2Component::process_frame_(uint16_t frame_id, uint16_t frame_type, const uint8_t *data, size_t length) {
  (void) frame_id;

  switch (frame_type) {
    case HEART_BREATH_PHASE_TYPE_BUFFER: {
      if (length < 12) {
        return;
      }
      float total_phase = extract_float_(data);
      float breath_phase = extract_float_(data + 4);
      float heart_phase = extract_float_(data + 8);
      // Phase frames keep flowing with nobody present; they must not
      // renew the vital timeout or stale rates never clear.
      if (this->has_target_state_ &&
          (std::isfinite(total_phase) || std::isfinite(breath_phase) || std::isfinite(heart_phase))) {
        this->mark_vital_update_();
      }
#ifdef USE_SENSOR
      uint32_t now = millis();
      if (now - this->last_phase_publish_ms_ >= this->phase_publish_interval_ms_) {
        this->last_phase_publish_ms_ = now;
        publish_if_changed(this->total_phase_sensor_, total_phase, 0.001f);
        publish_if_changed(this->breath_phase_sensor_, breath_phase, 0.001f);
        publish_if_changed(this->heart_phase_sensor_, heart_phase, 0.001f);
      }
#endif
      break;
    }
    case BREATH_RATE_TYPE_BUFFER: {
      if (length < 4) {
        return;
      }
      float breath_rate = extract_float_(data);
      bool plausible = std::isfinite(breath_rate) && breath_rate >= 4.0f && breath_rate <= 40.0f &&
                       this->vitals_in_range_();
      if (plausible) {
        this->mark_vital_update_();
      }
#ifdef USE_SENSOR
      float value = plausible ? this->smooth_vital_(breath_rate, &this->smoothed_breath_rate_,
                                                    &this->smoothed_breath_valid_)
                              : NAN;
      // keep EMA state across single implausible frames
      publish_if_changed(this->breath_rate_sensor_, value, 0.05f);
#endif
      break;
    }
    case HEART_RATE_TYPE_BUFFER: {
      if (length < 4) {
        return;
      }
      float heart_rate = extract_float_(data);
      // Plausibility gate: fans/curtains can produce non-zero heart rate
      // with nobody present; out-of-band values are not a person.
      bool plausible = std::isfinite(heart_rate) && heart_rate >= 40.0f && heart_rate <= 140.0f &&
                       this->vitals_in_range_();
      if (this->check_phase_ == CheckPhase::STILL_PERSON) {
        this->heart_frames_total_++;
        if (plausible) {
          this->heart_frames_plausible_++;
        }
      }
      if (plausible) {
        this->mark_vital_update_();
      }
#ifdef USE_SENSOR
      float value = plausible ? this->smooth_vital_(heart_rate, &this->smoothed_heart_rate_,
                                                    &this->smoothed_heart_valid_)
                              : NAN;
      // keep EMA state across single implausible frames
      publish_if_changed(this->heart_rate_sensor_, value, 0.05f);
#endif
      break;
    }
    case DISTANCE_TYPE_BUFFER: {
      if (length < 8) {
        return;
      }
      uint32_t range_flag = extract_uint32_(data);
      if (range_flag != 0) {
        float distance = extract_float_(data + 4);
        this->latest_vital_distance_ = distance;
        this->has_latest_vital_distance_ = true;
        if (std::isfinite(distance) && distance > 0.0f) {
          this->mark_vital_update_();
        }
#ifdef USE_SENSOR
        if (this->distance_sensor_ != nullptr) {
          this->distance_sensor_->publish_state(distance);
        }
#endif
      } else {
        this->reset_vitals_();
      }
      this->update_primary_target_();
      this->publish_target_states_();
      break;
    }
    case PEOPLE_EXIST_TYPE_BUFFER: {
      bool has_target = length >= 1 && data[0] != 0;
      if (has_target) {
        this->absent_since_ms_ = 0;
        if (!this->has_target_state_ || !this->presence_published_) {
          this->has_target_state_ = true;
          this->presence_published_ = true;
#ifdef USE_BINARY_SENSOR
          if (this->has_target_binary_sensor_ != nullptr) {
            this->has_target_binary_sensor_->publish_state(true);
          }
#endif
        }
      } else if (this->has_target_state_ && this->presence_hold_ms_ > 0) {
        // Anti-flicker: hold presence briefly before declaring absence.
        if (this->absent_since_ms_ == 0) {
          this->absent_since_ms_ = millis();
        }
      } else if (this->has_target_state_ || !this->presence_published_) {
        this->has_target_state_ = false;
        this->presence_published_ = true;
#ifdef USE_BINARY_SENSOR
        if (this->has_target_binary_sensor_ != nullptr) {
          this->has_target_binary_sensor_->publish_state(false);
        }
#endif
        this->reset_vitals_();
        this->clear_targets_();
      }
      break;
    }
    case TARGET_INFO_TYPE_BUFFER:
      this->process_target_frame_(frame_type, data, length);
      break;
    case POINT_CLOUD_TYPE_BUFFER:
      ESP_LOGV(TAG, "Ignoring point-cloud frame for published target state");
      break;
    case FIRMWARE_TYPE_BUFFER:
      ESP_LOGD(TAG, "Firmware frame received");
      break;
    default:
      ESP_LOGV(TAG, "Ignoring unsupported frame type 0x%04x", frame_type);
      break;
  }
}

void MR60BHA2Component::process_target_frame_(uint16_t frame_type, const uint8_t *data, size_t length) {
  if (length < 4) {
    return;
  }

  uint32_t reported_count = extract_uint32_(data);
  size_t available_records = (length - 4) / MR60BHA2_TARGET_RECORD_LENGTH;
  size_t parsed_count = std::min<size_t>(reported_count, std::min<size_t>(available_records, MR60BHA2_MAX_TARGETS));

  if (reported_count > available_records) {
    ESP_LOGW(TAG, "Frame type 0x%04x reported %u targets but only %u complete records fit in payload", frame_type,
             static_cast<unsigned>(reported_count), static_cast<unsigned>(available_records));
  }

  std::array<TargetState, MR60BHA2_MAX_TARGETS> parsed_targets{};
  const uint8_t *cursor = data + 4;

  for (size_t i = 0; i < parsed_count; i++) {
    TargetState target;
    target.active = true;
    target.x = extract_float_(cursor) + this->x_offset_;
    cursor += 4;
    target.y = extract_float_(cursor) + this->y_offset_;
    cursor += 4;
    target.doppler_index = static_cast<float>(extract_int32_(cursor));
    cursor += 4;
    target.cluster_index = static_cast<float>(extract_int32_(cursor));
    cursor += 4;
    target.distance = compute_distance_(target);
    target.angle = compute_angle_(target);
    parsed_targets[i] = target;
  }

  this->targets_ = parsed_targets;
#ifdef USE_SENSOR
  publish_if_changed(this->num_targets_sensor_, static_cast<float>(parsed_count), 0.5f);
#endif
  this->update_primary_target_();
  this->publish_target_states_();
}

void MR60BHA2Component::clear_targets_() {
  this->targets_ = {};
  this->primary_target_index_ = -1;
#ifdef USE_SENSOR
  if (this->num_targets_sensor_ != nullptr) {
    this->num_targets_sensor_->publish_state(0.0f);
  }
#endif
  this->publish_target_states_(true);
}

void MR60BHA2Component::reset_vitals_() {
  this->latest_vital_distance_ = NAN;
  this->has_latest_vital_distance_ = false;
  this->has_recent_vital_update_ = false;
  this->smoothed_breath_valid_ = false;
  this->smoothed_heart_valid_ = false;
#ifdef USE_SENSOR
  if (this->breath_rate_sensor_ != nullptr) {
    this->breath_rate_sensor_->publish_state(NAN);
  }
  if (this->heart_rate_sensor_ != nullptr) {
    this->heart_rate_sensor_->publish_state(NAN);
  }
  if (this->distance_sensor_ != nullptr) {
    this->distance_sensor_->publish_state(NAN);
  }
  if (this->total_phase_sensor_ != nullptr) {
    this->total_phase_sensor_->publish_state(NAN);
  }
  if (this->breath_phase_sensor_ != nullptr) {
    this->breath_phase_sensor_->publish_state(NAN);
  }
  if (this->heart_phase_sensor_ != nullptr) {
    this->heart_phase_sensor_->publish_state(NAN);
  }
#endif
}

void MR60BHA2Component::mark_vital_update_() {
  this->has_recent_vital_update_ = true;
  this->last_vital_update_ms_ = millis();
}

bool MR60BHA2Component::vitals_in_range_() const {
  if (this->vital_max_distance_cm_ <= 0.0f || !this->has_latest_vital_distance_) {
    return true;
  }
  return std::isfinite(this->latest_vital_distance_) &&
         this->latest_vital_distance_ <= this->vital_max_distance_cm_;
}

float MR60BHA2Component::smooth_vital_(float raw, float *smoothed, bool *valid) {
  if (!*valid || this->vital_smoothing_alpha_ >= 1.0f) {
    *smoothed = raw;
    *valid = true;
    return raw;
  }
  *smoothed += this->vital_smoothing_alpha_ * (raw - *smoothed);
  return *smoothed;
}

void MR60BHA2Component::check_timeouts_() {
  this->run_self_check_();
  if (this->has_target_state_ && this->absent_since_ms_ != 0 &&
      millis() - this->absent_since_ms_ >= this->presence_hold_ms_) {
    this->absent_since_ms_ = 0;
    this->has_target_state_ = false;
#ifdef USE_BINARY_SENSOR
    if (this->has_target_binary_sensor_ != nullptr) {
      this->has_target_binary_sensor_->publish_state(false);
    }
#endif
    this->reset_vitals_();
    this->clear_targets_();
  }
  if (this->targets_dirty_ &&
      millis() - this->last_target_publish_ms_ >= this->target_publish_interval_ms_) {
    this->publish_target_states_();
  }
  if (!this->has_recent_vital_update_ || this->vital_timeout_ms_ == 0) {
    return;
  }

  const uint32_t now = millis();
  if (now - this->last_vital_update_ms_ <= this->vital_timeout_ms_) {
    return;
  }

  ESP_LOGD(TAG, "Vital data timed out after %" PRIu32 " ms, clearing stale values", this->vital_timeout_ms_);
  this->reset_vitals_();
  this->update_primary_target_();
  this->publish_target_states_();
}

void MR60BHA2Component::update_primary_target_() {
  this->primary_target_index_ = -1;
  float best_score = std::numeric_limits<float>::infinity();
  float vital_distance_for_matching = this->latest_vital_distance_;
  if (this->has_latest_vital_distance_ && std::isfinite(vital_distance_for_matching) && vital_distance_for_matching > 10.0f) {
    vital_distance_for_matching /= 100.0f;
  }

  for (size_t i = 0; i < MR60BHA2_MAX_TARGETS; i++) {
    const auto &target = this->targets_[i];
    if (!target.active) {
      continue;
    }

    float score = target.distance;
    if (this->has_latest_vital_distance_ && std::isfinite(vital_distance_for_matching)) {
      score = std::fabs(target.distance - vital_distance_for_matching);
    }

    if (score < best_score) {
      best_score = score;
      this->primary_target_index_ = static_cast<int>(i);
    }
  }
}

void MR60BHA2Component::publish_target_states_(bool force) {
  uint32_t now = millis();
  if (!force && now - this->last_target_publish_ms_ < this->target_publish_interval_ms_) {
    this->targets_dirty_ = true;
    return;
  }
  this->targets_dirty_ = false;
  this->last_target_publish_ms_ = now;
  for (size_t i = 0; i < MR60BHA2_MAX_TARGETS; i++) {
    const auto &target = this->targets_[i];
#ifdef USE_BINARY_SENSOR
    if (this->target_active_binary_sensors_[i] != nullptr) {
      this->target_active_binary_sensors_[i]->publish_state(target.active);
    }
#endif
#ifdef USE_SENSOR
    publish_if_changed(this->target_x_sensors_[i], target.active ? target.x : NAN, 0.005f);
    publish_if_changed(this->target_y_sensors_[i], target.active ? target.y : NAN, 0.005f);
    publish_if_changed(this->target_distance_sensors_[i], target.active ? target.distance : NAN, 0.005f);
    publish_if_changed(this->target_angle_sensors_[i], target.active ? target.angle : NAN, 0.5f);
    publish_if_changed(this->target_doppler_index_sensors_[i], target.active ? target.doppler_index : NAN, 0.5f);
    publish_if_changed(this->target_cluster_index_sensors_[i], target.active ? target.cluster_index : NAN, 0.5f);
#endif
  }

  bool has_primary_target = this->primary_target_index_ >= 0;
#ifdef USE_BINARY_SENSOR
  if (this->primary_target_active_binary_sensor_ != nullptr) {
    this->primary_target_active_binary_sensor_->publish_state(has_primary_target);
  }
#endif
#ifdef USE_SENSOR
  if (has_primary_target) {
    const auto &target = this->targets_[this->primary_target_index_];
    publish_if_changed(this->primary_target_x_sensor_, target.x, 0.005f);
    publish_if_changed(this->primary_target_y_sensor_, target.y, 0.005f);
    publish_if_changed(this->primary_target_distance_sensor_, target.distance, 0.005f);
    publish_if_changed(this->primary_target_angle_sensor_, target.angle, 0.5f);
    publish_if_changed(this->primary_target_doppler_index_sensor_, target.doppler_index, 0.5f);
    publish_if_changed(this->primary_target_cluster_index_sensor_, target.cluster_index, 0.5f);
  } else {
    publish_if_changed(this->primary_target_x_sensor_, NAN, 0.005f);
    publish_if_changed(this->primary_target_y_sensor_, NAN, 0.005f);
    publish_if_changed(this->primary_target_distance_sensor_, NAN, 0.005f);
    publish_if_changed(this->primary_target_angle_sensor_, NAN, 0.5f);
    publish_if_changed(this->primary_target_doppler_index_sensor_, NAN, 0.5f);
    publish_if_changed(this->primary_target_cluster_index_sensor_, NAN, 0.5f);
  }
#endif

  this->publish_targets_json_();
}

void MR60BHA2Component::publish_targets_json_() {
#ifdef USE_TEXT_SENSOR
  if (this->targets_json_text_sensor_ == nullptr) {
    return;
  }

  std::string payload = "[";
  bool first = true;
  for (size_t i = 0; i < MR60BHA2_MAX_TARGETS; i++) {
    const auto &target = this->targets_[i];
    if (!target.active) {
      continue;
    }
    if (!first) {
      payload += ",";
    }
    first = false;
    payload += str_sprintf(
        "{\"slot\":%u,\"x\":%.3f,\"y\":%.3f,\"distance\":%.3f,\"angle\":%.1f,\"doppler_index\":%.0f,\"cluster_index\":%.0f}",
        static_cast<unsigned>(i + 1), target.x, target.y, target.distance, target.angle, target.doppler_index,
        target.cluster_index);
  }
  payload += "]";
  if (payload != this->last_targets_json_) {
    this->last_targets_json_ = payload;
    this->targets_json_text_sensor_->publish_state(payload);
  }
#endif
}


void MR60BHA2Component::publish_placement_status_(const char *status) {
#ifdef USE_TEXT_SENSOR
  if (this->placement_status_text_sensor_ != nullptr) {
    this->placement_status_text_sensor_->publish_state(status);
  }
#else
  (void) status;
#endif
}

void MR60BHA2Component::start_placement_check() {
  this->empty_samples_ = 0;
  this->ghost_samples_ = 0;
  this->heart_frames_total_ = 0;
  this->heart_frames_plausible_ = 0;
  this->occupied_samples_ = 0;
  this->still_samples_total_ = 0;
  this->angle_sum_ = 0;
  this->distance_sum_ = 0;
  this->x_mean_ = this->y_mean_ = this->x_m2_ = this->y_m2_ = 0;
  this->check_phase_ = CheckPhase::EMPTY_ROOM;
  this->check_phase_started_ms_ = millis();
  this->check_last_sample_ms_ = 0;
  this->publish_placement_status_(this->tr_("empty_room: 请离开房间", "empty_room: leave the room"));
  ESP_LOGI(TAG, "Placement self-check started: empty-room phase");
}

void MR60BHA2Component::start_point_calibration(float known_x, float known_y) {
  this->calibration_known_x_ = known_x;
  this->calibration_known_y_ = known_y;
  this->occupied_samples_ = 0;
  this->x_mean_ = this->y_mean_ = this->x_m2_ = this->y_m2_ = 0;
  this->check_phase_ = CheckPhase::POINT;
  this->check_phase_started_ms_ = millis();
  this->check_last_sample_ms_ = 0;
  this->publish_placement_status_(this->tr_("point_calibration: 站在已知点静止", "point_calibration: stand still at the known point"));
}

void MR60BHA2Component::cancel_placement_check() {
  this->check_phase_ = CheckPhase::IDLE;
  this->publish_placement_status_("idle");
}

void MR60BHA2Component::run_self_check_() {
  if (this->check_phase_ == CheckPhase::IDLE) {
    return;
  }
  uint32_t now = millis();
  uint32_t phase_ms = now - this->check_phase_started_ms_;

  // Sample presence/position at 4 Hz instead of per frame, so the
  // rates below are time-based and comparable across firmware versions.
  if (now - this->check_last_sample_ms_ >= 250) {
    this->check_last_sample_ms_ = now;
#ifdef USE_SENSOR
    // Overall progress as an entity, so any Lovelace card (gauge,
    // bar-card, mushroom) can render it without knowing phase lengths.
    float progress = 0.0f;
    if (this->check_phase_ == CheckPhase::EMPTY_ROOM) {
      progress = 100.0f * phase_ms / (this->self_check_empty_ms_ + this->self_check_occupied_ms_);
    } else if (this->check_phase_ == CheckPhase::STILL_PERSON) {
      progress = 100.0f * (this->self_check_empty_ms_ + phase_ms) /
                 (this->self_check_empty_ms_ + this->self_check_occupied_ms_);
    } else if (this->check_phase_ == CheckPhase::POINT) {
      progress = 100.0f * phase_ms / 10000.0f;
    }
    publish_if_changed(this->placement_progress_sensor_, std::min(100.0f, progress), 0.5f);
    // Live metrics during the run, not only at the end.
    if (this->check_phase_ == CheckPhase::EMPTY_ROOM && this->empty_samples_ > 0) {
      publish_if_changed(this->ghost_rate_sensor_,
                         100.0f * static_cast<float>(this->ghost_samples_) / this->empty_samples_, 0.1f);
    }
    if (this->check_phase_ == CheckPhase::STILL_PERSON && this->heart_frames_total_ > 0) {
      publish_if_changed(this->vital_validity_sensor_,
                         100.0f * static_cast<float>(this->heart_frames_plausible_) / this->heart_frames_total_,
                         0.1f);
    }
#endif
    bool any_target = false;
    for (const auto &target : this->targets_) {
      any_target = any_target || target.active;
    }
    if (this->check_phase_ == CheckPhase::EMPTY_ROOM) {
      this->empty_samples_++;
      if (any_target) {
        this->ghost_samples_++;
      }
    } else if (this->check_phase_ == CheckPhase::STILL_PERSON || this->check_phase_ == CheckPhase::POINT) {
      if (this->check_phase_ == CheckPhase::STILL_PERSON) {
        this->still_samples_total_++;
      }
      if (this->primary_target_index_ < 0) {
        // person left mid-phase: coverage penalty applied at finish
      } else {
      const auto &target = this->targets_[this->primary_target_index_];
      this->occupied_samples_++;
      double n = static_cast<double>(this->occupied_samples_);
      double dx = target.x - this->x_mean_;
      this->x_mean_ += dx / n;
      this->x_m2_ += dx * (target.x - this->x_mean_);
      double dy = target.y - this->y_mean_;
      this->y_mean_ += dy / n;
      this->y_m2_ += dy * (target.y - this->y_mean_);
      if (this->check_phase_ == CheckPhase::STILL_PERSON) {
        this->angle_sum_ += target.angle;
        this->distance_sum_ += target.distance;
      }
      }
    }
  }

  if (this->check_phase_ == CheckPhase::EMPTY_ROOM && phase_ms >= this->self_check_empty_ms_) {
    this->check_phase_ = CheckPhase::STILL_PERSON;
    this->check_phase_started_ms_ = now;
    this->publish_placement_status_(this->tr_("still_person: 在床上静止躺好", "still_person: lie/sit still in the vital zone"));
    ESP_LOGI(TAG, "Placement self-check: still-person phase");
  } else if (this->check_phase_ == CheckPhase::STILL_PERSON && phase_ms >= this->self_check_occupied_ms_) {
    this->finish_placement_check_();
  } else if (this->check_phase_ == CheckPhase::POINT && phase_ms >= 10000) {
    this->check_phase_ = CheckPhase::IDLE;
    if (this->occupied_samples_ == 0) {
      this->publish_placement_status_(this->tr_("point_calibration_failed: 没看到目标", "point_calibration_failed: no target seen"));
      return;
    }
    float err_x = static_cast<float>(this->x_mean_) - this->calibration_known_x_;
    float err_y = static_cast<float>(this->y_mean_) - this->calibration_known_y_;
    float error_cm = std::sqrt(err_x * err_x + err_y * err_y) * 100.0f;
#ifdef USE_SENSOR
    publish_if_changed(this->calibration_error_sensor_, error_cm, 0.1f);
#endif
#ifdef USE_TEXT_SENSOR
    if (this->placement_hint_text_sensor_ != nullptr) {
      this->placement_hint_text_sensor_->publish_state(str_sprintf(
          "point error %.0fcm (dx %.0fcm dy %.0fcm); systematic dx = rotate, dy compressed = tilt too steep",
          error_cm, err_x * 100.0f, err_y * 100.0f));
    }
#endif
#ifdef USE_SENSOR
    publish_if_changed(this->placement_progress_sensor_, 100.0f, 0.5f);
#endif
    this->publish_placement_status_("done");
  }
}

void MR60BHA2Component::finish_placement_check_() {
  this->check_phase_ = CheckPhase::IDLE;
  float ghost_rate = this->empty_samples_ > 0
                         ? 100.0f * static_cast<float>(this->ghost_samples_) / this->empty_samples_
                         : 0.0f;
  float vital_validity = this->heart_frames_total_ > 0
                             ? 100.0f * static_cast<float>(this->heart_frames_plausible_) / this->heart_frames_total_
                             : 0.0f;
  float angle_offset = this->occupied_samples_ > 0
                           ? static_cast<float>(this->angle_sum_ / this->occupied_samples_)
                           : NAN;
  float distance = this->occupied_samples_ > 0
                       ? static_cast<float>(this->distance_sum_ / this->occupied_samples_)
                       : NAN;
  float jitter_cm = NAN;
  if (this->occupied_samples_ > 1) {
    double var = (this->x_m2_ + this->y_m2_) / (this->occupied_samples_ - 1);
    jitter_cm = static_cast<float>(std::sqrt(var) * 100.0);
  }

  float score = 100.0f;
  std::string hints;
  auto add_hint = [&hints](const char *hint) {
    if (!hints.empty()) {
      hints += "; ";
    }
    hints += hint;
  };
  score -= std::min(35.0f, ghost_rate * 1.4f);
  if (ghost_rate > 5.0f) {
    add_hint(this->tr_("空房有鬼影目标：风扇/窗帘/反射面进了波束，挪位置或改朝向", "ghost targets in empty room: fan/curtain/reflection in beam, move or re-aim"));
  }
  if (std::isfinite(jitter_cm)) {
    score -= std::min(20.0f, std::max(0.0f, jitter_cm - 5.0f) * 0.8f);
    if (jitter_cm > 15.0f) {
      add_hint(this->tr_("坐标抖动大：检查固定是否牢固、有无干扰", "high position jitter: check mount rigidity and interference"));
    }
  }
  score -= std::min(25.0f, std::max(0.0f, 90.0f - vital_validity) * 0.5f);
  if (vital_validity < 70.0f) {
    add_hint(this->tr_("生命体征有效率低：靠近、对准胸口、单人静止", "low vital validity: move closer, aim at chest, single still person"));
  }
  if (std::isfinite(angle_offset)) {
    score -= std::min(15.0f, std::max(0.0f, std::fabs(angle_offset) - 10.0f) * 0.6f);
    if (std::fabs(angle_offset) > 15.0f) {
      // Positive offset = target sits right of boresight: rotate right.
      add_hint(angle_offset > 0 ? this->tr_("角度偏右：把雷达向右转对准床中心",
                                           "angle offset right: rotate the unit right toward the bed centre")
                                : this->tr_("角度偏左：把雷达向左转对准床中心",
                                           "angle offset left: rotate the unit left toward the bed centre"));
    }
  }
  if (std::isfinite(distance) && (distance < 0.5f || distance > 1.5f)) {
    score -= 12.0f;
    add_hint(this->tr_("距离超出 0.5-1.5m 生命体征区：移动雷达", "distance outside 0.5-1.5m vital zone: move the radar"));
  }
  if (this->occupied_samples_ == 0) {
    score = std::min(score, 30.0f);
    add_hint(this->tr_("静止阶段没看到主目标：检查朝向和距离",
                       "no primary target during still-person phase: check aim and range"));
  } else if (this->still_samples_total_ > 0) {
    float coverage = static_cast<float>(this->occupied_samples_) / this->still_samples_total_;
    if (coverage < 0.8f) {
      score -= (0.8f - coverage) * 25.0f;
      add_hint(this->tr_("静止阶段目标经常丢失：人可能离开区域或朝向边缘",
                         "target often lost during still phase: person left the zone or near beam edge"));
    }
  }
  score = std::max(0.0f, score);
  if (hints.empty()) {
    hints = this->tr_("摆放合理", "placement looks reasonable");
  }

#ifdef USE_SENSOR
  publish_if_changed(this->placement_score_sensor_, score, 0.1f);
  publish_if_changed(this->ghost_rate_sensor_, ghost_rate, 0.1f);
  publish_if_changed(this->vital_validity_sensor_, vital_validity, 0.1f);
  publish_if_changed(this->angle_offset_sensor_, angle_offset, 0.1f);
  publish_if_changed(this->target_jitter_sensor_, jitter_cm, 0.1f);
#endif
#ifdef USE_TEXT_SENSOR
  if (this->placement_hint_text_sensor_ != nullptr) {
    this->placement_hint_text_sensor_->publish_state(hints);
  }
#endif
#ifdef USE_SENSOR
  publish_if_changed(this->placement_progress_sensor_, 100.0f, 0.5f);
#endif
  this->publish_placement_status_("done");
  ESP_LOGI(TAG, "Placement self-check done: score %.0f ghost %.1f%% vital %.1f%%", score, ghost_rate,
           vital_validity);
}

}  // namespace seeed_mr60bha2
}  // namespace esphome
