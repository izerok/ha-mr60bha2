#pragma once

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#include "esphome/components/uart/uart.h"
#include "esphome/core/helpers.h"

#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace esphome {
namespace seeed_mr60bha2 {

static const uint8_t FRAME_HEADER_BUFFER = 0x01;
static const uint16_t HEART_BREATH_PHASE_TYPE_BUFFER = 0x0A13;
static const uint16_t BREATH_RATE_TYPE_BUFFER = 0x0A14;
static const uint16_t HEART_RATE_TYPE_BUFFER = 0x0A15;
static const uint16_t DISTANCE_TYPE_BUFFER = 0x0A16;
static const uint16_t TARGET_INFO_TYPE_BUFFER = 0x0A04;
static const uint16_t POINT_CLOUD_TYPE_BUFFER = 0x0A08;
static const uint16_t PEOPLE_EXIST_TYPE_BUFFER = 0x0F09;
static const uint16_t FIRMWARE_TYPE_BUFFER = 0xFFFF;
static constexpr size_t MR60BHA2_MAX_TARGETS = 3;

struct TargetState {
  bool active{false};
  float x{NAN};
  float y{NAN};
  float distance{NAN};
  float angle{NAN};
  float doppler_index{NAN};
  float cluster_index{NAN};
};

class MR60BHA2Component : public Component, public uart::UARTDevice {
 public:
  float get_setup_priority() const override { return esphome::setup_priority::LATE; }
  void dump_config() override;
  void loop() override;
  void set_vital_timeout(uint32_t timeout_ms) { this->vital_timeout_ms_ = timeout_ms; }
  void set_target_publish_interval(uint32_t interval_ms) { this->target_publish_interval_ms_ = interval_ms; }
  void set_phase_publish_interval(uint32_t interval_ms) { this->phase_publish_interval_ms_ = interval_ms; }
  void set_presence_hold(uint32_t hold_ms) { this->presence_hold_ms_ = hold_ms; }
  void set_vital_smoothing_alpha(float alpha) { this->vital_smoothing_alpha_ = alpha; }
  void set_vital_max_distance_cm(float distance_cm) { this->vital_max_distance_cm_ = distance_cm; }
  void set_self_check_empty_duration(uint32_t ms) { this->self_check_empty_ms_ = ms; }
  void set_self_check_occupied_duration(uint32_t ms) { this->self_check_occupied_ms_ = ms; }
  void set_language_zh(bool zh) { this->language_zh_ = zh; }
  void set_xy_offset(float x_offset, float y_offset) {
    this->x_offset_ = x_offset;
    this->y_offset_ = y_offset;
  }
  // Placement self-check / calibration, callable from a template button
  // or an api service in YAML.
  void start_placement_check();
  void start_point_calibration(float known_x, float known_y);
  void cancel_placement_check();

#ifdef USE_BINARY_SENSOR
  void set_has_target_binary_sensor(binary_sensor::BinarySensor *sensor) { this->has_target_binary_sensor_ = sensor; }
  void set_primary_target_active_binary_sensor(binary_sensor::BinarySensor *sensor) {
    this->primary_target_active_binary_sensor_ = sensor;
  }
  void set_target_active_binary_sensor(size_t index, binary_sensor::BinarySensor *sensor) {
    if (index < MR60BHA2_MAX_TARGETS) {
      this->target_active_binary_sensors_[index] = sensor;
    }
  }
#endif

#ifdef USE_SENSOR
  void set_breath_rate_sensor(sensor::Sensor *sensor) { this->breath_rate_sensor_ = sensor; }
  void set_heart_rate_sensor(sensor::Sensor *sensor) { this->heart_rate_sensor_ = sensor; }
  void set_distance_sensor(sensor::Sensor *sensor) { this->distance_sensor_ = sensor; }
  void set_num_targets_sensor(sensor::Sensor *sensor) { this->num_targets_sensor_ = sensor; }
  void set_total_phase_sensor(sensor::Sensor *sensor) { this->total_phase_sensor_ = sensor; }
  void set_breath_phase_sensor(sensor::Sensor *sensor) { this->breath_phase_sensor_ = sensor; }
  void set_heart_phase_sensor(sensor::Sensor *sensor) { this->heart_phase_sensor_ = sensor; }
  void set_placement_score_sensor(sensor::Sensor *sensor) { this->placement_score_sensor_ = sensor; }
  void set_placement_progress_sensor(sensor::Sensor *sensor) { this->placement_progress_sensor_ = sensor; }
  void set_ghost_rate_sensor(sensor::Sensor *sensor) { this->ghost_rate_sensor_ = sensor; }
  void set_vital_validity_sensor(sensor::Sensor *sensor) { this->vital_validity_sensor_ = sensor; }
  void set_angle_offset_sensor(sensor::Sensor *sensor) { this->angle_offset_sensor_ = sensor; }
  void set_target_jitter_sensor(sensor::Sensor *sensor) { this->target_jitter_sensor_ = sensor; }
  void set_calibration_error_sensor(sensor::Sensor *sensor) { this->calibration_error_sensor_ = sensor; }

  void set_primary_target_x_sensor(sensor::Sensor *sensor) { this->primary_target_x_sensor_ = sensor; }
  void set_primary_target_y_sensor(sensor::Sensor *sensor) { this->primary_target_y_sensor_ = sensor; }
  void set_primary_target_distance_sensor(sensor::Sensor *sensor) { this->primary_target_distance_sensor_ = sensor; }
  void set_primary_target_angle_sensor(sensor::Sensor *sensor) { this->primary_target_angle_sensor_ = sensor; }
  void set_primary_target_doppler_index_sensor(sensor::Sensor *sensor) {
    this->primary_target_doppler_index_sensor_ = sensor;
  }
  void set_primary_target_cluster_index_sensor(sensor::Sensor *sensor) {
    this->primary_target_cluster_index_sensor_ = sensor;
  }

  void set_target_x_sensor(size_t index, sensor::Sensor *sensor) {
    if (index < MR60BHA2_MAX_TARGETS) {
      this->target_x_sensors_[index] = sensor;
    }
  }
  void set_target_y_sensor(size_t index, sensor::Sensor *sensor) {
    if (index < MR60BHA2_MAX_TARGETS) {
      this->target_y_sensors_[index] = sensor;
    }
  }
  void set_target_distance_sensor(size_t index, sensor::Sensor *sensor) {
    if (index < MR60BHA2_MAX_TARGETS) {
      this->target_distance_sensors_[index] = sensor;
    }
  }
  void set_target_angle_sensor(size_t index, sensor::Sensor *sensor) {
    if (index < MR60BHA2_MAX_TARGETS) {
      this->target_angle_sensors_[index] = sensor;
    }
  }
  void set_target_doppler_index_sensor(size_t index, sensor::Sensor *sensor) {
    if (index < MR60BHA2_MAX_TARGETS) {
      this->target_doppler_index_sensors_[index] = sensor;
    }
  }
  void set_target_cluster_index_sensor(size_t index, sensor::Sensor *sensor) {
    if (index < MR60BHA2_MAX_TARGETS) {
      this->target_cluster_index_sensors_[index] = sensor;
    }
  }
#endif

#ifdef USE_TEXT_SENSOR
  void set_targets_json_text_sensor(text_sensor::TextSensor *sensor) { this->targets_json_text_sensor_ = sensor; }
  void set_placement_status_text_sensor(text_sensor::TextSensor *sensor) {
    this->placement_status_text_sensor_ = sensor;
  }
  void set_placement_hint_text_sensor(text_sensor::TextSensor *sensor) { this->placement_hint_text_sensor_ = sensor; }
#endif

 protected:
  bool validate_message_();
 void process_frame_(uint16_t frame_id, uint16_t frame_type, const uint8_t *data, size_t length);
  void process_target_frame_(uint16_t frame_type, const uint8_t *data, size_t length);
  void clear_targets_();
  void reset_vitals_();
  void mark_vital_update_();
  void check_timeouts_();
  void update_primary_target_();
  void publish_target_states_(bool force = false);
  bool vitals_in_range_() const;
  float smooth_vital_(float raw, float *smoothed, bool *valid);
  void publish_targets_json_();
  void run_self_check_();
  void finish_placement_check_();
  void publish_placement_status_(const char *status);
  enum class CheckPhase : uint8_t { IDLE, EMPTY_ROOM, STILL_PERSON, POINT };
  CheckPhase check_phase_{CheckPhase::IDLE};
  uint32_t check_phase_started_ms_{0};
  uint32_t check_last_sample_ms_{0};
  uint32_t self_check_empty_ms_{30000};
  uint32_t self_check_occupied_ms_{60000};
  uint32_t empty_samples_{0};
  uint32_t ghost_samples_{0};
  uint32_t heart_frames_total_{0};
  uint32_t heart_frames_plausible_{0};
  uint32_t occupied_samples_{0};
  double angle_sum_{0};
  double distance_sum_{0};
  double x_mean_{0};
  double y_mean_{0};
  double x_m2_{0};
  double y_m2_{0};
  float calibration_known_x_{0};
  float calibration_known_y_{0};
  bool language_zh_{true};
  float x_offset_{0};
  float y_offset_{0};
  uint32_t still_samples_total_{0};
  const char *tr_(const char *zh, const char *en) const { return this->language_zh_ ? zh : en; }

  static float extract_float_(const uint8_t *data);
  static uint32_t extract_uint32_(const uint8_t *data);
  static int32_t extract_int32_(const uint8_t *data);
  static float compute_distance_(const TargetState &target);
  static float compute_angle_(const TargetState &target);

  std::vector<uint8_t> rx_message_;
  std::array<TargetState, MR60BHA2_MAX_TARGETS> targets_{};
  int primary_target_index_{-1};
  float latest_vital_distance_{NAN};
  bool has_latest_vital_distance_{false};
  bool has_recent_vital_update_{false};
  uint32_t last_vital_update_ms_{0};
  uint32_t vital_timeout_ms_{5000};
  uint32_t target_publish_interval_ms_{500};
  uint32_t phase_publish_interval_ms_{250};
  uint32_t presence_hold_ms_{2000};
  float vital_smoothing_alpha_{0.35f};
  float vital_max_distance_cm_{160.0f};
  bool has_target_state_{false};
  bool presence_published_{false};
  bool frame_processed_{false};
  bool targets_dirty_{false};
  uint32_t last_target_publish_ms_{0};
  uint32_t last_phase_publish_ms_{0};
  uint32_t absent_since_ms_{0};
  float smoothed_breath_rate_{NAN};
  float smoothed_heart_rate_{NAN};
  bool smoothed_breath_valid_{false};
  bool smoothed_heart_valid_{false};
  std::string last_targets_json_;

#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *has_target_binary_sensor_{nullptr};
  binary_sensor::BinarySensor *primary_target_active_binary_sensor_{nullptr};
  std::array<binary_sensor::BinarySensor *, MR60BHA2_MAX_TARGETS> target_active_binary_sensors_{};
#endif

#ifdef USE_SENSOR
  sensor::Sensor *breath_rate_sensor_{nullptr};
  sensor::Sensor *heart_rate_sensor_{nullptr};
  sensor::Sensor *distance_sensor_{nullptr};
  sensor::Sensor *num_targets_sensor_{nullptr};
  sensor::Sensor *total_phase_sensor_{nullptr};
  sensor::Sensor *breath_phase_sensor_{nullptr};
  sensor::Sensor *heart_phase_sensor_{nullptr};
  sensor::Sensor *placement_score_sensor_{nullptr};
  sensor::Sensor *placement_progress_sensor_{nullptr};
  sensor::Sensor *ghost_rate_sensor_{nullptr};
  sensor::Sensor *vital_validity_sensor_{nullptr};
  sensor::Sensor *angle_offset_sensor_{nullptr};
  sensor::Sensor *target_jitter_sensor_{nullptr};
  sensor::Sensor *calibration_error_sensor_{nullptr};

  sensor::Sensor *primary_target_x_sensor_{nullptr};
  sensor::Sensor *primary_target_y_sensor_{nullptr};
  sensor::Sensor *primary_target_distance_sensor_{nullptr};
  sensor::Sensor *primary_target_angle_sensor_{nullptr};
  sensor::Sensor *primary_target_doppler_index_sensor_{nullptr};
  sensor::Sensor *primary_target_cluster_index_sensor_{nullptr};

  std::array<sensor::Sensor *, MR60BHA2_MAX_TARGETS> target_x_sensors_{};
  std::array<sensor::Sensor *, MR60BHA2_MAX_TARGETS> target_y_sensors_{};
  std::array<sensor::Sensor *, MR60BHA2_MAX_TARGETS> target_distance_sensors_{};
  std::array<sensor::Sensor *, MR60BHA2_MAX_TARGETS> target_angle_sensors_{};
  std::array<sensor::Sensor *, MR60BHA2_MAX_TARGETS> target_doppler_index_sensors_{};
  std::array<sensor::Sensor *, MR60BHA2_MAX_TARGETS> target_cluster_index_sensors_{};
#endif

#ifdef USE_TEXT_SENSOR
  text_sensor::TextSensor *targets_json_text_sensor_{nullptr};
  text_sensor::TextSensor *placement_status_text_sensor_{nullptr};
  text_sensor::TextSensor *placement_hint_text_sensor_{nullptr};
#endif
};

}  // namespace seeed_mr60bha2
}  // namespace esphome
