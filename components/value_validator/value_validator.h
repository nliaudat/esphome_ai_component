/**
 * @file value_validator.h
 * @brief Output validation for meter readings.
 */

#pragma once

#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include <span>
#include <string>

#include "esphome/core/defines.h"

#ifdef USE_VALUE_VALIDATOR

namespace esphome {
namespace value_validator {

/**
 * @class ValueValidator
 * @brief Accepts a meter reading exactly as it was read, or rejects it. It never builds another value.
 *
 * A reading within the limits of the last accepted one is accepted at once. A reading outside them
 * needs several confident, agreeing frames spread over a minimum time.
 */
class ValueValidator : public Component {
 public:
  struct ValidationConfig {
    bool allow_negative_rates{false};
    int max_absolute_diff{100};                   // Largest change accepted from a single frame
    float max_flow_rate{0.0f};                    // Units per minute; 0 disables the time-based limit
    int flow_margin{1};                           // Units added to max_flow_rate * elapsed time
    bool enable_smart_validation{true};           // false: skip the change limits
    float high_confidence_threshold{0.90f};       // Needed to confirm a value, or to take a first one at once
    float per_digit_confidence_threshold{0.85f};  // Minimum confidence to accept a changed digit
    bool strict_confidence_check{false};          // Gate the first reading on first_reading_digit_threshold
    float first_reading_digit_threshold{0.70f};   // Relaxed per-digit threshold for first reading (default 70%)
    int max_consecutive_rejections{10};           // Frames needed to confirm an out-of-limit value
    uint32_t confirmation_time_ms{300000};        // Time those frames must span
    int small_negative_tolerance{5};              // Allow negative changes up to this many units
    bool persist_state{false};                    // Persist last_valid_reading_ across reboots

    // Dial-aware correction (used when analog_gauge_reader provides dial fraction)
    bool enable_dial_correction{true};
    float dial_correction_high_threshold{0.80f};  // Above this fraction -> subtract 1 from integer reading
    float dial_correction_low_threshold{0.20f};   // Below this fraction -> keep integer as-is (digit is solid)
  };

  void setup() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  // Single-value validation
  bool validate_reading(int new_reading, float confidence, int &validated_reading);
  // Per-digit validation (returns int)
  bool validate_reading(std::span<const float> digits, std::span<const float> confidences, int &validated_reading);

  void set_config(const ValidationConfig &config) { this->config_ = config; }
  const ValidationConfig &get_config() const { return this->config_; }

  // Setters for configuration
  void set_allow_negative_rates(bool v) { this->config_.allow_negative_rates = v; }
  void set_max_absolute_diff(int v) { this->config_.max_absolute_diff = v; }
  void set_max_flow_rate(float v) { this->config_.max_flow_rate = v; }
  void set_flow_margin(int v) { this->config_.flow_margin = v; }
  void set_confirmation_time(uint32_t ms) { this->config_.confirmation_time_ms = ms; }
  void set_enable_smart_validation(bool v) { this->config_.enable_smart_validation = v; }
  void set_high_confidence_threshold(float v) { this->config_.high_confidence_threshold = v; }
  void set_per_digit_confidence_threshold(float v) { this->config_.per_digit_confidence_threshold = v; }
  void set_strict_confidence_check(bool v) { this->config_.strict_confidence_check = v; }
  void set_first_reading_digit_threshold(float v) { this->config_.first_reading_digit_threshold = v; }
  void set_max_consecutive_rejections(int v) { this->config_.max_consecutive_rejections = v; }
  void set_small_negative_tolerance(int v) { this->config_.small_negative_tolerance = v; }
  void set_persist_state(bool v) { this->config_.persist_state = v; }
  void set_pref_key_salt(uint32_t salt) { this->pref_key_salt_ = salt; }  // E1: per-instance NVS key
  void set_enable_dial_correction(bool v) { this->config_.enable_dial_correction = v; }
  void set_dial_correction_high_threshold(float v) { this->config_.dial_correction_high_threshold = v; }
  void set_dial_correction_low_threshold(float v) { this->config_.dial_correction_low_threshold = v; }

  // Deprecated, without effect. Kept so that existing lambdas still compile.
  void set_max_rate_change(float /*v*/) {}
  void set_smart_validation_window(int /*v*/) {}

  // Diagnostic sensors (optional)
  void set_rejection_count_sensor(sensor::Sensor *s) { this->rejection_count_sensor_ = s; }
  void set_raw_reading_sensor(sensor::Sensor *s) { this->raw_reading_sensor_ = s; }
  void set_validator_state_sensor(text_sensor::TextSensor *s) { this->validator_state_sensor_ = s; }
  void set_validated_value_sensor(sensor::Sensor *s) { this->validated_value_sensor_ = s; }

  int get_last_valid_reading() const { return this->last_valid_reading_; }
  int get_consecutive_rejections() const { return this->consecutive_rejections_; }

  void reset();
  void set_debug(bool debug) { this->debug_ = debug; }
  void set_last_valid_reading(int value);
  // num_digits is no longer needed: leading zeros do not change the stored value.
  void set_last_valid_reading(int value, size_t /*num_digits*/) { this->set_last_valid_reading(value); }
  void set_last_valid_reading(const std::string &value);
  bool is_hallucination_pattern(std::span<const float> digits) const;

#if defined(USE_ANALOG_GAUGE_READER) || defined(USE_ANALOG_GAUGE_READER_RUNNER)
  // Dial fraction input from analog_gauge_reader
  void set_dial_fraction(float fraction);
  void clear_dial_fraction();
#endif

 protected:
  ValidationConfig config_;
  bool debug_{false};
  int last_valid_reading_{0};
  uint32_t last_valid_time_{0};  // millis() when last_valid_reading_ was last confirmed by a frame

  bool first_reading_{true};
  int first_reading_count_{0};       // Count of consistent first readings
  int first_reading_candidate_{-1};  // Candidate first reading value

  // Out-of-limit value waiting for confirmation
  int candidate_count_{0};
  int candidate_value_{0};
  uint32_t candidate_start_{0};
  uint32_t candidate_last_{0};

  int consecutive_rejections_{0};

  // Diagnostic sensors (optional)
  sensor::Sensor *rejection_count_sensor_{nullptr};
  sensor::Sensor *raw_reading_sensor_{nullptr};
  sensor::Sensor *validated_value_sensor_{nullptr};
  text_sensor::TextSensor *validator_state_sensor_{nullptr};

  // Persistent state
  ESPPreferenceObject pref_;
  uint32_t pref_key_salt_{0};
  int last_saved_reading_{-1};  // Last value committed to flash, to write only on change

#if defined(USE_ANALOG_GAUGE_READER) || defined(USE_ANALOG_GAUGE_READER_RUNNER)
  // Dial correction state
  bool has_dial_fraction_{false};
  float dial_fraction_{0.0f};  // Fractional part of summed dials [0.0, 1.0)
#endif

  // Log rate limiting for rejection spam
  uint32_t last_rejection_log_time_{0};

  bool validate_value_(int value, float min_confidence, int &validated_reading);
  bool within_limits_(int from, int to, uint32_t elapsed_ms) const;
  bool accept_(int value, int &validated_reading);
  bool reject_(int value, const char *reason);
  void publish_diagnostics_(const char *state);
  void save_state_();
};

}  // namespace value_validator
}  // namespace esphome

#endif  // USE_VALUE_VALIDATOR
