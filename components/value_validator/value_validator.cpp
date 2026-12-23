/**
 * @file value_validator.cpp
 * @brief Implementation of output validation for meter readings.
 */

#include "value_validator.h"
#include "esphome/core/log.h"
#include "esphome/core/application.h"
#include "esphome/core/preferences.h"
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <limits>

namespace esphome {
namespace value_validator {

static const char *const TAG = "value_validator";

static constexpr int FIRST_READING_CONSISTENCY = 3;
static constexpr uint32_t REJECTION_LOG_INTERVAL_MS = 300000;  // 5 minutes

void ValueValidator::setup() {
  this->last_valid_reading_ = 0;
  this->first_reading_ = true;
  this->first_reading_count_ = 0;
  this->first_reading_candidate_ = -1;
  this->candidate_count_ = 0;
  this->consecutive_rejections_ = 0;

  // Restore persistent state if enabled
  if (this->config_.persist_state) {
    // E1: per-instance key -- XOR the base key with the instance salt so multiple
    // persist_state validators (cold/hot meter) do NOT collide on one NVS slot.
    uint32_t key = fnv1_hash("value_validator") ^ this->pref_key_salt_;
    this->pref_ = global_preferences->make_preference<int>(key);
    int restored = 0;
    // 0 is a valid reading (new meter): without restoring it, 00000 would be rejected as a hallucination
    bool loaded = this->pref_.load(&restored) && restored >= 0;

    // P1-1: migrate from the old (pre-E1) unsalted key on first boot after upgrade.
    // An existing device saved its baseline under fnv1_hash("value_validator"); without
    // this fallback the baseline would be discarded and validation restarts in
    // first-reading state. NOTE: we deliberately do NOT erase the legacy slot -- with
    // multiple persisted validators (cold/hot) upgrading together, the first instance
    // must not claim the single shared legacy value. Each instance independently seeds
    // its own salted slot from the shared source, then states diverge naturally.
    if (!loaded) {
      uint32_t legacy_key = fnv1_hash("value_validator");
      auto legacy_pref = global_preferences->make_preference<int>(legacy_key);
      int legacy_val = 0;
      // 0 is a valid reading here too: an upgraded device that saved 0 must keep it as its baseline.
      if (legacy_pref.load(&legacy_val) && legacy_val >= 0) {
        restored = legacy_val;
        loaded = true;
        // Persist to the new salted key (do NOT erase the legacy shared slot).
        this->pref_.save(&legacy_val);
        ESP_LOGI(TAG, "Migrated persistent state from legacy key: last_valid_reading = %d", legacy_val);
      }
    }

    if (loaded) {
      this->last_valid_reading_ = restored;
      this->last_saved_reading_ = restored;
      this->last_valid_time_ = millis();
      this->first_reading_ = false;
      ESP_LOGI(TAG, "Restored persistent state: last_valid_reading = %d", restored);
    }
  }
}

bool ValueValidator::within_limits_(int from, int to, uint32_t elapsed_ms) const {
  const long long diff = static_cast<long long>(to) - from;
  long long allowed = this->config_.max_absolute_diff;
  if (this->config_.max_flow_rate > 0.0f) {
    const double flow = static_cast<double>(this->config_.max_flow_rate) * elapsed_ms / 60000.0;
    allowed = std::min<long long>(allowed, static_cast<long long>(flow) + this->config_.flow_margin);
  }
  if (diff >= 0)
    return diff <= allowed;
  if (this->config_.allow_negative_rates)
    return -diff <= allowed;
  // The flow limit does not apply to a small correction, but the absolute limit does.
  return -diff <= std::min(this->config_.small_negative_tolerance, this->config_.max_absolute_diff);
}

bool ValueValidator::accept_(int value, int &validated_reading) {
  this->last_valid_reading_ = value;
  this->last_valid_time_ = millis();
  this->first_reading_ = false;
  this->first_reading_count_ = 0;
  this->candidate_count_ = 0;
  this->consecutive_rejections_ = 0;
  validated_reading = value;
  this->save_state_();
  this->publish_diagnostics_("normal");
  return true;
}

bool ValueValidator::reject_(int value, const char *reason) {
  this->consecutive_rejections_++;
  const uint32_t now = millis();
  if (this->consecutive_rejections_ == 1 || now - this->last_rejection_log_time_ >= REJECTION_LOG_INTERVAL_MS) {
    ESP_LOGW(TAG, "Rejected %d (%s), last valid: %d", value, reason, this->last_valid_reading_);
    this->last_rejection_log_time_ = now;
  } else if (this->debug_) {
    ESP_LOGD(TAG, "Rejected %d (%s), %d in a row", value, reason, this->consecutive_rejections_);
  }
  if (this->first_reading_) {
    this->publish_diagnostics_("initializing");
  } else if (this->consecutive_rejections_ >= this->config_.max_consecutive_rejections) {
    this->publish_diagnostics_("stuck");
  } else {
    this->publish_diagnostics_("rejecting");
  }
  return false;
}

bool ValueValidator::validate_value_(int value, float min_confidence, int &validated_reading) {
  validated_reading = this->last_valid_reading_;
  if (value < 0)
    return this->reject_(value, "negative value");

  const bool confident = min_confidence >= this->config_.high_confidence_threshold;

  if (this->first_reading_) {
    if (value == this->first_reading_candidate_) {
      this->first_reading_count_++;
    } else {
      this->first_reading_candidate_ = value;
      this->first_reading_count_ = 1;
    }
    if (confident || this->first_reading_count_ >= FIRST_READING_CONSISTENCY) {
      ESP_LOGI(TAG, "First reading accepted: %d (confidence: %.2f)", value, min_confidence);
      return this->accept_(value, validated_reading);
    }
    return this->reject_(value, "first reading not confirmed");
  }

  const uint32_t now = millis();
  if (!this->config_.enable_smart_validation ||
      this->within_limits_(this->last_valid_reading_, value, now - this->last_valid_time_)) {
    return this->accept_(value, validated_reading);
  }

  // Outside the limits. A misread cannot be told from a real jump in one frame, so wait for
  // confident frames that agree with each other. Low-confidence frames neither count nor reset.
  if (!confident)
    return this->reject_(value, "outside limits, low confidence");

  if (this->candidate_count_ == 0 ||
      !this->within_limits_(this->candidate_value_, value, now - this->candidate_last_)) {
    this->candidate_count_ = 0;
    this->candidate_start_ = now;
  }
  this->candidate_count_++;
  this->candidate_value_ = value;
  this->candidate_last_ = now;

  if (this->candidate_count_ >= this->config_.max_consecutive_rejections &&
      now - this->candidate_start_ >= this->config_.confirmation_time_ms) {
    ESP_LOGW(TAG, "Out-of-limit value confirmed by %d frames: %d -> %d", this->candidate_count_,
             this->last_valid_reading_, value);
    return this->accept_(value, validated_reading);
  }
  return this->reject_(value, "outside limits, waiting for confirmation");
}

bool ValueValidator::validate_reading(int new_reading, float confidence, int &validated_reading) {
  if (this->raw_reading_sensor_) {
    this->raw_reading_sensor_->publish_state(new_reading);
  }
  return this->validate_value_(new_reading, confidence, validated_reading);
}

// ---------------------------------------------------------------------------
// Dial-Aware Correction (USE_ANALOG_GAUGE_READER)
// ---------------------------------------------------------------------------

#if defined(USE_ANALOG_GAUGE_READER) || defined(USE_ANALOG_GAUGE_READER_RUNNER)

/**
 * @brief Subtract 1 from an integer.
 * Example: 210600 -> 210599
 */
static int dial_correct_decrement(int value) {
  if (value <= 0)
    return value;  // Can't decrement below 0
  return value - 1;
}

void ValueValidator::set_dial_fraction(float fraction) {
  // Clamp to [0.0, 1.0)
  if (fraction < 0.0f)
    fraction = 0.0f;
  if (fraction >= 1.0f)
    fraction = fraction - std::floor(fraction);
  this->dial_fraction_ = fraction;
  this->has_dial_fraction_ = true;
  if (this->debug_) {
    ESP_LOGD(TAG, "Dial fraction set: %.4f", fraction);
  }
}

void ValueValidator::clear_dial_fraction() {
  this->has_dial_fraction_ = false;
  this->dial_fraction_ = 0.0f;
}
#endif

bool ValueValidator::validate_reading(std::span<const float> digits, std::span<const float> confidences,
                                      int &validated_reading) {
  validated_reading = this->last_valid_reading_;
#if defined(USE_ANALOG_GAUGE_READER) || defined(USE_ANALOG_GAUGE_READER_RUNNER)
  const bool has_fraction = this->has_dial_fraction_;
  this->has_dial_fraction_ = false;  // A fraction belongs to one frame only
#endif
  if (digits.empty())
    return false;

  long long raw_value = 0;
  float min_confidence = 1.0f;
  for (size_t i = 0; i < digits.size(); i++) {
    if (!std::isfinite(digits[i]) || digits[i] < -0.5f)
      return this->reject_(-1, "invalid digit");
    int digit = static_cast<int>(std::round(digits[i]));
    if (digit >= 10)
      digit = 0;
    raw_value = raw_value * 10 + digit;
    if (raw_value > std::numeric_limits<int>::max())
      return this->reject_(-1, "too many digits");
    min_confidence = std::min(min_confidence, i < confidences.size() ? confidences[i] : 0.0f);
  }
  int value = static_cast<int>(raw_value);

  if (this->raw_reading_sensor_) {
    this->raw_reading_sensor_->publish_state(value);
  }

  if (this->first_reading_) {
    if (this->config_.strict_confidence_check && min_confidence < this->config_.first_reading_digit_threshold)
      return this->reject_(value, "first reading digit below threshold");
  } else {
    // Every digit that differs from the last accepted value must be confident enough.
    int remaining = this->last_valid_reading_;
    for (size_t i = digits.size(); i-- > 0;) {
      const int old_digit = remaining % 10;
      remaining /= 10;
      int digit = static_cast<int>(std::round(digits[i]));
      if (digit >= 10)
        digit = 0;
      const float confidence = i < confidences.size() ? confidences[i] : 0.0f;
      if (digit != old_digit && confidence < this->config_.per_digit_confidence_threshold)
        return this->reject_(value, "changed digit below confidence threshold");
    }
  }

  // All-identical digits are a typical model hallucination: only believe them next to the last value.
  if (this->is_hallucination_pattern(digits) &&
      (this->first_reading_ ||
       !this->within_limits_(this->last_valid_reading_, value, millis() - this->last_valid_time_))) {
    return this->reject_(value, "hallucination pattern");
  }

#if defined(USE_ANALOG_GAUGE_READER) || defined(USE_ANALOG_GAUGE_READER_RUNNER)
  const float current_fraction = this->dial_fraction_;
  // Above the high threshold the digit wheel is about to turn and may already show the next digit.
  // Never go below the last accepted value: the correction compensates a roll-over, it does not invent one.
  if (has_fraction && this->config_.enable_dial_correction && !this->first_reading_ &&
      current_fraction > this->config_.dial_correction_high_threshold && value > this->last_valid_reading_) {
    ESP_LOGD(TAG, "Dial correction: raw=%d, fraction=%.4f -> %d", value, current_fraction, value - 1);
    value--;
  }
#endif

  const bool valid = this->validate_value_(value, min_confidence, validated_reading);

  if (valid && this->validated_value_sensor_) {
#if defined(USE_ANALOG_GAUGE_READER) || defined(USE_ANALOG_GAUGE_READER_RUNNER)
    this->validated_value_sensor_->publish_state(static_cast<float>(validated_reading) + current_fraction);
#else
    this->validated_value_sensor_->publish_state(static_cast<float>(validated_reading));
#endif
  }

  return valid;
}

void ValueValidator::reset() {
  this->last_valid_reading_ = 0;
  this->first_reading_ = true;
  this->first_reading_count_ = 0;
  this->first_reading_candidate_ = -1;
  this->candidate_count_ = 0;
  this->consecutive_rejections_ = 0;
  this->publish_diagnostics_("initializing");
  ESP_LOGI(TAG, "Value validator reset");
}

void ValueValidator::set_last_valid_reading(int value) {
  this->last_valid_reading_ = value;
  this->last_valid_time_ = millis();
  this->first_reading_ = false;
  this->candidate_count_ = 0;
  this->consecutive_rejections_ = 0;
  ESP_LOGW(TAG, "Manually set last valid reading to: %d", value);
  this->save_state_();
}

void ValueValidator::set_last_valid_reading(const std::string &value) {
  if (value.empty()) {
    ESP_LOGW(TAG, "Empty string passed to set_last_valid_reading, ignoring.");
    return;
  }

  for (char c : value) {
    if (!isdigit(c)) {
      ESP_LOGE(TAG, "Invalid characters in manual value string. Only digits are allowed. Got: '%s'", value.c_str());
      return;
    }
  }

  char *end = nullptr;
  errno = 0;
  long val = strtol(value.c_str(), &end, 10);
  if (end != value.c_str() + value.length()) {
    ESP_LOGE(TAG, "Failed to parse complete manual value string: %s", value.c_str());
    return;
  }
  if (errno == ERANGE || val > std::numeric_limits<int>::max() || val < std::numeric_limits<int>::min()) {
    ESP_LOGE(TAG, "Manual value out of int range: %s", value.c_str());
    return;
  }
  this->set_last_valid_reading(static_cast<int>(val));
}

bool ValueValidator::is_hallucination_pattern(std::span<const float> digits) const {
  if (digits.size() < 2)
    return false;

  int first = static_cast<int>(std::round(digits[0]));
  bool all_identical = true;
  long long val = first;

  for (size_t i = 1; i < digits.size(); i++) {
    int d = static_cast<int>(std::round(digits[i]));
    if (d != first)
      all_identical = false;
    val = val * 10 + d;
  }

  if (!all_identical)
    return false;

  // E5: compare as long long -- a 10-digit reading (up to 9_999_999_999) overflows int.
  if (!this->first_reading_ && val == static_cast<long long>(this->last_valid_reading_)) {
    return false;
  }

  return true;
}

void ValueValidator::publish_diagnostics_(const char *state) {
  if (this->rejection_count_sensor_) {
    this->rejection_count_sensor_->publish_state(this->consecutive_rejections_);
  }
  if (this->validator_state_sensor_) {
    this->validator_state_sensor_->publish_state(state);
  }
}

void ValueValidator::save_state_() {
  if (!this->config_.persist_state || this->last_valid_reading_ < 0 ||
      this->last_valid_reading_ == this->last_saved_reading_) {
    return;
  }
  // Only remember the value once it is actually accepted, so a failed write is retried next time.
  if (this->pref_.save(&this->last_valid_reading_)) {
    // Do not wait for flash_write_interval: a reboot inside it would restore an older value.
    // The value only changes about once per meter unit, so the extra flash writes are negligible.
    global_preferences->sync();
    this->last_saved_reading_ = this->last_valid_reading_;
  } else {
    ESP_LOGW(TAG, "Failed to save persistent state (last_valid_reading = %d)", this->last_valid_reading_);
  }
}

void ValueValidator::dump_config() {
  ESP_LOGCONFIG(TAG, "Value Validator:");
  ESP_LOGCONFIG(TAG, "  Max Absolute Diff: %d", this->config_.max_absolute_diff);
  ESP_LOGCONFIG(TAG, "  Max Flow Rate: %.2f/min (margin %d)", this->config_.max_flow_rate, this->config_.flow_margin);
  ESP_LOGCONFIG(TAG, "  Allow Negative Rates: %s", YESNO(this->config_.allow_negative_rates));
  ESP_LOGCONFIG(TAG, "  Smart Validation: %s", YESNO(this->config_.enable_smart_validation));
  ESP_LOGCONFIG(TAG, "  Strict Confidence Check: %s", YESNO(this->config_.strict_confidence_check));
  ESP_LOGCONFIG(TAG, "  Per Digit Conf Threshold: %.2f", this->config_.per_digit_confidence_threshold);
  ESP_LOGCONFIG(TAG, "  Max Consecutive Rejections: %d", this->config_.max_consecutive_rejections);
  ESP_LOGCONFIG(TAG, "  Confirmation Time: %u s", static_cast<unsigned>(this->config_.confirmation_time_ms / 1000));
  ESP_LOGCONFIG(TAG, "  Small Negative Tolerance: %d", this->config_.small_negative_tolerance);
  ESP_LOGCONFIG(TAG, "  Persist State: %s", YESNO(this->config_.persist_state));
#if defined(USE_ANALOG_GAUGE_READER) || defined(USE_ANALOG_GAUGE_READER_RUNNER)
  ESP_LOGCONFIG(TAG, "  Dial Correction: %s", YESNO(this->config_.enable_dial_correction));
  if (this->config_.enable_dial_correction) {
    ESP_LOGCONFIG(TAG, "  Dial Corr High Thresh: %.2f", this->config_.dial_correction_high_threshold);
    ESP_LOGCONFIG(TAG, "  Dial Corr Low Thresh: %.2f", this->config_.dial_correction_low_threshold);
  }
#endif
}

}  // namespace value_validator
}  // namespace esphome
