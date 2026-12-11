#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ESP32

#include "esphome/components/tflite_audio/tflite_audio.h"

#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"

#include <string>
#include <utility>
#include <vector>

/// Wake word detection with micro_wake_word's YAML and model manifests, on tflite_audio and the shared runtime.
///
/// Each model, and the voice activity model that gates them, is a tflite_audio detector; one tflite_audio engine
/// captures the audio and computes the features for all of them. A separate component from ESPHome's
/// micro_wake_word, so voice_assistant starts from an on_wake_word_detected automation, not its micro_wake_word link.
namespace esphome::tflite_wake_word {

/// A detection, for C++ callbacks. The string pointers are only valid during the call.
struct DetectionEvent {
  const std::string *wake_word;
  const std::string *id;
  uint8_t max_probability;
  uint8_t average_probability;
  uint8_t probability_cutoff;
};

/// One wake word, on top of the detector that runs its model.
class WakeWordModel {
 public:
  /// @param default_enabled The enabled state on first boot; later boots restore the saved state.
  /// @param internal_only Left out of get_wake_words(); its enabled state is not saved.
  WakeWordModel(const std::string &id, tflite_audio::TFLiteAudio *detector, const std::string &wake_word,
                bool default_enabled, bool internal_only);

  const std::string &get_id() const { return this->id_; }
  const std::string &get_wake_word() const { return this->wake_word_; }

  void add_trained_language(const std::string &language) { this->trained_languages_.push_back(language); }
  const std::vector<std::string> &get_trained_languages() const { return this->trained_languages_; }

  /// Enable the model and save the state to flash. It listens while detection runs.
  void enable();
  /// Disable the model and save the state to flash.
  void disable();
  bool is_enabled() const { return this->enabled_; }

  bool get_internal_only() const { return this->internal_only_; }

  // Quantized probability cutoffs mapping 0.0 - 1.0 to 0 - 255
  uint8_t get_default_probability_cutoff() const { return this->default_probability_cutoff_; }
  uint8_t get_probability_cutoff() const { return this->detector_->get_probability_cutoff(); }
  void set_probability_cutoff(uint8_t cutoff) { this->detector_->set_probability_cutoff(cutoff); }

  tflite_audio::TFLiteAudio *get_detector() const { return this->detector_; }

 protected:
  friend class TFLiteWakeWord;

  tflite_audio::TFLiteAudio *detector_;
  std::string id_;
  std::string wake_word_;
  std::vector<std::string> trained_languages_;
  ESPPreferenceObject pref_;
  uint8_t default_probability_cutoff_;
  bool enabled_;
  bool internal_only_;
  bool listening_{false};  // what was last asked of the detector
};

class TFLiteWakeWord final : public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_CONNECTION; }

  void start();
  void stop();

  /// True from start() until every detector has stopped.
  bool is_running() const;

  void set_stop_after_detection(bool stop_after_detection) { this->stop_after_detection_ = stop_after_detection; }

  Trigger<std::string> *get_wake_word_detected_trigger() { return &this->wake_word_detected_trigger_; }

  /// The event's string pointers are only valid during the call.
  template<typename F> void add_on_wake_word_detected_callback(F &&callback) {
    this->wake_word_detected_callback_.add(std::forward<F>(callback));
  }

  void add_wake_word_model(WakeWordModel *model) { this->wake_word_models_.push_back(model); }

  /// Returns the wake word model with the given id, or nullptr if none matches.
  WakeWordModel *get_model_by_id(const std::string &model_id);

#ifdef USE_TFLITE_WAKE_WORD_VAD
  void set_vad_model(tflite_audio::TFLiteAudio *vad_model) { this->vad_model_ = vad_model; }

  /// Whether the voice activity model currently hears speech.
  bool get_vad_state() { return this->vad_model_->is_above_cutoff(); }

  /// A disabled VAD model stops listening and lets every detection through.
  void set_vad_enabled(bool enabled) { this->vad_enabled_ = enabled; }
#endif

  /// The wake words that are not internal, to list or to enable and disable from a lambda.
  std::vector<WakeWordModel *> get_wake_words();

 protected:
  /// Start or stop each detector to match start()/stop() and the enabled models.
  void sync_detectors_();
  void on_detection_(WakeWordModel *model, uint8_t average, uint8_t maximum);

  Trigger<std::string> wake_word_detected_trigger_;
  CallbackManager<void(const DetectionEvent &)> wake_word_detected_callback_;
  std::vector<WakeWordModel *> wake_word_models_;

#ifdef USE_TFLITE_WAKE_WORD_VAD
  tflite_audio::TFLiteAudio *vad_model_{nullptr};
  bool vad_enabled_{true};
  bool vad_listening_{false};
#endif

  // The last start() or stop() request
  bool want_running_{false};
  bool stop_after_detection_{true};
};

}  // namespace esphome::tflite_wake_word

#endif  // USE_ESP32
