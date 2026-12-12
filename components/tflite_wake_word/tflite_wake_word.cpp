#include "tflite_wake_word.h"

#ifdef USE_ESP32

#include "esphome/core/log.h"

namespace esphome::tflite_wake_word {

ESPHOME_LOG_TAG(TAG, "tflite_wake_word");

WakeWordModel::WakeWordModel(const std::string &id, tflite_audio::TFLiteAudio *detector, const std::string &wake_word,
                             bool default_enabled, bool internal_only)
    : detector_(detector),
      id_(id),
      wake_word_(wake_word),
      default_probability_cutoff_(detector->get_probability_cutoff()),
      enabled_(default_enabled),
      internal_only_(internal_only) {
  // The same key as ESPHome's micro_wake_word, so a saved choice survives moving a model from it.
  this->pref_ = global_preferences->make_preference<bool>(fnv1_hash(id));
  bool enabled;
  if (this->pref_.load(&enabled))
    this->enabled_ = enabled;
}

void WakeWordModel::enable() {
  this->enabled_ = true;
  if (!this->internal_only_)
    this->pref_.save(&this->enabled_);
}

void WakeWordModel::disable() {
  this->enabled_ = false;
  if (!this->internal_only_)
    this->pref_.save(&this->enabled_);
}

void TFLiteWakeWord::setup() {
  for (WakeWordModel *model : this->wake_word_models_) {
    model->get_detector()->add_on_detection_callback(
        [this, model](uint8_t average, uint8_t maximum) { this->on_detection_(model, average, maximum); });
  }
}

void TFLiteWakeWord::dump_config() {
  ESP_LOGCONFIG(TAG,
                "TFLite Wake Word:\n"
                "  Stop after detection: %s\n"
                "  models:",
                YESNO(this->stop_after_detection_));
  for (WakeWordModel *model : this->wake_word_models_) {
    ESP_LOGCONFIG(TAG,
                  "    - Wake Word: %s\n"
                  "      Id: %s\n"
                  "      Probability cutoff: %.2f\n"
                  "      Enabled: %s%s",
                  model->get_wake_word().c_str(), model->get_id().c_str(), model->get_probability_cutoff() / 255.0f,
                  YESNO(model->is_enabled()), model->get_internal_only() ? " (internal)" : "");
  }
#ifdef USE_TFLITE_WAKE_WORD_VAD
  ESP_LOGCONFIG(TAG,
                "  VAD model:\n"
                "    Probability cutoff: %.2f",
                this->vad_model_->get_probability_cutoff() / 255.0f);
#endif
}

void TFLiteWakeWord::start() {
  if (this->is_failed()) {
    ESP_LOGW(TAG, "Wake word component is marked as failed. Please check setup logs");
    return;
  }
  if (this->want_running_) {
    ESP_LOGW(TAG, "Wake word detection is already running");
    return;
  }
  ESP_LOGD(TAG, "Starting wake word detection");
  this->want_running_ = true;
}

void TFLiteWakeWord::stop() {
  if (!this->want_running_)
    return;
  ESP_LOGD(TAG, "Stopping wake word detection");
  this->want_running_ = false;
}

bool TFLiteWakeWord::is_running() const {
  if (this->want_running_)
    return true;
  for (const WakeWordModel *model : this->wake_word_models_) {
    if (model->get_detector()->is_running())
      return true;
  }
#ifdef USE_TFLITE_WAKE_WORD_VAD
  if (this->vad_model_->is_running())
    return true;
#endif
  return false;
}

// Enabling, disabling, start() and stop() only record what is wanted. The detectors follow here, on the main loop,
// and the engine loads or unloads their models on its task.
void TFLiteWakeWord::loop() {
  this->sync_detectors_();
  // A detector that failed stopped itself. Every model waits for the voice activity model, so any failure ends this
  // run, and an explicit start() tries again.
  bool failed = false;
#ifdef USE_TFLITE_WAKE_WORD_VAD
  failed = this->vad_listening_ && this->vad_model_->has_failed();
#endif
  for (const WakeWordModel *model : this->wake_word_models_)
    failed = failed || (model->listening_ && model->get_detector()->has_failed());
  if (failed) {
    ESP_LOGE(TAG, "A model failed, stopping detection");
    this->stop();
    this->sync_detectors_();
  }
}

void TFLiteWakeWord::sync_detectors_() {
  for (WakeWordModel *model : this->wake_word_models_) {
    const bool listen = this->want_running_ && model->is_enabled();
    if (listen == model->listening_)
      continue;
    model->listening_ = listen;
    if (listen) {
      model->get_detector()->start();
    } else {
      model->get_detector()->stop();
    }
  }
#ifdef USE_TFLITE_WAKE_WORD_VAD
  const bool vad_listen = this->want_running_ && this->vad_enabled_;
  if (vad_listen != this->vad_listening_) {
    this->vad_listening_ = vad_listen;
    if (vad_listen) {
      this->vad_model_->start();
    } else {
      this->vad_model_->stop();
    }
  }
#endif
}

void TFLiteWakeWord::on_detection_(WakeWordModel *model, uint8_t average, uint8_t maximum) {
  if (!this->want_running_ || !model->is_enabled())
    return;  // a detection from a slice taken before stop() or disable_model()
  const DetectionEvent event{&model->wake_word_, &model->id_, maximum, average, model->get_probability_cutoff()};
  this->wake_word_detected_callback_.call(event);
  // Before the automation, so that it can start detection again.
  if (this->stop_after_detection_)
    this->stop();
  this->wake_word_detected_trigger_.trigger(model->get_wake_word());
}

WakeWordModel *TFLiteWakeWord::get_model_by_id(const std::string &model_id) {
  for (WakeWordModel *model : this->wake_word_models_) {
    if (model->get_id() == model_id)
      return model;
  }
  return nullptr;
}

std::vector<WakeWordModel *> TFLiteWakeWord::get_wake_words() {
  std::vector<WakeWordModel *> external_wake_word_models;
  for (WakeWordModel *model : this->wake_word_models_) {
    if (!model->get_internal_only())
      external_wake_word_models.push_back(model);
  }
  return external_wake_word_models;
}

}  // namespace esphome::tflite_wake_word

#endif  // USE_ESP32
