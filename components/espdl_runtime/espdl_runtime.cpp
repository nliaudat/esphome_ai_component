#include "espdl_runtime.h"

#ifdef USE_ESPDL_RUNTIME

#include "dl_model_base.hpp"
#include "esphome/core/log.h"

#include <esp_heap_caps.h>

#include <algorithm>
#include <cmath>

namespace esphome::espdl_runtime {

static const char *const TAG = "espdl_runtime";

/// More scores than a classifier has; larger outputs are refused.
static constexpr int MAX_CLASSES = 1024;

// Defined here, where dl::Model is complete.
EspdlRuntime::EspdlRuntime() = default;
EspdlRuntime::~EspdlRuntime() = default;

void EspdlRuntime::setup() {
  if (!this->load_model())
    this->mark_failed();
}

bool EspdlRuntime::load_model() {
  LockGuard lock(this->mutex_);
  if (this->model_ != nullptr)
    return true;
  if (this->model_data_ == nullptr) {
    ESP_LOGE(TAG, "No model set");
    return false;
  }

  const size_t free_before = heap_caps_get_free_size(MALLOC_CAP_8BIT);
  this->model_ = std::make_unique<dl::Model>(
      reinterpret_cast<const char *>(this->model_data_), fbs::MODEL_LOCATION_IN_FLASH_RODATA, this->max_internal_size_,
      dl::MEMORY_MANAGER_GREEDY, nullptr, this->param_copy_);
  if (!this->prepare_tensors_()) {
    this->release_();
    return false;
  }
  const size_t free_after = heap_caps_get_free_size(MALLOC_CAP_8BIT);
  this->heap_used_ = free_before > free_after ? free_before - free_after : 0;
  ESP_LOGI(TAG, "Model loaded: input %dx%dx%d, %zu classes, %zu bytes of heap", this->spec_.input_width,
           this->spec_.input_height, this->spec_.input_channels, this->scores_.size(), this->heap_used_);
  if (this->debug_)
    this->model_->profile();
  return true;
}

bool EspdlRuntime::prepare_tensors_() {
  // A model that failed to load has no tensors.
  if (this->model_->get_inputs().size() != 1 || this->model_->get_outputs().size() != 1) {
    ESP_LOGE(TAG, "Model did not load, or does not have one input and one output");
    return false;
  }
  this->input_ = this->model_->get_inputs().begin()->second;
  this->output_ = this->model_->get_outputs().begin()->second;

  const auto &shape = this->input_->shape;
  if (shape.size() != 4 || shape[0] != 1 || shape[1] <= 0 || shape[2] <= 0 || (shape[3] != 1 && shape[3] != 3)) {
    ESP_LOGE(TAG, "Model input is not a 1xHxWxC image with 1 or 3 channels");
    return false;
  }
  const auto dtype = this->input_->dtype;
  if (dtype != dl::DATA_TYPE_INT8 && dtype != dl::DATA_TYPE_INT16) {
    ESP_LOGE(TAG, "Model input must be int8 or int16, got %s", this->input_->get_dtype_string());
    return false;
  }
  const int classes = this->output_->get_size();
  if (classes <= 0 || classes > MAX_CLASSES) {
    ESP_LOGE(TAG, "Unsupported number of classes: %d", classes);
    return false;
  }
  const auto out_type = this->output_->dtype;
  if (out_type != dl::DATA_TYPE_FLOAT && out_type != dl::DATA_TYPE_INT8 && out_type != dl::DATA_TYPE_INT16) {
    ESP_LOGE(TAG, "Unsupported output type: %s", this->output_->get_dtype_string());
    return false;
  }

  // A tensor holds round(value * 2^-exponent).
  const float steps = std::ldexp(this->input_scale_, -this->input_->get_exponent());
  const long low = dtype == dl::DATA_TYPE_INT8 ? INT8_MIN : INT16_MIN;
  const long high = dtype == dl::DATA_TYPE_INT8 ? INT8_MAX : INT16_MAX;
  for (int i = 0; i < 256; i++)
    this->input_lut_[i] = static_cast<int16_t>(std::clamp(std::lround(i * steps), low, high));

  // The dimensions come from the model file: do not let their product wrap.
  const auto height = static_cast<size_t>(shape[1]);
  const auto width = static_cast<size_t>(shape[2]);
  const auto channels = static_cast<size_t>(shape[3]);
  if (height > SIZE_MAX / width || height * width > SIZE_MAX / channels) {
    ESP_LOGE(TAG, "Model input is too large");
    return false;
  }
  this->input_size_ = height * width * channels;
  this->scores_.assign(classes, 0.0f);
  this->spec_ = {shape[2], shape[1], shape[3], InputType::INPUT_TYPE_UINT8};
  return true;
}

void EspdlRuntime::release_() {
  this->input_ = nullptr;
  this->output_ = nullptr;
  this->model_.reset();
  this->spec_ = {};
  this->input_size_ = 0;
  this->heap_used_ = 0;
  this->scores_.clear();
  this->scores_.shrink_to_fit();
}

bool EspdlRuntime::unload_model(bool reset_config) {
  // The configuration comes from YAML and is kept for the next load.
  LockGuard lock(this->mutex_);
  this->release_();
  return true;
}

optional<ProcessedOutput> EspdlRuntime::run_inference(const uint8_t *src_data, size_t src_size) {
  LockGuard lock(this->mutex_);
  if (this->model_ == nullptr) {
    ESP_LOGE(TAG, "Model not loaded");
    return {};
  }
  if (src_data == nullptr || src_size != this->input_size_) {
    ESP_LOGE(TAG, "Input size mismatch: got %zu bytes, model needs %zu", src_size, this->input_size_);
    return {};
  }

  // Refilled on every run: ESP-DL may reuse the input memory for later layers.
  if (this->input_->dtype == dl::DATA_TYPE_INT8) {
    auto *input = this->input_->get_element_ptr<int8_t>();
    for (size_t i = 0; i < src_size; i++)
      input[i] = static_cast<int8_t>(this->input_lut_[src_data[i]]);
  } else {
    auto *input = this->input_->get_element_ptr<int16_t>();
    for (size_t i = 0; i < src_size; i++)
      input[i] = this->input_lut_[src_data[i]];
  }

  this->model_->run();

  const int classes = static_cast<int>(this->scores_.size());
  const float scale = std::ldexp(1.0f, this->output_->get_exponent());
  if (this->output_->dtype == dl::DATA_TYPE_FLOAT) {
    const auto *output = this->output_->get_element_ptr<float>();
    std::copy_n(output, classes, this->scores_.data());
  } else if (this->output_->dtype == dl::DATA_TYPE_INT8) {
    const auto *output = this->output_->get_element_ptr<int8_t>();
    for (int i = 0; i < classes; i++)
      this->scores_[i] = output[i] * scale;
  } else {
    const auto *output = this->output_->get_element_ptr<int16_t>();
    for (int i = 0; i < classes; i++)
      this->scores_[i] = output[i] * scale;
  }

  const ProcessedOutput result = tflite_output_processor::process_output(
      this->scores_.data(), classes, this->output_processing_, this->scale_factor_, this->debug_);
  if (!result.valid)
    return {};
  return result;
}

ArenaStats EspdlRuntime::get_arena_stats() const {
  return {this->heap_used_, this->heap_used_, 0, this->heap_used_ > 0 ? 100.0f : 0.0f};
}

void EspdlRuntime::report_memory_status() {
  ESP_LOGI(TAG, "Model %zu bytes in flash, %zu bytes of heap", this->model_length_, this->heap_used_);
}

#ifdef USE_TFLITE_MODEL_DEBUG
void EspdlRuntime::debug_test_parameters(const std::vector<std::vector<uint8_t>> &zone_data) {
  ESP_LOGW(TAG, "The model parameter sweep is not available for ESP-DL models");
}
#endif

void EspdlRuntime::dump_config() {
  ESP_LOGCONFIG(TAG,
                "ESP-DL Runtime:\n"
                "  Model size: %zu bytes\n"
                "  Loaded: %s\n"
                "  Input: %dx%dx%d\n"
                "  Heap used: %zu bytes",
                this->model_length_, YESNO(this->is_model_loaded()), this->spec_.input_width, this->spec_.input_height,
                this->spec_.input_channels, this->heap_used_);
}

}  // namespace esphome::espdl_runtime

#endif  // USE_ESPDL_RUNTIME
