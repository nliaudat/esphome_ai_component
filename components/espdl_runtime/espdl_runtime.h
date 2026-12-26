#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ESPDL_RUNTIME

#include "esphome/components/tflite_output_processor/output_processor.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/optional.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace dl {
class Model;
class TensorBase;
}  // namespace dl

namespace esphome::espdl_runtime {

using tflite_output_processor::OutputProcessing;
using tflite_output_processor::ProcessedOutput;

// The types below have the names and members of their tflite_micro_runtime
// counterparts, so a consumer can be built against either runtime.

/// Memory the loaded model holds. ESP-DL has no tensor arena, so these are the
/// heap bytes taken by load_model().
struct ArenaStats {
  size_t total_size{0};
  size_t used_bytes{0};
  size_t wasted_bytes{0};
  float efficiency{0.0f};
};

/// Type of the buffer run_inference() takes, not of the model's tensor.
enum class InputType : uint8_t {
  INPUT_TYPE_UNKNOWN,  // no model loaded
  INPUT_TYPE_UINT8,
  INPUT_TYPE_INT8,
  INPUT_TYPE_FLOAT32,
};

/// IMAGE (NHWC) input spec, filled only by a loaded model.
struct ModelSpec {
  int input_width{0};
  int input_height{0};
  int input_channels{0};
  InputType input_type{InputType::INPUT_TYPE_UNKNOWN};
};

/// @brief Loads an ESP-DL model from flash and classifies uint8 images with it.
class EspdlRuntime : public Component {
 public:
  EspdlRuntime();
  ~EspdlRuntime();

  void setup() override;
  void dump_config() override;

  /// @param data 16-byte aligned .espdl file in flash.
  void set_model(const uint8_t *data, size_t size) {
    this->model_data_ = data;
    this->model_length_ = size;
  }
  void set_input_scale(float scale) { this->input_scale_ = scale; }
  void set_output_processing(OutputProcessing mode) { this->output_processing_ = mode; }
  void set_scale_factor(float factor) { this->scale_factor_ = factor; }
  void set_max_internal_size(int size) { this->max_internal_size_ = size; }
  void set_param_copy(bool copy) { this->param_copy_ = copy; }
  void set_debug(bool debug) { this->debug_ = debug; }

  bool load_model();
  bool unload_model(bool reset_config = false);
  bool is_model_loaded() const { return this->model_ != nullptr; }

  /// @param src_data Interleaved uint8 pixels, width * height * channels bytes.
  /// @return nullopt (logged) on failure.
  optional<ProcessedOutput> run_inference(const uint8_t *src_data, size_t src_size);

  ModelSpec get_model_spec() const { return this->spec_; }
  int get_input_width() const { return this->spec_.input_width; }
  int get_input_height() const { return this->spec_.input_height; }
  int get_input_channels() const { return this->spec_.input_channels; }

  size_t get_tensor_arena_size() const { return this->heap_used_; }
  size_t get_tensor_arena_size_actual() const { return this->heap_used_; }
  size_t get_arena_used_bytes() const { return this->heap_used_; }
  size_t get_model_size_bytes() const { return this->model_length_; }
  ArenaStats get_arena_stats() const;
  void report_memory_status();

#ifdef USE_TFLITE_MODEL_DEBUG
  /// The parameter sweep is a TFLite tool; this only says so.
  void debug_test_parameters(const std::vector<std::vector<uint8_t>> &zone_data);
#endif

 protected:
  bool prepare_tensors_();
  void release_();

  const uint8_t *model_data_{nullptr};
  size_t model_length_{0};
  std::unique_ptr<dl::Model> model_;
  dl::TensorBase *input_{nullptr};   // owned by model_
  dl::TensorBase *output_{nullptr};  // owned by model_
  ModelSpec spec_{};
  size_t input_size_{0};
  size_t heap_used_{0};
  /// Quantized value of each pixel value, for the input tensor's exponent
  std::array<int16_t, 256> input_lut_{};
  std::vector<float> scores_;
  float input_scale_{1.0f / 255.0f};
  float scale_factor_{1.0f};
  int max_internal_size_{0};
  OutputProcessing output_processing_{OutputProcessing::OUTPUT_PROCESSING_ARGMAX};
  bool param_copy_{true};
  bool debug_{false};
  /// Serializes load, unload and inference
  Mutex mutex_;
};

}  // namespace esphome::espdl_runtime

#endif  // USE_ESPDL_RUNTIME
