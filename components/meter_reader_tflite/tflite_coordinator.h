#pragma once

#include "esphome/core/defines.h"

#ifdef USE_METER_READER_TFLITE

#include "esphome/core/component.h"
#include "esphome/components/esp32_camera/esp32_camera.h"
#include "esphome/components/esp32_camera_utils/image_processor.h"
#ifdef USE_METER_READER_ESPDL
#include "esphome/components/espdl_runtime/espdl_runtime.h"
#else
#include "esphome/components/tflite_micro_runtime/tflite_micro_runtime.h"
#endif
#include <memory>
#include <string>
#include <vector>
#include <mutex>
#include <span>

namespace esphome {
namespace meter_reader_tflite {

// One build uses one runtime.
#ifdef USE_METER_READER_ESPDL
using ModelRuntime = esphome::espdl_runtime::EspdlRuntime;

// ESPHome's ESP-DL runtime has no tensor arena and describes only the image size.
// These are the parts of the TFLite runtime's types the meter needs.
enum class InputType : uint8_t { INPUT_TYPE_UNKNOWN, INPUT_TYPE_UINT8, INPUT_TYPE_INT8, INPUT_TYPE_FLOAT32 };

/// The crops the meter has to produce: espdl_image takes an RGB888 frame whatever
/// the model's channel count, and normalizes and quantizes it itself.
struct ModelSpec {
  int input_width{0};
  int input_height{0};
  int input_channels{0};
  InputType input_type{InputType::INPUT_TYPE_UNKNOWN};
};

struct ArenaStats {
  size_t total_size{0};
  size_t used_bytes{0};
  size_t wasted_bytes{0};
  float efficiency{0.0f};
};
#else
using ModelRuntime = esphome::tflite_micro_runtime::TFLiteMicroHelper;
using esphome::tflite_micro_runtime::ArenaStats;
using esphome::tflite_micro_runtime::InputType;
using esphome::tflite_micro_runtime::ModelSpec;
#endif

/**
 * @brief Domain-specific model coordinator for image zone inference.
 *
 * Holds a reference to a TFLiteMicroHelper instance (owned and configured by
 * the tflite_micro_runtime component's __init__.py, one instance per model).
 * This layer handles only the zone-based image inference pattern specific to
 * meter reading: it never loads, configures or unloads a model on its own.
 */
class TFLiteCoordinator {
 public:
  struct InferenceResult {
    float value;
    float confidence;
    bool success;
  };

  /// @brief Set a reference to an externally-owned, already-configured TFLiteMicroHelper.
  void set_tflite(ModelRuntime *tflite) { this->tflite_ = tflite; }

  /// @brief Make sure the referenced model is loaded (setup() already does it for image models).
  [[nodiscard]] bool load_model();
  /// @brief Unload the referenced model (and its arena).
  /// @param reset_config If true, also reset the runtime's model configuration to
  ///   defaults. Use when switching to a *different* model.
  void unload_model(bool reset_config = false);
  [[nodiscard]] bool is_model_loaded() const;

  // -- Enum mapping for esp32_camera_utils ---------------------------
  /// @brief Map the runtime's input type onto esp32_camera_utils::ImageProcessorInputType.
  static int to_processor_input_type(InputType input_type);
  /// @brief ImageProcessorConfig::input_order for a model input.
  /// The runtime no longer describes channel order, so the caller states it.
  static std::string to_input_order_name(int input_channels);

  // -- Accessors (delegate to the referenced TFLiteMicroHelper) ------
  int get_input_width() const { return this->get_model_spec().input_width; }
  int get_input_height() const { return this->get_model_spec().input_height; }
  int get_input_channels() const { return this->get_model_spec().input_channels; }
  /// @brief Input spec of the loaded model; all defaults when none is loaded. Main loop only.
  ModelSpec get_model_spec() const;

  // Memory figures. ESPHome's ESP-DL runtime reports none, so they are zero there.
#ifdef USE_METER_READER_ESPDL
  size_t get_tensor_arena_size() const { return 0; }
  size_t get_tensor_arena_size_actual() const { return 0; }
  size_t get_model_size_bytes() const { return 0; }
  size_t get_arena_used_bytes() const { return 0; }
  size_t get_arena_peak_bytes() const { return 0; }
  ArenaStats get_arena_stats() const { return {}; }
  void report_memory_status() {}
#else
  size_t get_tensor_arena_size() const {
    const auto *t = this->tflite_;
    return t ? t->get_tensor_arena_size() : 0;
  }
  size_t get_tensor_arena_size_actual() const {
    const auto *t = this->tflite_;
    return t ? t->get_tensor_arena_size_actual() : 0;
  }
  size_t get_model_size_bytes() const {
    const auto *t = this->tflite_;
    return t ? t->get_model_size_bytes() : 0;
  }
  size_t get_arena_used_bytes() const {
    const auto *t = this->tflite_;
    return t ? t->get_arena_used_bytes() : 0;
  }
  size_t get_arena_peak_bytes() const {
    const auto *t = this->tflite_;
    return t ? t->get_arena_stats().used_bytes : 0;
  }
  ArenaStats get_arena_stats() const {
    const auto *t = this->tflite_;
    return t ? t->get_arena_stats() : ArenaStats{};
  }
  void report_memory_status() {
    auto *t = this->tflite_;
    if (t)
      t->report_memory_status();
  }
#endif
#ifdef USE_TFLITE_MODEL_DEBUG
  void debug_test_parameters(const std::vector<std::vector<uint8_t>> &zone_data);
#endif

  // -- Domain-specific: Zone-based inference -------------------------
  using ProcessResult = esphome::esp32_camera_utils::ImageProcessor::ProcessResult;
  std::vector<InferenceResult> run_inference(std::span<const ProcessResult> processed_zones);

 private:
  bool process_model_result(const ProcessResult &result, float *value, float *confidence);

  // Externally owned runtime (tflite_micro_runtime or espdl_image)
  ModelRuntime *tflite_{nullptr};
  mutable std::mutex model_mutex_;
  // Read without model_mutex_, which the inference task holds while it runs.
  mutable ModelSpec model_spec_{};
};

}  // namespace meter_reader_tflite
}  // namespace esphome

#endif  // USE_METER_READER_TFLITE
