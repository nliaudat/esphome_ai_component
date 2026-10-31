#pragma once

#include "esphome/core/component.h"
#include "esphome/components/camera/camera.h"
// #include "esphome/components/esp32_camera/esp32_camera.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/button/button.h"
#include "esphome/components/light/light_state.h"
#include "esphome/components/globals/globals_component.h"
#include "esphome/core/helpers.h"

// Coordinators
#include "tflite_coordinator.h"
#include "camera_coordinator.h"
#include "flashlight_coordinator.h"
#include "debug_coordinator.h"

// Include Value Validator Coordinator
#include "value_validator_coordinator.h"

#ifdef USE_DATA_COLLECTOR
#include "esphome/components/data_collector/data_collector.h"
#endif

#include "esphome/components/esp32_camera_utils/crop_zone_handler.h"
#include "esphome/components/esp32_camera_utils/esp32_camera_utils.h"

#ifdef USE_WEB_SERVER
#include "esphome/components/web_server_base/web_server_base.h"
#endif

#include <memory>
#include <vector>
#include <string>
#include <atomic>
#include <mutex>

// FreeDeleter for PSRAM/internal RAM buffers (shared with value_validator pattern)
struct FreeDeleter {
  void operator()(uint8_t *p) const { free(p); }
};

// Check for Dual Core capability
#if !defined(CONFIG_FREERTOS_UNICORE) && (portNUM_PROCESSORS > 1)
#define SUPPORT_DOUBLE_BUFFERING
#endif

#ifdef SUPPORT_DOUBLE_BUFFERING
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#endif

#include "esphome/core/defines.h"

#ifdef USE_METER_READER_TFLITE

namespace esphome {
namespace meter_reader_tflite {

class MeterReaderTFLite : public PollingComponent, public camera::CameraImageReader, public camera::CameraListener {
 public:
  void setup() override;
  void update() override;
  void loop() override;
  void dump_config() override;
  ~MeterReaderTFLite() override;

  float get_setup_priority() const override { return setup_priority::LATE; }

  // CameraListener
  void on_camera_image(const std::shared_ptr<camera::CameraImage> &image) override;

  // CameraImageReader
  void set_image(std::shared_ptr<camera::CameraImage> image) override {};
  size_t available() const override { return 0; };
  uint8_t *peek_data_buffer() override { return nullptr; };
  void consume_data(size_t consumed) override {};
  void return_image() override {};

  // Config Setters (Delegated)
  void set_confidence_threshold(float threshold) { this->confidence_threshold_ = threshold; }

  // New mode: set a reference to an externally-managed TFLiteMicroHelper
  void set_tflite(tflite_micro_helper::TFLiteMicroHelper *tflite) { this->tflite_coord_.set_tflite(tflite); }

  // Legacy mode: set model data directly
  void set_tensor_arena_size(size_t size_bytes);        // -> TFLite
  void set_model(const uint8_t *model, size_t length);  // -> TFLite

  // Dynamic model config setters (delegated to TFLiteCoordinator)
  void set_input_type(const std::string &t) { this->tflite_coord_.set_input_type(t); }
  void set_input_channels(int c) { this->tflite_coord_.set_input_channels(c); }
  void set_input_width(int w) { this->tflite_coord_.set_input_width(w); }
  void set_input_height(int h) { this->tflite_coord_.set_input_height(h); }
  void set_output_processing(const std::string &p) { this->tflite_coord_.set_output_processing(p); }
  void set_scale_factor(float f) { this->tflite_coord_.set_scale_factor(f); }
  void set_input_order(const std::string &o) { this->tflite_coord_.set_input_order(o); }
  void set_normalize(bool n) { this->tflite_coord_.set_normalize(n); }
  void set_invert(bool i) { this->tflite_coord_.set_invert(i); }

  void set_value_sensor(sensor::Sensor *sensor) { this->value_sensor_ = sensor; }
  void set_confidence_sensor(sensor::Sensor *sensor) { this->confidence_sensor_ = sensor; }

  // Set Validator (External)
#ifdef USE_VALUE_VALIDATOR
  void set_validator(value_validator::ValueValidator *v) { this->validation_coord_.set_validator(v); }
#endif

  void set_crop_zones(const std::string &zones_json);
  void set_crop_zones_global(globals::GlobalsComponent<std::string> *global_var) {
    this->crop_zone_handler_.set_crop_zones_global(global_var);
  }

  void set_camera_image_format(int width, int height, const std::string &pixel_format);  // -> CameraCoord & TFLite
  void set_camera(camera::Camera *camera);                                               // -> CameraCoord

  sensor::Sensor *get_value_sensor() const { return value_sensor_; }
  sensor::Sensor *get_confidence_sensor() const { return confidence_sensor_; }

  void set_model_config(const std::string &model_type);              // -> TFLite
  void set_rotation(float rotation) { this->rotation_ = rotation; }  // Storage, passed to TFLite late

  void set_generate_preview(bool generate);
  void set_show_crop_areas(bool show) { this->show_crop_areas_ = show; }

  void take_preview_image();
  void capture_preview();
  std::shared_ptr<camera::CameraImage> get_preview_image();

 protected:
  void update_preview_image(std::shared_ptr<camera::CameraImage> image);
  std::shared_ptr<camera::CameraImage> last_preview_image_{nullptr};
  std::mutex preview_mutex_;
  std::atomic<bool> request_preview_{false};

 public:
  // Debug/Reporting
  static void register_service(MeterReaderTFLite *comp) { comp->print_debug_info(); }
  void print_debug_info();

  // Validation
  void set_frame_request_timeout(uint32_t ms) { this->frame_request_timeout_ms_ = ms; }
  void set_high_confidence_threshold(float threshold) { this->high_confidence_threshold_ = threshold; }
  void set_last_valid_value(float value);
  void set_last_valid_value(const std::string &value);

  // Pause
  void set_pause_processing(bool pause) { this->pause_processing_.store(pause); }
  bool get_pause_processing() const { return this->pause_processing_.load(); }

  // Overrides
  void set_update_interval(uint32_t ms);

  // Flashlight
  void set_flash_light(light::LightState *flash_light);
#ifdef USE_FLASH_LIGHT_CONTROLLER
  void set_flash_controller(flash_light_controller::FlashLightController *controller);
#endif
  void set_flash_pre_time(uint32_t ms);
  void set_flash_post_time(uint32_t ms);
  void force_flash_inference();  // Service
  void set_enable_flash_calibration(bool enable) { this->enable_flash_calibration_ = enable; }

  // Calibration
  void start_flash_calibration();
  void update_calibration(float confidence);
  bool is_calibrating() const { return this->calibration_.state != FlashCalibrationHandler::IDLE; }

  // Window Control
  void set_camera_window_offset_x(int x);
  void set_camera_window_offset_y(int y);
  void set_camera_window_width(int w);
  void set_camera_window_height(int h);
  void set_camera_window_configured(bool c);

  bool reset_camera_window();
  bool set_camera_window(int offset_x, int offset_y, int width, int height);

  // Logs
  void set_inference_logs(text_sensor::TextSensor *sensor) { this->inference_logs_ = sensor; }
  void set_main_logs(text_sensor::TextSensor *main_logs) { this->main_logs_ = main_logs; }

  void set_esp32_camera_utils(esp32_camera_utils::Esp32CameraUtils *utils) { this->esp32_camera_utils_ = utils; }

#ifdef USE_DATA_COLLECTOR
  void set_data_collector(data_collector::DataCollector *collector) { this->data_collector_ = collector; }
  void set_collect_low_confidence(bool collect) { this->collect_low_confidence_ = collect; }
  void set_collect_min_global_confidence(float min_conf) { this->collect_min_global_confidence_ = min_conf; }
  void set_collect_min_digit_confidence(float min_conf) { this->collect_min_digit_confidence_ = min_conf; }
#endif

  // Dynamic Resource Management
  void unload_resources();
  void reload_resources();
  void set_unload_button(button::Button *b) { this->unload_button_ = b; }
  void set_reload_button(button::Button *b) { this->reload_button_ = b; }

#ifdef DEBUG_METER_READER_MEMORY
  void set_tensor_arena_size_sensor(sensor::Sensor *s) { this->tensor_arena_size_sensor_ = s; }
  void set_tensor_arena_used_sensor(sensor::Sensor *s) { this->tensor_arena_used_sensor_ = s; }
  void set_process_free_heap_sensor(sensor::Sensor *s) { this->process_free_heap_sensor_ = s; }
  void set_process_free_psram_sensor(sensor::Sensor *s) { this->process_free_psram_sensor_ = s; }
  void set_pool_job_efficiency_sensor(sensor::Sensor *s) { this->pool_job_efficiency_sensor_ = s; }
  void set_pool_result_efficiency_sensor(sensor::Sensor *s) { this->pool_result_efficiency_sensor_ = s; }
  void set_arena_efficiency_sensor(sensor::Sensor *s) { this->arena_efficiency_sensor_ = s; }
  void set_heap_fragmentation_sensor(sensor::Sensor *s) { this->heap_fragmentation_sensor_ = s; }
  void set_debug_memory_enabled(bool enabled) { this->debug_memory_enabled_ = enabled; }
#endif

  void set_total_inference_time_sensor(sensor::Sensor *s) { this->total_inference_time_sensor_ = s; }
  void set_capture_to_publish_time_sensor(sensor::Sensor *s) { this->capture_to_publish_time_sensor_ = s; }
  void set_frame_red_sensor(sensor::Sensor *s) { this->frame_red_sensor_ = s; }
  void set_frame_green_sensor(sensor::Sensor *s) { this->frame_green_sensor_ = s; }
  void set_frame_blue_sensor(sensor::Sensor *s) { this->frame_blue_sensor_ = s; }
  void set_frame_brightness_sensor(sensor::Sensor *s) { this->frame_brightness_sensor_ = s; }
  void set_debug_timing(bool enabled) { this->debug_timing_ = enabled; }

#ifdef USE_WEB_SERVER
  void set_web_server(web_server_base::WebServerBase *web_server);
#endif

#ifdef DEBUG_METER_READER_TFLITE
  void set_debug_image(const uint8_t *data, size_t size);
  void test_with_debug_image();
  void set_debug_mode(bool m);
  void debug_test_with_pattern();
#endif
  void set_debug(bool debug);

 protected:
  esp32_camera_utils::Esp32CameraUtils *esp32_camera_utils_{nullptr};
#ifdef USE_DATA_COLLECTOR
  data_collector::DataCollector *data_collector_{nullptr};
#endif

  // Coordinators
  TFLiteCoordinator tflite_coord_;
  CameraCoordinator camera_coord_;
  FlashlightCoordinator flashlight_coord_;
  DebugCoordinator debug_coord_;

  esp32_camera_utils::CropZoneHandler crop_zone_handler_;

  // Refactor: Use coordinator instead of local object
  ValueValidatorCoordinator validation_coord_;

  // State -- Single atomic state machine
  enum class FrameState : uint8_t { IDLE, REQUESTED, AVAILABLE, PROCESSING, TIMEOUT };
  std::atomic<FrameState> frame_state_{FrameState::IDLE};
  std::atomic<bool> pause_processing_{false};
  std::shared_ptr<camera::CameraImage> pending_frame_{nullptr};
  std::mutex frame_mutex_;
  uint32_t last_request_time_{0};
  uint32_t pending_frame_acquisition_time_{0};

  // Config
  float confidence_threshold_{0.85f};
  uint32_t frame_request_timeout_ms_{15000};
  float high_confidence_threshold_{0.90f};
  float rotation_{0.0f};
  bool generate_preview_{false};
  bool show_crop_areas_{true};
  bool debug_{false};
  bool debug_memory_enabled_{false};
  bool window_active_{false};
  bool enable_flash_calibration_{false};

  // Preview fallback buffer -- pre-allocated in PSRAM (preferred) to avoid heap alloc in loop()
  std::unique_ptr<uint8_t[], FreeDeleter> preview_fallback_buffer_;
  size_t preview_fallback_buffer_size_{0};

// Data Collection
#ifdef USE_DATA_COLLECTOR
  bool collect_low_confidence_{true};
  float low_confidence_trigger_threshold_{0.0f};
  float collect_min_global_confidence_{0.90f};
  float collect_min_digit_confidence_{0.90f};

  enum CollectionState { COLLECTION_IDLE, COLLECTION_WAITING_FOR_FLASH, COLLECTION_WAITING_FOR_FRAME };
  std::atomic<CollectionState> collection_state_{COLLECTION_IDLE};

  // Storage for pending collection
  struct PendingCollection {
    std::string value;
    float confidence;
    std::string extra_metadata;
  } pending_collection_;

  void trigger_low_confidence_collection(const std::string &value, float confidence, const std::string &metadata = "");
  std::string serialize_inference_metadata(const std::string &value, float confidence,
                                           const esphome::StaticVector<float, 16> &readings,
                                           const esphome::StaticVector<float, 16> &confidences, int width, int height);
#endif

  // Calibration
  struct FlashCalibrationHandler {
    enum State { IDLE, CALIBRATING_PRE, CALIBRATING_POST, FINISHED };

    State state{IDLE};
    uint32_t current_pre{0};
    uint32_t current_post{0};
    uint32_t best_pre{0};
    uint32_t best_post{0};
    float baseline_confidence{0.0f};
    float best_confidence{0.0f};
    uint32_t step_start_time{0};

    // Configuration -- initialised by start_flash_calibration() from .cpp constexpr values
    uint32_t start_pre;
    uint32_t end_pre;
    uint32_t step_pre;
    uint32_t start_post;
    uint32_t end_post;
    uint32_t step_post;
  } calibration_;

  void update_calibration();

  // Sensor Refs
  sensor::Sensor *value_sensor_{nullptr};
  sensor::Sensor *confidence_sensor_{nullptr};
  text_sensor::TextSensor *inference_logs_{nullptr};

  text_sensor::TextSensor *main_logs_{nullptr};

#ifdef DEBUG_METER_READER_MEMORY
  sensor::Sensor *tensor_arena_size_sensor_{nullptr};
  sensor::Sensor *tensor_arena_used_sensor_{nullptr};
  sensor::Sensor *process_free_heap_sensor_{nullptr};
  sensor::Sensor *process_free_psram_sensor_{nullptr};
  sensor::Sensor *pool_job_efficiency_sensor_{nullptr};
  sensor::Sensor *pool_result_efficiency_sensor_{nullptr};
  sensor::Sensor *arena_efficiency_sensor_{nullptr};
  sensor::Sensor *heap_fragmentation_sensor_{nullptr};
#endif

  sensor::Sensor *total_inference_time_sensor_{nullptr};
  sensor::Sensor *frame_red_sensor_{nullptr};
  sensor::Sensor *frame_green_sensor_{nullptr};
  sensor::Sensor *frame_blue_sensor_{nullptr};
  sensor::Sensor *frame_brightness_sensor_{nullptr};
  sensor::Sensor *capture_to_publish_time_sensor_{nullptr};
  bool debug_timing_{false};

  button::Button *unload_button_{nullptr};
  button::Button *reload_button_{nullptr};

  // Helper
  void process_available_frame();
  void process_full_image(std::shared_ptr<camera::CameraImage> frame);

  // Refactored: Integer-based combination (avoids heap alloc from std::string)
  float combine_readings(const esphome::StaticVector<float, 16> &readings, std::string &out_str);

  // Consolidated: Replaces 4 copies of ImageProcessorConfig construction
  void refresh_image_processor_config(int processor_input_type);
  bool validate_and_update_reading(const esphome::StaticVector<float, 16> &digits,
                                   const esphome::StaticVector<float, 16> &confidences, float &val);

  // Inference result publishing
  void publish_inference_result(const std::string &digit_str, float avg_conf, float validated_val, bool valid,
                                const esphome::StaticVector<float, 16> &readings,
                                const esphome::StaticVector<float, 16> &confidences);

#ifdef USE_WEB_SERVER
  web_server_base::WebServerBase *web_server_{nullptr};
#endif

#ifdef SUPPORT_DOUBLE_BUFFERING
  // Double Buffering / Multithreading
 public:
  struct InferenceJob {
    std::shared_ptr<camera::CameraImage> frame;
    std::vector<esp32_camera_utils::ImageProcessor::ProcessResult> crops;
    uint32_t start_time;
    uint32_t request_time;
  };

  struct InferenceResult {
    esphome::StaticVector<float, 16> readings;
    esphome::StaticVector<float, 16> probabilities;
    uint32_t inference_time;
    uint32_t total_start_time;
    uint32_t request_time;
#ifdef DEBUG_METER_READER_MEMORY
    size_t arena_used_bytes;
#endif
    bool success;
  };

  QueueHandle_t input_queue_{nullptr};
  QueueHandle_t output_queue_{nullptr};
  TaskHandle_t inference_task_handle_{nullptr};
  static void inference_task(void *arg);

  // Sync state for safe unloading
  std::atomic<bool> is_inferencing_{false};
  std::atomic<bool> task_running_{false};

  void start_inference_pipeline();
  void stop_inference_pipeline();

#endif
};

}  // namespace meter_reader_tflite
}  // namespace esphome

#endif  // USE_METER_READER_TFLITE
