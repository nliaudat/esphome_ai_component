#pragma once

#include "esphome/core/defines.h"

#if defined(USE_TFLITE_MICRO_HELPER) && defined(USE_TFLITE_MODEL_DOWNLOAD)

#include <cstdint>
#include <memory>
#include <span>

#include "esphome/components/camera/camera.h"
#include "esphome/components/esp32_camera/esp32_camera.h"
#ifdef USE_METER_WINDOW_FINDER_FLASH
#include "esphome/components/flash_light_controller/flash_light_controller.h"
#endif
#include "esphome/components/meter_window_reader/meter_window_reader.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/tflite_http_runtime/tflite_http_runtime.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"
#include "counter_finder.h"

namespace esphome::meter_window_finder {

/// Finds the counter in the whole camera frame and points a meter_window_reader at it.
///
/// The camera's window, the crop zone and the rotation are stored, so this runs once, and again on find(). Its two
/// models are downloaded for that and freed. The reader is on hold until it knows where the counter is.
class MeterWindowFinder final : public Component,
                                public camera::CameraListener,
                                public tflite_http_runtime::ModelListener {
 public:
  /// @param frame_width, frame_height  Size of the camera's whole frame.
  MeterWindowFinder(int frame_width, int frame_height) : frame_width_(frame_width), frame_height_(frame_height) {}

  void set_camera(esp32_camera::ESP32Camera *camera) { this->camera_ = camera; }
  void set_reader(meter_window_reader::MeterWindowReader *reader) { this->reader_ = reader; }
  void set_finder_model(tflite_http_runtime::TFLiteHttpRuntime *model) { this->finder_model_ = model; }
  void set_direction_model(tflite_http_runtime::TFLiteHttpRuntime *model) { this->direction_model_ = model; }
  void set_status_text_sensor(text_sensor::TextSensor *sensor) { this->status_text_sensor_ = sensor; }
#ifdef USE_METER_WINDOW_FINDER_FLASH
  void set_flash_light_controller(flash_light_controller::FlashLightController *flash) { this->flash_ = flash; }
#endif

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::LATE; }

  /// Look for the counter, after a move of the camera for example. The result replaces the stored one.
  void find();

  void on_camera_image(const std::shared_ptr<camera::CameraImage> &image) override;
  std::span<const uint8_t> get_model_input() override;
  bool on_model_result() override;
  void on_model_end(bool succeeded) override;

 protected:
  enum State : uint8_t {
    STATE_IDLE,
    STATE_STARTING,   // waiting for the network and for the reader to finish
    STATE_LIGHTING,   // waiting for the flash, or for the exposure to settle
    STATE_WAITING,    // waiting for a whole frame
    STATE_FINDING,    // the finder model runs
    STATE_DIRECTION,  // the up/down model runs
    STATE_CHECKING,   // waiting for a frame of the new window's size
  };

  /// What is kept over a restart. The frame size shows whether it still fits the configuration.
  struct Stored {
    Placement placement;
    int16_t frame_width;
    int16_t frame_height;
  };

  /// Everything a search needs, in PSRAM and only during it.
  struct Workspace {
    ViewScaler scaler;
    CounterLocator locator;
    uint8_t input[CounterLocator::INPUT_SIZE * CounterLocator::INPUT_SIZE * 3];
  };

  /// The decoded frame has to be aligned for the JPEG library.
  struct PixelDeleter {
    void operator()(uint8_t *data) const;
  };
  using PixelBuffer = std::unique_ptr<uint8_t, PixelDeleter>;

  void request_frame_();
  /// Decodes a frame, at half its size when it is large, into pixels_ and picture_.
  bool decode_(camera::CameraImage &image);
  bool locate_counter_();
  /// Sets the camera's window; the reader follows once a frame has the window's size.
  void apply_(const Placement &placement);
  void release_reader_();
  void free_memory_();
  /// Goes back to the stored placement, or repeats the search later.
  void fail_(const char *reason);
  void fail_(const char *reason, uint32_t retry_ms);
  void publish_status_(const char *status);

  esp32_camera::ESP32Camera *camera_{nullptr};
  meter_window_reader::MeterWindowReader *reader_{nullptr};
  tflite_http_runtime::TFLiteHttpRuntime *finder_model_{nullptr};
  tflite_http_runtime::TFLiteHttpRuntime *direction_model_{nullptr};
  text_sensor::TextSensor *status_text_sensor_{nullptr};
#ifdef USE_METER_WINDOW_FINDER_FLASH
  flash_light_controller::FlashLightController *flash_{nullptr};
#endif
  RAMUniquePtr<Workspace> workspace_;
  PixelBuffer pixels_;
  ESPPreferenceObject preference_;
  Stored stored_{};
  Placement placement_{};  // the one to apply
  Frame picture_{};
  Counter counter_{};  // in the pixels of picture_
  int frame_width_;
  int frame_height_;
  State state_{STATE_IDLE};
  uint8_t frames_{0};  // frames of another size that arrived
  uint8_t looks_{0};   // looks or cuts already run through the model in use
  uint8_t direction_level_{0};
  bool skip_frame_{false};
  bool found_{false};
  bool placed_{false};     // stored_ holds a placement
  bool restoring_{false};  // placement_ is the stored one
};

}  // namespace esphome::meter_window_finder

#endif  // USE_TFLITE_MICRO_HELPER && USE_TFLITE_MODEL_DOWNLOAD
