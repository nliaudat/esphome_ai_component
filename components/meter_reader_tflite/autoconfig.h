#pragma once

#include "esphome/core/defines.h"

// With a server_url the search runs on a server (autoconfig_http.cpp); without, on the device with three models.
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG

#include <cstdint>
#include <memory>
#include <span>
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
#include <atomic>
#include <string>
#endif

#include "esphome/components/camera/camera.h"
#include "esphome/components/esp32_camera/esp32_camera.h"
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_FLASH
#include "esphome/components/flash_light_controller/flash_light_controller.h"
#endif
#include "esphome/components/meter_reader_tflite/meter_reader_tflite.h"
#include "esphome/components/meter_window_finder/counter_finder.h"
#include "esphome/components/text_sensor/text_sensor.h"
#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
#include "esphome/components/tflite_http_runtime/tflite_http_runtime.h"
#endif
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"
#include "digit_boxes.h"

namespace esphome::meter_reader_tflite_autoconfig {

using namespace meter_window_finder;  // counter_finder.h

using meter_reader_tflite::MeterReaderTFLite;

/// Finds the counter in the whole camera frame, sets the camera's window around it, then finds each wheel in a new
/// frame of that window and points a meter_reader_tflite at them.
///
/// The camera's window, the rotation and the zones are stored, so this runs once, and again on find(). Its three
/// models are downloaded for that and freed. The reader is on hold until it knows where the wheels are.
class MeterReaderTFLiteAutoconfig final : public Component,
#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
                                          public tflite_http_runtime::ModelListener,
#endif
                                          public camera::CameraListener {
 public:
  /// @param frame_width, frame_height  Size of the camera's whole frame.
  MeterReaderTFLiteAutoconfig(int frame_width, int frame_height)
      : frame_width_(frame_width), frame_height_(frame_height) {}

  void set_camera(esp32_camera::ESP32Camera *camera) { this->camera_ = camera; }
  void set_reader(MeterReaderTFLite *reader) { this->reader_ = reader; }
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  void set_server(const char *url, const char *api_key) {
    this->server_url_ = url;
    this->api_key_ = api_key;
  }
#else
  void set_digit_model(tflite_http_runtime::TFLiteHttpRuntime *model) { this->digit_model_ = model; }
  void set_finder_model(tflite_http_runtime::TFLiteHttpRuntime *model) { this->finder_model_ = model; }
  void set_direction_model(tflite_http_runtime::TFLiteHttpRuntime *model) { this->direction_model_ = model; }
#endif
  void set_status_text_sensor(text_sensor::TextSensor *sensor) { this->status_text_sensor_ = sensor; }
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_FLASH
  void set_flash_light_controller(flash_light_controller::FlashLightController *flash) { this->flash_ = flash; }
#endif

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::LATE; }

  /// Look for the counter, after a move of the camera for example. The result replaces the stored one.
  void find();

  void on_camera_image(const std::shared_ptr<camera::CameraImage> &image) override;
#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  std::span<const uint8_t> get_model_input() override;
  bool on_model_result() override;
  void on_model_end(bool succeeded) override;
#endif

 protected:
  enum State : uint8_t {
    STATE_IDLE,
    STATE_STARTING,     // waiting for the network and for the reader to finish
    STATE_LIGHTING,     // waiting for the flash, or for the exposure to settle
    STATE_WAITING,      // waiting for a whole frame
    STATE_FINDING,      // the finder model runs
    STATE_DIRECTION,    // the up/down model runs
    STATE_CHECKING,     // waiting for a frame of the new window's size
    STATE_DIGIT_FRAME,  // waiting for a lit frame of the window
    STATE_DIGITS,       // the digit-box model runs
    STATE_SERVER,       // the server has the frame
  };

  /// What is kept over a restart. The frame size shows whether it still fits the configuration.
  struct Stored {
    Placement placement;
    int16_t frame_width;
    int16_t frame_height;
    uint8_t digit_count;
    int16_t digits[MAX_DIGITS][4];  // x1, y1, x2, y2 in the turned window
  };

#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  /// One request to the server, shared with the task that makes it until done is set.
  struct ServerCall {
    const char *url;
    const char *api_key;
    RAMUniquePtr<uint8_t[]> jpeg;
    size_t length{0};
    char response[2048];
    int status{0};  // of HTTP; 0 when the server was not reached
    std::atomic<bool> done{false};
  };
  static void server_task_(void *arg);
  /// Hands a whole frame to a task that sends it.
  void send_frame_(camera::CameraImage &image);
  /// Applies the answer once the task has it.
  void poll_server_();
  bool read_answer_(const char *json);
#else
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
#endif

  /// Turns the flash on, then asks for a frame and waits for it in this state.
  void light_and_request_(State waiting);
  void light_off_();
  void request_frame_();
#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  /// Decodes a frame of this size, shrunk when it is large, into pixels_ and picture_.
  bool decode_(camera::CameraImage &image, int frame_width, int frame_height);
  bool locate_counter_();
#endif
  /// Sets the camera's window, and goes on once a frame has the window's size.
  void apply_(const Placement &placement);
  void release_reader_();
#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  /// Runs the digit-box model on a frame of the camera's new window.
  void find_digits_(camera::CameraImage &image);
  bool locate_digits_();
#endif
  void free_memory_();
  /// Goes back to the stored placement, or repeats the search later.
  void fail_(const char *reason);
  void fail_(const char *reason, uint32_t retry_ms);
  void publish_status_(const char *status);

  esp32_camera::ESP32Camera *camera_{nullptr};
  MeterReaderTFLite *reader_{nullptr};
  text_sensor::TextSensor *status_text_sensor_{nullptr};
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_FLASH
  flash_light_controller::FlashLightController *flash_{nullptr};
#endif
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  const char *server_url_{nullptr};
  const char *api_key_{nullptr};
  std::unique_ptr<ServerCall> call_;  // in internal RAM, for its atomic
#else
  tflite_http_runtime::TFLiteHttpRuntime *finder_model_{nullptr};
  tflite_http_runtime::TFLiteHttpRuntime *direction_model_{nullptr};
  tflite_http_runtime::TFLiteHttpRuntime *digit_model_{nullptr};
  RAMUniquePtr<Workspace> workspace_;
  RAMUniquePtr<uint8_t[]> digit_input_;
  DigitInput digit_place_{};
  PixelBuffer pixels_;
  Frame picture_{};
  Counter counter_{};  // in the pixels of picture_
#endif
  Zone digits_[MAX_DIGITS]{};
  int digit_count_{0};
  ESPPreferenceObject preference_;
  Stored stored_{};
  Placement placement_{};  // the one to apply
  int frame_width_;
  int frame_height_;
  State state_{STATE_IDLE};
  uint8_t frames_{0};  // frames of another size that arrived
  uint8_t looks_{0};   // looks or cuts already run through the model in use
  uint8_t direction_level_{0};
  bool skip_frame_{false};
  bool found_{false};
  bool placed_{false};           // stored_ holds a placement
  bool lit_{false};              // the flash is on for a search
  bool unloaded_reader_{false};  // by this component, to be loaded again
  bool restoring_{false};        // placement_ is the stored one
};

}  // namespace esphome::meter_reader_tflite_autoconfig

#endif  // USE_METER_READER_TFLITE_AUTOCONFIG
