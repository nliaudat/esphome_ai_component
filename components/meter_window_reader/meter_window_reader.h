#pragma once

#include "esphome/core/defines.h"

#ifdef USE_TFLITE_MICRO_HELPER

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>

#include "esphome/components/camera/camera.h"
#include "esphome/components/camera/decoder.h"
#include "esphome/components/esp32_camera_utils/crop_zone_handler.h"
#ifdef USE_METER_WINDOW_READER_DATA_COLLECTOR
#include "esphome/components/data_collector/data_collector.h"
#endif
#ifdef USE_METER_WINDOW_READER_FLASH
#include "esphome/components/flash_light_controller/flash_light_controller.h"
#endif
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/components/tflite_meter_window/tflite_meter_window.h"
#include "esphome/components/tflite_micro_runtime/tflite_micro_runtime.h"
#ifdef USE_METER_WINDOW_READER_VALIDATOR
#include "esphome/components/value_validator/value_validator.h"
#endif
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "esphome/core/static_task.h"
#include "window_cut.h"

namespace esphome::meter_window_reader {

/// Reads a mechanical counter from camera frames with a meter window model.
///
/// Every update asks for a frame, lit by the flash when one is set. A task of its own decodes it, cuts the counter out
/// and runs the model, so the main loop never waits for a reading; the main loop then publishes the result.
class MeterWindowReader final : public PollingComponent, public camera::CameraListener {
 public:
  /// @param width, height  Size of the model's input.
  MeterWindowReader(tflite_micro_runtime::TFLiteMicroHelper *runtime, tflite_meter_window::MeterWindowDecoder *window,
                    int width, int height)
      : runtime_(runtime), window_decoder_(window), window_width_(width), window_height_(height) {}

  void set_camera(camera::Camera *camera) { this->camera_ = camera; }
  void set_decoder(camera::Decoder *decoder) { this->frame_decoder_ = decoder; }
  /// Clockwise degrees that make the counter level; the crop zone is measured in the rotated frame.
  void set_rotation(float degrees) { this->rotation_ = degrees; }
  /// The crop zone as JSON, [[x1,y1,x2,y2]]; a changed string is used from the next reading on.
  void set_crop_zones(std::string &zones) {
    this->zones_global_ = &zones;
    this->zones_.set_crop_zones_global(&zones);
  }
  void set_value_sensor(sensor::Sensor *sensor) { this->value_sensor_ = sensor; }
  void set_confidence_sensor(sensor::Sensor *sensor) { this->confidence_sensor_ = sensor; }
  void set_reading_text_sensor(text_sensor::TextSensor *sensor) { this->reading_text_sensor_ = sensor; }
#ifdef USE_METER_WINDOW_READER_VALIDATOR
  void set_validator(value_validator::ValueValidator *validator) { this->validator_ = validator; }
#endif
#ifdef USE_METER_WINDOW_READER_FLASH
  void set_flash_light_controller(flash_light_controller::FlashLightController *flash) { this->flash_ = flash; }
#endif
#ifdef USE_METER_WINDOW_READER_DATA_COLLECTOR
  void set_data_collector(data_collector::DataCollector *collector) { this->collector_ = collector; }
#endif

#ifdef USE_METER_WINDOW_READER_DUMP
  /// Writes the frame and the window of the next successful reading to the log, for tools/compare_meter_window.py.
  void request_dump() { this->dump_requested_ = true; }
#endif

  /// While on hold no reading starts; one in progress still ends. For a component that moves the camera's window.
  void set_hold(bool hold) { this->hold_ = hold; }
  bool is_busy() const { return this->state_.load(std::memory_order_acquire) != STATE_IDLE; }
  /// Read another part of the frame from the next reading on. Call it while the reader is not busy.
  void look_at(const Zone &zone, float rotation);

  void setup() override;
  void update() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::LATE; }
  void on_camera_image(const std::shared_ptr<camera::CameraImage> &image) override;

 protected:
  /// One reading's progress. The main loop makes every step but the one to STATE_DONE, which is the task's.
  enum State : uint8_t {
    STATE_IDLE,
    STATE_LIGHTING,  // waiting for the flash
    STATE_WAITING,   // waiting for a frame
    STATE_READING,   // the task works on the frame
    STATE_DONE,      // the result waits for the main loop
    STATE_DUMPING,   // the main loop logs the frame and the window
  };

  static void reading_task(void *param);
  void request_frame_();
  /// On the task: decode the frame, cut the window and run the model.
  bool read_frame_();
  /// On the main loop: publish what the task read.
  void publish_();
#ifdef USE_METER_WINDOW_READER_DUMP
  void start_dump_();
  /// Logs the next piece. Returns false after the last one.
  bool dump_piece_();
#endif
  void publish_value_(const tflite_meter_window::WindowReading &reading);

  tflite_micro_runtime::TFLiteMicroHelper *runtime_;
  tflite_meter_window::MeterWindowDecoder *window_decoder_;
  camera::Camera *camera_{nullptr};
  camera::Decoder *frame_decoder_{nullptr};
  sensor::Sensor *value_sensor_{nullptr};
  sensor::Sensor *confidence_sensor_{nullptr};
  text_sensor::TextSensor *reading_text_sensor_{nullptr};
#ifdef USE_METER_WINDOW_READER_VALIDATOR
  value_validator::ValueValidator *validator_{nullptr};
#endif
#ifdef USE_METER_WINDOW_READER_FLASH
  flash_light_controller::FlashLightController *flash_{nullptr};
#endif
#ifdef USE_METER_WINDOW_READER_DATA_COLLECTOR
  data_collector::DataCollector *collector_{nullptr};
#endif
  esp32_camera_utils::CropZoneHandler zones_;
  std::string *zones_global_{nullptr};
  StaticTask task_;
  float rotation_{0.0f};
  int window_width_;
  int window_height_;
  RAMUniquePtr<uint8_t[]> window_;  // RGB888 input of the model, allocated once in setup()
  RAMUniquePtr<float[]> row_;       // scratch row of cut_window(), allocated once in setup()

  // Written by one side at a time: by the main loop before STATE_READING, by the task until STATE_DONE.
  std::shared_ptr<camera::CameraImage> frame_;
  Zone zone_{};
  tflite_meter_window::WindowReading reading_{};
  uint32_t cut_ms_{0};
  uint32_t inference_ms_{0};
  uint32_t total_ms_{0};
  bool succeeded_{false};
  bool sure_{false};

  bool skip_frame_{false};
  bool hold_{false};
#ifdef USE_METER_WINDOW_READER_DUMP
  bool dump_requested_{false};
  bool dump_frame_{false};  // this reading is to be dumped, so its frame is kept; set before STATE_READING
  size_t dump_offset_{0};   // in the frame, followed by the window
#endif
  std::atomic<uint8_t> state_{STATE_IDLE};
};

}  // namespace esphome::meter_window_reader

#endif  // USE_TFLITE_MICRO_HELPER
