#pragma once

#include "esphome/core/defines.h"

#ifdef USE_ANALOG_GAUGE_READER_RUNNER

#include "esphome/core/component.h"

#ifdef USE_FLASH_LIGHT_CONTROLLER
#include "esphome/components/light/light_state.h"
#include "esphome/components/flash_light_controller/flash_light_controller.h"
#endif

#include <atomic>
#include <functional>

namespace esphome {
namespace analog_gauge_reader_runner {

/// Schedules the illumination the reader needs, either through the local
/// `flash_light_controller` (which can share one flash cycle with
/// `meter_reader_tflite`) or through a plain light.
class FlashlightCoordinator {
 public:
#ifdef USE_FLASH_LIGHT_CONTROLLER
  void setup(Component *parent, light::LightState *legacy_light,
             flash_light_controller::FlashLightController *controller);

  // Configuration
  void set_timing(uint32_t pre_time, uint32_t post_time);
  void set_update_interval(uint32_t interval_ms);

  // Logic
  bool update_scheduling();

  // Actions
  void enable_flash();
  void disable_flash();
  void force_inference(std::function<void()> frame_request_callback);

  // Helpers
  void capture_preview_sequence(std::function<void()> frame_request_callback);
  bool is_active() const { return this->scheduled_ || (this->controller_ && this->controller_->is_active()); }

  // Setters required for logic
  void set_request_frame_callback(std::function<void()> cb) { this->request_frame_callback_ = cb; }

  void set_debug(bool debug) { this->debug_ = debug; }

 private:
  Component *parent_{nullptr};
  light::LightState *legacy_light_{nullptr};
  flash_light_controller::FlashLightController *controller_{nullptr};

  uint32_t pre_time_{5000};
  uint32_t post_time_{2000};
  uint32_t update_interval_{60000};  // Default

  bool scheduled_{false};
  std::atomic<bool> auto_controlled_{false};  // If we turned it on autonomously
  bool debug_{false};

  std::function<void()> request_frame_callback_;
#else
  // Dummy implementation when flash_light_controller is not used
  void setup(Component *parent, void *legacy_light, void *controller) {}
  void set_timing(uint32_t pre_time, uint32_t post_time) {}
  void set_update_interval(uint32_t interval_ms) {}
  bool update_scheduling() { return false; }
  void enable_flash() {}
  void disable_flash() {}
  void force_inference(std::function<void()> frame_request_callback) {}
  void capture_preview_sequence(std::function<void()> frame_request_callback) {}
  bool is_active() const { return false; }
  void set_request_frame_callback(std::function<void()> cb) {}
  void set_debug(bool debug) {}
#endif
};

}  // namespace analog_gauge_reader_runner
}  // namespace esphome

#endif  // USE_ANALOG_GAUGE_READER_RUNNER
