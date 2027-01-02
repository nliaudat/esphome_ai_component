#pragma once

#include "esphome/core/defines.h"

#ifdef USE_METER_READER_TFLITE

#include "esphome/core/component.h"
#include "esphome/components/light/light_state.h"

#ifdef USE_FLASH_LIGHT_CONTROLLER
#include "esphome/components/flash_light_controller/flash_light_controller.h"
#endif

#include <atomic>
#include <functional>

namespace esphome {
namespace meter_reader_tflite {

class FlashlightCoordinator {
 public:
#ifdef USE_FLASH_LIGHT_CONTROLLER
  void setup(Component *parent, light::LightState *legacy_light,
             flash_light_controller::FlashLightController *controller);

  // Configuration
  void set_timing(uint32_t pre_time, uint32_t post_time);
  void set_update_interval(uint32_t interval_ms);
  uint32_t get_pre_time() const { return this->pre_time_; }
  uint32_t get_post_time() const { return this->post_time_; }

  // Logic
  bool update_scheduling();

  // Actions
  void enable_flash();
  void disable_flash();
  void force_inference(std::function<void()> frame_request_callback);

  // Helpers
  void capture_preview_sequence(std::function<void()> frame_request_callback);
  /// Forgets the pending steps of a preview or of a forced reading, their switching off of the light included.
  void cancel_manual_sequences();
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
  // Dummy implementation
  void setup(Component *parent, light::LightState *legacy_light, void *controller) {}
  void set_timing(uint32_t pre_time, uint32_t post_time) {}
  void set_update_interval(uint32_t interval_ms) {}
  uint32_t get_pre_time() const { return 0; }
  uint32_t get_post_time() const { return 0; }
  bool update_scheduling() { return false; }
  void enable_flash() {}
  void disable_flash() {}
  void force_inference(std::function<void()> frame_request_callback) {}
  void capture_preview_sequence(std::function<void()> frame_request_callback) {}
  void cancel_manual_sequences() {}
  bool is_active() const { return false; }
  void set_request_frame_callback(std::function<void()> cb) {}
  void set_debug(bool debug) {}
#endif
};

}  // namespace meter_reader_tflite
}  // namespace esphome

#endif  // USE_METER_READER_TFLITE
