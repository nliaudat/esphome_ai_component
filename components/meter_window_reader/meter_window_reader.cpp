#include "meter_window_reader.h"

#ifdef USE_TFLITE_MICRO_HELPER

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <cstdlib>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::meter_window_reader {

ESPHOME_LOG_TAG(TAG, "meter_window_reader");

// JPEG decoding and the model's kernels both use a few KB of stack.
static constexpr uint32_t TASK_STACK_SIZE = 8192;
// The main loop runs on core 1 at priority 1. A higher priority or no fixed core would let a reading stop it.
static constexpr UBaseType_t TASK_PRIORITY = 1;
static constexpr BaseType_t TASK_CORE = 0;
static constexpr uint32_t FRAME_TIMEOUT_MS = 15000;
static constexpr uint32_t FRAME_TIMEOUT_ID = 1;
// The longest reading that always fits an int, which the validator works with.
static constexpr size_t MAX_INT_DIGITS = 9;
#ifdef USE_METER_WINDOW_READER_DUMP
// Bytes per log line; a multiple of 3, so that no base64 line but the last needs padding.
static constexpr size_t DUMP_PIECE = 240;
#endif

void MeterWindowReader::setup() {
  const size_t row_size = static_cast<size_t>(this->window_width_) * 3;
  this->window_ = RAMAllocator<uint8_t>().make_unique_array_for_overwrite(row_size * this->window_height_);
  this->row_ = RAMAllocator<float>(RAMAllocator<float>::ALLOC_INTERNAL).make_unique_array_for_overwrite(row_size);
  const LogString *error = nullptr;
  if (!this->window_ || !this->row_) {
    error = LOG_STR("Could not allocate the window");
  } else if (!this->task_.create(MeterWindowReader::reading_task, "meter_window", TASK_STACK_SIZE, this, TASK_PRIORITY,
                                 false, TASK_CORE)) {
    error = LOG_STR("Could not create the reading task");
  }
  if (error != nullptr) {
    // A reader that cannot start must not keep the buffers for the rest of the boot.
    this->window_.reset();
    this->row_.reset();
    this->mark_failed(error);
    return;
  }
  this->camera_->add_listener(this);
  // The task enables the loop when a result is ready.
  this->disable_loop();
}

void MeterWindowReader::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Meter Window Reader:\n"
                "  Window: %dx%d\n"
                "  Rotation: %.1f degrees",
                this->window_width_, this->window_height_, this->rotation_);
  for (const auto &zone : this->zones_.get_zones())
    ESP_LOGCONFIG(TAG, "  Crop zone: [%d,%d,%d,%d]", zone.x1, zone.y1, zone.x2, zone.y2);
  LOG_UPDATE_INTERVAL(this);
  LOG_SENSOR("  ", "Value", this->value_sensor_);
  LOG_SENSOR("  ", "Confidence", this->confidence_sensor_);
  LOG_TEXT_SENSOR("  ", "Reading", this->reading_text_sensor_);
}

void MeterWindowReader::look_at(const Zone &zone, float rotation) {
  this->rotation_ = rotation;
  if (this->zones_global_ == nullptr)
    return;
  // Written to the global, so that it can be seen and corrected there.
  char text[40];
  snprintf(text, sizeof(text), "[[%d,%d,%d,%d]]", zone.x1, zone.y1, zone.x2, zone.y2);
  *this->zones_global_ = text;
}

void MeterWindowReader::update() {
  if (this->hold_) {
    ESP_LOGD(TAG, "On hold; skipping this reading");
    return;
  }
  if (this->state_.load(std::memory_order_acquire) != STATE_IDLE) {
    ESP_LOGW(TAG, "The previous reading is not finished; skipping this one");
    return;
  }
  if (!this->runtime_->is_model_loaded()) {
    ESP_LOGW(TAG, "The model is not loaded");
    return;
  }
  if (this->zones_.has_global_zones_changed())
    this->zones_.apply_global_zones();
  const auto &zones = this->zones_.get_zones();
  if (zones.size() != 1) {
    ESP_LOGW(TAG, "The crop zones need one zone around the whole counter, not %zu", zones.size());
    return;
  }
  this->zone_ = {zones[0].x1, zones[0].y1, zones[0].x2, zones[0].y2};
#ifdef USE_METER_WINDOW_READER_FLASH
  if (this->flash_ != nullptr) {
    this->state_.store(STATE_LIGHTING, std::memory_order_relaxed);
    this->flash_->initiate_capture_sequence([this]() { this->request_frame_(); });
    return;
  }
#endif
  this->request_frame_();
}

void MeterWindowReader::request_frame_() {
  // The camera keeps one frame waiting, taken when the last one was handed out: too old, and before the flash.
  this->skip_frame_ = true;
  this->state_.store(STATE_WAITING, std::memory_order_relaxed);
  this->set_timeout(FRAME_TIMEOUT_ID, FRAME_TIMEOUT_MS, [this]() {
    ESP_LOGW(TAG, "No frame from the camera");
    this->state_.store(STATE_IDLE, std::memory_order_relaxed);
  });
  this->camera_->request_image(camera::COMPONENT_REQUESTER);
}

void MeterWindowReader::on_camera_image(const std::shared_ptr<camera::CameraImage> &image) {
  if (image == nullptr || this->state_.load(std::memory_order_relaxed) != STATE_WAITING)
    return;
  if (this->skip_frame_) {
    this->skip_frame_ = false;
    this->camera_->request_image(camera::COMPONENT_REQUESTER);
    return;
  }
  this->cancel_timeout(FRAME_TIMEOUT_ID);
  this->frame_ = image;
#ifdef USE_METER_WINDOW_READER_DUMP
  this->dump_frame_ = this->dump_requested_;
#endif
  this->state_.store(STATE_READING, std::memory_order_release);
  xTaskNotifyGive(this->task_.get_handle());
}

void MeterWindowReader::reading_task(void *param) {
  auto *self = static_cast<MeterWindowReader *>(param);
  while (true) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    // A wake-up without a frame of ours changes nothing.
    if (self->state_.load(std::memory_order_acquire) != STATE_READING)
      continue;
    self->succeeded_ = self->read_frame_();
    self->state_.store(STATE_DONE, std::memory_order_release);
    self->enable_loop_soon_any_context();
  }
}

bool MeterWindowReader::read_frame_() {
  const uint32_t start = millis();
  camera::CameraImageSpec spec{};
  const camera::DecoderError error =
      this->frame_decoder_->decode(this->frame_->get_data_buffer(), this->frame_->get_data_length(), &spec);
  // The decoder copied the frame, so the camera gets its buffer back before the model runs. When the collector or a
  // dump may want the frame, the main loop releases it.
  bool keep_frame = false;
#ifdef USE_METER_WINDOW_READER_DATA_COLLECTOR
  keep_frame = this->collector_ != nullptr;
#endif
#ifdef USE_METER_WINDOW_READER_DUMP
  keep_frame = keep_frame || this->dump_frame_;
#endif
  if (!keep_frame)
    this->frame_.reset();
  if (error != camera::DECODER_ERROR_SUCCESS) {
    ESP_LOGW(TAG, "Frame decode failed: %s", camera::to_string(error));
    return false;
  }
  camera::Buffer *buffer = this->frame_decoder_->get_output_buffer();
  if (buffer == nullptr || buffer->get_data_buffer() == nullptr || spec.format != camera::PIXEL_FORMAT_RGB888 ||
      buffer->get_data_length() < spec.bytes_per_image()) {
    ESP_LOGW(TAG, "The decoded frame is not RGB888");
    return false;
  }
  const uint32_t decoded = millis();
  const Frame frame{buffer->get_data_buffer(), spec.width, spec.height};
  if (!cut_window(frame, this->rotation_, this->zone_, this->window_.get(), this->window_width_, this->window_height_,
                  this->row_.get())) {
    const Rotation canvas(this->rotation_, frame.width, frame.height);
    ESP_LOGW(TAG, "The crop zone [%d,%d,%d,%d] is not within the %dx%d frame", this->zone_.x1, this->zone_.y1,
             this->zone_.x2, this->zone_.y2, canvas.width(), canvas.height());
    return false;
  }
  this->cut_ms_ = millis() - decoded;
  const size_t window_size = static_cast<size_t>(this->window_width_) * this->window_height_ * 3;
  const uint32_t cut = millis();
  // run() logs the reason of a failure.
  if (!this->runtime_->run(this->window_.get(), window_size))
    return false;
  this->inference_ms_ = millis() - cut;
  this->reading_ = this->window_decoder_->reading();
  this->sure_ = this->window_decoder_->is_sure();
  this->total_ms_ = millis() - start;
  return true;
}

void MeterWindowReader::loop() {
  const uint8_t state = this->state_.load(std::memory_order_acquire);
  if (state == STATE_DONE || state == STATE_DUMPING) {
    if (state == STATE_DONE && this->succeeded_)
      this->publish_();
#ifdef USE_METER_WINDOW_READER_DUMP
    if (state == STATE_DONE && this->succeeded_ && this->dump_frame_) {
      this->start_dump_();
      return;
    }
    // One line per loop, so that the log can keep up.
    if (state == STATE_DUMPING && this->dump_piece_())
      return;
#endif
    this->frame_.reset();
    this->state_.store(STATE_IDLE, std::memory_order_relaxed);
  }
  this->disable_loop();
}

void MeterWindowReader::publish_() {
  const auto &reading = this->reading_;
  ESP_LOGD(TAG, "Read %s, confidence %.3f%s, in %" PRIu32 " ms (cut %" PRIu32 " ms, inference %" PRIu32 " ms)",
           reading.digits, reading.confidence, this->sure_ ? "" : " (check)", this->total_ms_, this->cut_ms_,
           this->inference_ms_);
  if (this->confidence_sensor_ != nullptr)
    this->confidence_sensor_->publish_state(reading.confidence * 100.0f);
  if (this->reading_text_sensor_ != nullptr)
    this->reading_text_sensor_->publish_state(reading.digits);
#ifdef USE_METER_WINDOW_READER_DATA_COLLECTOR
  if (this->collector_ != nullptr && !this->sure_)
    this->collector_->collect_image(this->frame_, 0, 0, "JPEG", reading.digits, reading.confidence);
#endif
  this->publish_value_(reading);
}

#ifdef USE_METER_WINDOW_READER_DUMP
void MeterWindowReader::start_dump_() {
  this->dump_requested_ = false;
  this->dump_offset_ = 0;
  this->state_.store(STATE_DUMPING, std::memory_order_relaxed);
  ESP_LOGI(TAG, "Dump start: frame %zu bytes, window %dx%d, zone %d,%d,%d,%d, rotation %.3f, read '%s' %.4f",
           this->frame_->get_data_length(), this->window_width_, this->window_height_, this->zone_.x1, this->zone_.y1,
           this->zone_.x2, this->zone_.y2, this->rotation_, this->reading_.digits, this->reading_.confidence);
}

bool MeterWindowReader::dump_piece_() {
  static const char *const BASE64 = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  const size_t frame_size = this->frame_->get_data_length();
  const size_t window_size = static_cast<size_t>(this->window_width_) * this->window_height_ * 3;
  const bool in_frame = this->dump_offset_ < frame_size;
  const size_t offset = in_frame ? this->dump_offset_ : this->dump_offset_ - frame_size;
  const size_t size = in_frame ? frame_size : window_size;
  if (offset >= size) {
    ESP_LOGI(TAG, "Dump end");
    return false;
  }
  const uint8_t *data = (in_frame ? this->frame_->get_data_buffer() : this->window_.get()) + offset;
  const size_t count = std::min(DUMP_PIECE, size - offset);
  char text[DUMP_PIECE / 3 * 4 + 1];
  size_t length = 0;
  for (size_t i = 0; i < count; i += 3) {
    const uint32_t bits = data[i] << 16 | (i + 1 < count ? data[i + 1] << 8 : 0) | (i + 2 < count ? data[i + 2] : 0);
    text[length++] = BASE64[bits >> 18 & 63];
    text[length++] = BASE64[bits >> 12 & 63];
    text[length++] = i + 1 < count ? BASE64[bits >> 6 & 63] : '=';
    text[length++] = i + 2 < count ? BASE64[bits & 63] : '=';
  }
  text[length] = '\0';
  ESP_LOGI(TAG, "Dump %s %zu %s", in_frame ? "frame" : "window", offset, text);
  this->dump_offset_ += count;
  return true;
}
#endif

void MeterWindowReader::publish_value_(const tflite_meter_window::WindowReading &reading) {
  if (reading.count == 0) {
    ESP_LOGW(TAG, "No digit in the crop zone");
    return;
  }
  // The validator accepts any value within its limits, so a doubtful last digit has to stop here.
  if (!this->sure_)
    return;
#ifdef USE_METER_WINDOW_READER_VALIDATOR
  if (this->validator_ != nullptr) {
    if (reading.count > MAX_INT_DIGITS) {
      ESP_LOGW(TAG, "The validator takes at most %zu digits", MAX_INT_DIGITS);
      return;
    }
    int value = 0;
    if (this->validator_->validate_reading(static_cast<int>(strtol(reading.digits, nullptr, 10)), reading.confidence,
                                           value) &&
        this->value_sensor_ != nullptr)
      this->value_sensor_->publish_state(static_cast<float>(value));
    return;
  }
#endif
  if (this->value_sensor_ != nullptr)
    this->value_sensor_->publish_state(strtof(reading.digits, nullptr));
}

}  // namespace esphome::meter_window_reader

#endif  // USE_TFLITE_MICRO_HELPER
