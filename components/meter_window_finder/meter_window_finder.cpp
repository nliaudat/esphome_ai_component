#include "meter_window_finder.h"

#if defined(USE_TFLITE_MICRO_HELPER) && defined(USE_TFLITE_MODEL_DOWNLOAD)

#include <algorithm>
#include <cinttypes>
#include <climits>
#include <cmath>
#include <cstdio>

#include <esp_heap_caps.h>
#include <esp_jpeg_dec.h>

#include "esphome/components/network/util.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::meter_window_finder {

ESPHOME_LOG_TAG(TAG, "meter_window_finder");

static constexpr uint32_t FRAME_TIMEOUT_MS = 15000;
static constexpr uint32_t RETRY_MS = 10 * 60 * 1000;
// After a model that did not run, mostly because its download broke off.
static constexpr uint32_t MODEL_RETRY_MS = 60 * 1000;
static constexpr uint32_t FRAME_TIMEOUT_ID = 1;
static constexpr uint32_t RETRY_TIMEOUT_ID = 2;
// A window takes effect within the frames the camera has in progress.
static constexpr uint8_t MAX_OTHER_FRAMES = 6;
// The whole frame, then two close-ups, each around what the look before found.
static constexpr uint8_t LOOKS = 3;
static constexpr int CUT_WIDTH = 320;
static constexpr int CUT_HEIGHT = 48;
static constexpr size_t JPEG_ALIGNMENT = 16;

void MeterWindowFinder::PixelDeleter::operator()(uint8_t *data) const { heap_caps_free(data); }

void MeterWindowFinder::setup() {
  this->reader_->set_hold(true);
  this->camera_->add_listener(this);
  this->preference_ = global_preferences->make_preference<Stored>(fnv1_hash("meter_window_finder"));
  this->placed_ = this->preference_.load(&this->stored_) && this->stored_.frame_width == this->frame_width_ &&
                  this->stored_.frame_height == this->frame_height_;
  if (!this->placed_) {
    this->find();
    return;
  }
  this->disable_loop();
  this->restoring_ = true;
  this->apply_(this->stored_.placement);
}

void MeterWindowFinder::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Meter Window Finder:\n"
                "  Frame: %dx%d",
                this->frame_width_, this->frame_height_);
  if (this->placed_) {
    const Placement &placement = this->stored_.placement;
    ESP_LOGCONFIG(TAG,
                  "  Camera window: %dx%d at %d,%d\n"
                  "  Crop zone: [%d,%d,%d,%d]\n"
                  "  Rotation: %.1f degrees",
                  placement.window_width, placement.window_height, placement.window_x, placement.window_y,
                  placement.zone_x1, placement.zone_y1, placement.zone_x2, placement.zone_y2, placement.rotation);
  }
  LOG_TEXT_SENSOR("  ", "Status", this->status_text_sensor_);
}

void MeterWindowFinder::find() {
  if (this->state_ != STATE_IDLE) {
    ESP_LOGW(TAG, "A search is already in progress");
    return;
  }
  this->cancel_timeout(RETRY_TIMEOUT_ID);
  this->reader_->set_hold(true);
  this->restoring_ = false;
  this->state_ = STATE_STARTING;
  this->publish_status_("Searching");
  this->enable_loop();
}

void MeterWindowFinder::loop() {
  if (this->state_ != STATE_STARTING) {
    this->disable_loop();
    return;
  }
  // The models are downloaded, and the reader shares the camera and the flash.
  if (!network::is_connected() || this->reader_->is_busy())
    return;
  this->disable_loop();
  if (!this->camera_->reset_window()) {
    this->fail_("The camera takes no window");
    return;
  }
  this->state_ = STATE_LIGHTING;
#ifdef USE_METER_WINDOW_FINDER_FLASH
  if (this->flash_ != nullptr) {
    this->flash_->initiate_capture_sequence([this]() {
      this->state_ = STATE_WAITING;
      this->request_frame_();
    });
    return;
  }
#endif
  this->state_ = STATE_WAITING;
  this->request_frame_();
}

void MeterWindowFinder::request_frame_() {
  // The camera keeps one frame waiting, from before the flash and the new window.
  this->skip_frame_ = true;
  this->frames_ = 0;
  this->set_timeout(FRAME_TIMEOUT_ID, FRAME_TIMEOUT_MS, [this]() { this->fail_("No frame from the camera"); });
  this->camera_->request_image(camera::COMPONENT_REQUESTER);
}

void MeterWindowFinder::on_camera_image(const std::shared_ptr<camera::CameraImage> &image) {
  if (image == nullptr || (this->state_ != STATE_WAITING && this->state_ != STATE_CHECKING))
    return;
  if (this->skip_frame_) {
    this->skip_frame_ = false;
    this->camera_->request_image(camera::COMPONENT_REQUESTER);
    return;
  }
  const bool checking = this->state_ == STATE_CHECKING;
  const int expected_width = checking ? this->placement_.window_width : this->frame_width_;
  const int expected_height = checking ? this->placement_.window_height : this->frame_height_;
  int width = 0;
  int height = 0;
  if (!jpeg_size(image->get_data_buffer(), image->get_data_length(), width, height) || width != expected_width ||
      height != expected_height) {
    if (++this->frames_ < MAX_OTHER_FRAMES) {
      this->camera_->request_image(camera::COMPONENT_REQUESTER);
      return;
    }
    ESP_LOGW(TAG, "The frames are %dx%d, not %dx%d", width, height, expected_width, expected_height);
    this->cancel_timeout(FRAME_TIMEOUT_ID);
    this->fail_("Unexpected frame size");
    return;
  }
  this->cancel_timeout(FRAME_TIMEOUT_ID);
  if (checking) {
    this->release_reader_();
    return;
  }

  this->workspace_ = RAMAllocator<Workspace>().make_unique();
  if (this->workspace_ == nullptr || !this->decode_(*image)) {
    this->fail_("Could not decode the frame");
    return;
  }
  this->looks_ = 0;
  this->found_ = false;
  this->state_ = STATE_FINDING;
  if (!this->finder_model_->run(this))
    this->fail_("Could not start the finder model");
}

bool MeterWindowFinder::decode_(camera::CameraImage &image) {
  const uint32_t start = millis();
  const size_t length = image.get_data_length();
  if (length > static_cast<size_t>(INT_MAX))
    return false;
  const int divisor = decode_divisor(this->frame_width_, this->frame_height_);
  // A strip of rows at a time, shrunk here: the library's own scaling takes over 100 KB of internal RAM.
  jpeg_dec_config_t config = DEFAULT_JPEG_DEC_CONFIG();
  config.block_enable = true;
  jpeg_dec_handle_t decoder = nullptr;
  if (jpeg_dec_open(&config, &decoder) != JPEG_ERR_OK)
    return false;

  jpeg_dec_io_t io{};
  io.inbuf = image.get_data_buffer();
  io.inbuf_len = static_cast<int>(length);
  jpeg_dec_header_info_t header{};
  int strip_size = 0;
  int strips = 0;
  bool decoded = jpeg_dec_parse_header(decoder, &io, &header) == JPEG_ERR_OK &&
                 jpeg_dec_get_outbuf_len(decoder, &strip_size) == JPEG_ERR_OK &&
                 jpeg_dec_get_process_count(decoder, &strips) == JPEG_ERR_OK && strip_size > 0;
  const int strip_rows = strip_size / (this->frame_width_ * 3);
  decoded = decoded && strip_rows >= divisor && strips * strip_rows >= this->frame_height_;

  const int width = this->frame_width_ / divisor;
  const int height = this->frame_height_ / divisor;
  const size_t row_size = static_cast<size_t>(width) * 3;
  const auto allocate = [](size_t size) {
    return PixelBuffer(static_cast<uint8_t *>(heap_caps_aligned_alloc(JPEG_ALIGNMENT, size, MALLOC_CAP_SPIRAM)));
  };
  PixelBuffer strip;
  if (decoded) {
    strip = allocate(strip_size);
    this->pixels_ = allocate(row_size * height);
    decoded = strip != nullptr && this->pixels_ != nullptr;
  }
  for (int row = 0; decoded && row < this->frame_height_; row += strip_rows) {
    io.outbuf = strip.get();
    decoded = jpeg_dec_process(decoder, &io) == JPEG_ERR_OK;
    if (decoded) {
      const int rows = std::min(strip_rows, this->frame_height_ - row);
      shrink_rows(strip.get(), this->frame_width_, rows, divisor, this->pixels_.get() + row_size * (row / divisor));
    }
  }
  jpeg_dec_close(decoder);
  this->picture_ = {this->pixels_.get(), width, height};
  ESP_LOGD(TAG, "Decoded the frame to %dx%d in %" PRIu32 " ms", this->picture_.width, this->picture_.height,
           millis() - start);
  return decoded;
}

std::span<const uint8_t> MeterWindowFinder::get_model_input() {
  uint8_t *input = this->workspace_->input;
  if (this->state_ == STATE_FINDING) {
    static constexpr int SIZE = CounterLocator::INPUT_SIZE;
    const int side = this->looks_ == 0 ? 0 : close_up_size(this->counter_);
    const View view = this->looks_ == 0 ? View::whole(this->picture_) : View::around(this->counter_, side, side);
    if (!this->workspace_->scaler.scale(this->picture_, view, input, SIZE, SIZE))
      return {};
    return {input, static_cast<size_t>(SIZE) * SIZE * 3};
  }
  static constexpr size_t PIXELS = static_cast<size_t>(CUT_WIDTH) * CUT_HEIGHT;
  if (this->looks_ == 0) {
    const View view = View::around(this->counter_, std::max<int>(std::lround(this->counter_.width), 1),
                                   std::max<int>(std::lround(this->counter_.height), 1));
    if (!this->workspace_->scaler.scale(this->picture_, view, input, CUT_WIDTH, CUT_HEIGHT))
      return {};
  } else {
    // The same cut upside down.
    for (size_t i = 0; i < PIXELS / 2; i++)
      std::swap_ranges(input + i * 3, input + i * 3 + 3, input + (PIXELS - 1 - i) * 3);
  }
  return {input, PIXELS * 3};
}

bool MeterWindowFinder::on_model_result() {
  if (this->state_ == STATE_FINDING) {
    if (!this->locate_counter_())
      return false;
    this->found_ = true;
    return ++this->looks_ < LOOKS;
  }
  const TfLiteTensor *output = this->direction_model_->output_tensor(0);
  if (output == nullptr || output->type != kTfLiteUInt8)
    return false;
  // The output is higher for a counter that is upside down.
  const uint8_t level = output->data.uint8[0];
  if (this->looks_++ == 0) {
    this->direction_level_ = level;
    return true;
  }
  if (this->direction_level_ > level)
    this->counter_.degrees += 180.0f;
  return false;
}

bool MeterWindowFinder::locate_counter_() {
  Map mask{};
  Map box{};
  for (size_t i = 0; i < this->finder_model_->output_count(); i++) {
    const TfLiteTensor *tensor = this->finder_model_->output_tensor(i);
    if (tensor->type != kTfLiteUInt8 || tensor->dims->size != 4)
      continue;
    const Map map{tensor->data.uint8, tensor->params.scale, static_cast<int>(tensor->params.zero_point)};
    if (tensor->dims->data[1] == CounterLocator::MASK_SIZE && tensor->dims->data[3] == 1) {
      mask = map;
    } else if (tensor->dims->data[1] == CounterLocator::BOX_SIZE &&
               tensor->dims->data[3] == CounterLocator::BOX_CHANNELS) {
      box = map;
    }
  }
  if (mask.data == nullptr || box.data == nullptr) {
    ESP_LOGE(TAG, "The model has not the outputs of a meternet finder");
    return false;
  }
  const int side = this->looks_ == 0 ? 0 : close_up_size(this->counter_);
  const View view = this->looks_ == 0 ? View::whole(this->picture_) : View::around(this->counter_, side, side);
  Counter found{};
  if (!this->workspace_->locator.locate(mask, box, view.width, view.height, found))
    return false;
  this->counter_ = view.to_frame(found);
  ESP_LOGD(TAG, "Look %u: %.0fx%.0f at %.0f,%.0f, turned %.1f degrees", this->looks_ + 1, this->counter_.width,
           this->counter_.height, this->counter_.x, this->counter_.y, this->counter_.degrees);
  return true;
}

void MeterWindowFinder::on_model_end(bool succeeded) {
  if (this->state_ == STATE_FINDING) {
    // A close-up that shows nothing leaves the counter of the look before.
    if (!succeeded || !this->found_) {
      if (succeeded) {
        this->fail_("No counter found");
      } else {
        this->fail_("The finder model did not run", MODEL_RETRY_MS);
      }
      return;
    }
    this->looks_ = 0;
    this->state_ = STATE_DIRECTION;
    if (!this->direction_model_->run(this))
      this->fail_("Could not start the up/down model");
    return;
  }
  if (!succeeded || this->looks_ != 2) {
    this->fail_("The up/down model did not run", MODEL_RETRY_MS);
    return;
  }
  const float scale = static_cast<float>(this->frame_width_) / static_cast<float>(this->picture_.width);
  const Counter counter{this->counter_.degrees, this->counter_.x * scale, this->counter_.y * scale,
                        this->counter_.width * scale, this->counter_.height * scale};
  this->free_memory_();
  Placement placement{};
  if (!place_counter(counter, this->frame_width_, this->frame_height_, placement)) {
    this->fail_("The counter is not within the frame");
    return;
  }
  this->apply_(placement);
}

void MeterWindowFinder::apply_(const Placement &placement) {
  this->placement_ = placement;
  if (!this->camera_->set_window(placement.window_x, placement.window_y, placement.window_width,
                                 placement.window_height)) {
    this->fail_("The camera takes no window");
    return;
  }
  this->state_ = STATE_CHECKING;
  this->request_frame_();
}

void MeterWindowFinder::release_reader_() {
  const Placement &placement = this->placement_;
  this->reader_->look_at({placement.zone_x1, placement.zone_y1, placement.zone_x2, placement.zone_y2},
                         placement.rotation);
  this->reader_->set_hold(false);
  this->state_ = STATE_IDLE;
  if (!this->restoring_) {
    this->stored_ = {placement, static_cast<int16_t>(this->frame_width_), static_cast<int16_t>(this->frame_height_)};
    this->placed_ = true;
    if (!this->preference_.save(&this->stored_))
      ESP_LOGW(TAG, "Could not store where the counter is");
  }
  ESP_LOGI(TAG, "Camera window %dx%d at %d,%d, crop zone [%d,%d,%d,%d], rotation %.1f degrees", placement.window_width,
           placement.window_height, placement.window_x, placement.window_y, placement.zone_x1, placement.zone_y1,
           placement.zone_x2, placement.zone_y2, placement.rotation);
  char status[64];
  snprintf(status, sizeof(status), "Window %d,%d %dx%d, rotation %.1f", placement.window_x, placement.window_y,
           placement.window_width, placement.window_height, placement.rotation);
  this->publish_status_(status);
}

void MeterWindowFinder::free_memory_() {
  this->pixels_.reset();
  this->workspace_.reset();
  this->picture_ = {};
}

void MeterWindowFinder::fail_(const char *reason) { this->fail_(reason, RETRY_MS); }

void MeterWindowFinder::fail_(const char *reason, uint32_t retry_ms) {
  ESP_LOGW(TAG, "%s", reason);
  this->publish_status_(reason);
  this->free_memory_();
  this->state_ = STATE_IDLE;
  if (this->placed_ && !this->restoring_) {
    ESP_LOGI(TAG, "Going back to the stored window");
    this->restoring_ = true;
    this->apply_(this->stored_.placement);
    return;
  }
  this->set_timeout(RETRY_TIMEOUT_ID, retry_ms, [this]() { this->find(); });
}

void MeterWindowFinder::publish_status_(const char *status) {
  if (this->status_text_sensor_ != nullptr)
    this->status_text_sensor_->publish_state(status);
}

}  // namespace esphome::meter_window_finder

#endif  // USE_TFLITE_MICRO_HELPER && USE_TFLITE_MODEL_DOWNLOAD
