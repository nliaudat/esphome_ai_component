#include "autoconfig.h"

#ifdef USE_METER_READER_TFLITE_AUTOCONFIG

#include <algorithm>
#include <cinttypes>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstring>

#include <esp_heap_caps.h>
#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
#include <esp_jpeg_dec.h>
#endif

#include "esphome/components/network/util.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::meter_reader_tflite_autoconfig {

ESPHOME_LOG_TAG(TAG, "meter_reader_tflite_autoconfig");

static constexpr uint32_t FRAME_TIMEOUT_MS = 15000;
static constexpr uint32_t RETRY_MS = 10 * 60 * 1000;
#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
// After a model that did not run, mostly because its download broke off.
static constexpr uint32_t MODEL_RETRY_MS = 60 * 1000;
#endif
static constexpr uint32_t FRAME_TIMEOUT_ID = 1;
static constexpr uint32_t RETRY_TIMEOUT_ID = 2;
static constexpr uint32_t LIGHT_TIMEOUT_ID = 3;
// A window takes effect within the frames the camera has in progress.
static constexpr uint8_t MAX_OTHER_FRAMES = 6;
#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
// The whole frame, then two close-ups, each around what the look before found.
static constexpr uint8_t LOOKS = 3;
static constexpr int CUT_WIDTH = 320;
static constexpr int CUT_HEIGHT = 48;
static constexpr size_t JPEG_ALIGNMENT = 16;
// A counter tilted by less than this from a quarter turn, none included, is read at that quarter turn.
static constexpr float MIN_ROTATION = 5.0f;
// A search needs more PSRAM than a chip of 4 MB has; this is a little under what one of 8 MB offers.
static constexpr size_t MIN_PSRAM = 7 * 1024 * 1024;

#endif

#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
void MeterReaderTFLiteAutoconfig::PixelDeleter::operator()(uint8_t *data) const { heap_caps_free(data); }
#endif

void MeterReaderTFLiteAutoconfig::setup() {
#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  const size_t psram = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
  if (psram < MIN_PSRAM) {
    // The reader is not put on hold: it still works with zones set by hand.
    ESP_LOGE(TAG, "A search needs 8 MB of PSRAM; this board has %zu bytes", psram);
    this->publish_status_("Needs 8 MB of PSRAM");
    this->mark_failed();
    return;
  }
#endif
  this->reader_->set_hold(true);
  this->camera_->add_listener(this);
  this->preference_ = global_preferences->make_preference<Stored>(fnv1_hash("meter_reader_tflite_autoconfig"));
  this->placed_ = this->preference_.load(&this->stored_) && this->stored_.frame_width == this->frame_width_ &&
                  this->stored_.frame_height == this->frame_height_;
  this->placed_ = this->placed_ && this->stored_.digit_count <= MAX_DIGITS;
  if (!this->placed_) {
    this->find();
    return;
  }
  this->disable_loop();
  this->restoring_ = true;
  this->apply_(this->stored_.placement);
}

void MeterReaderTFLiteAutoconfig::dump_config() {
  ESP_LOGCONFIG(TAG,
                "Meter Reader TFLite Autoconfig:\n"
                "  Frame: %dx%d",
                this->frame_width_, this->frame_height_);
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  ESP_LOGCONFIG(TAG, "  Server: %s", this->server_url_);
#endif
  if (this->placed_) {
    const Placement &placement = this->stored_.placement;
    ESP_LOGCONFIG(TAG,
                  "  Camera window: %dx%d at %d,%d\n"
                  "  Counter: [%d,%d,%d,%d]\n"
                  "  Rotation: %.1f degrees",
                  placement.window_width, placement.window_height, placement.window_x, placement.window_y,
                  placement.zone_x1, placement.zone_y1, placement.zone_x2, placement.zone_y2, placement.rotation);
    ESP_LOGCONFIG(TAG, "  Wheels: %u", this->stored_.digit_count);
  }
  LOG_TEXT_SENSOR("  ", "Status", this->status_text_sensor_);
}

void MeterReaderTFLiteAutoconfig::find() {
  if (this->is_failed()) {
    ESP_LOGW(TAG, "Searching is not possible on this board");
    return;
  }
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

void MeterReaderTFLiteAutoconfig::loop() {
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  if (this->state_ == STATE_SERVER) {
    this->poll_server_();
    return;
  }
#endif
  if (this->state_ != STATE_STARTING) {
    this->disable_loop();
    return;
  }
  // The models are downloaded, and the reader shares the camera and the flash.
  if (!network::is_connected() || this->reader_->is_changing() || this->reader_->is_busy())
    return;
#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  // The reader's model and buffers make room for the search's. Unloading may take several loops.
  if (this->reader_->is_loaded()) {
    this->unloaded_reader_ = true;
    this->reader_->unload_resources();
    return;
  }
#endif
  this->disable_loop();
  if (!this->camera_->reset_window()) {
    this->fail_("The camera takes no window");
    return;
  }
  this->light_and_request_(STATE_WAITING);
}

void MeterReaderTFLiteAutoconfig::light_and_request_(State waiting) {
  this->state_ = STATE_LIGHTING;
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_FLASH
  if (this->flash_ != nullptr && !this->lit_) {
    // On once, until the search ends: not a capture sequence, which switches off a fixed time after its request.
    this->lit_ = true;
    this->flash_->enable_flash();
    this->set_timeout(LIGHT_TIMEOUT_ID, this->flash_->get_flash_pre_time(), [this, waiting]() {
      this->state_ = waiting;
      this->request_frame_();
    });
    return;
  }
#endif
  this->state_ = waiting;
  this->request_frame_();
}

void MeterReaderTFLiteAutoconfig::light_off_() {
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_FLASH
  // Only a light that a search switched on: a restart's stored window needs none.
  if (this->lit_) {
    this->lit_ = false;
    this->flash_->disable_flash();
  }
#endif
}

void MeterReaderTFLiteAutoconfig::request_frame_() {
  // The camera keeps one frame waiting, from before the flash and the new window.
  this->skip_frame_ = true;
  this->frames_ = 0;
  this->set_timeout(FRAME_TIMEOUT_ID, FRAME_TIMEOUT_MS, [this]() { this->fail_("No frame from the camera"); });
  this->camera_->request_image(camera::COMPONENT_REQUESTER);
}

void MeterReaderTFLiteAutoconfig::on_camera_image(const std::shared_ptr<camera::CameraImage> &image) {
  const bool windowed = this->state_ == STATE_CHECKING || this->state_ == STATE_DIGIT_FRAME;
  if (image == nullptr || (this->state_ != STATE_WAITING && !windowed))
    return;
  if (this->skip_frame_) {
    this->skip_frame_ = false;
    this->camera_->request_image(camera::COMPONENT_REQUESTER);
    return;
  }
  const int expected_width = windowed ? this->placement_.window_width : this->frame_width_;
  const int expected_height = windowed ? this->placement_.window_height : this->frame_height_;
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
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  // The server's answer holds the zones too: the window's frame only confirms the window.
  if (windowed) {
    this->release_reader_();
  } else {
    this->send_frame_(*image);
  }
}
#else
  if (this->state_ == STATE_DIGIT_FRAME) {
    this->find_digits_(*image);
    return;
  }
  // The first frame of a new window may still be exposed for the whole picture: take another one for the wheels.
  if (this->state_ == STATE_CHECKING && !this->restoring_) {
    this->light_and_request_(STATE_DIGIT_FRAME);
    return;
  }
  if (windowed) {
    this->release_reader_();
    return;
  }

  this->workspace_ = RAMAllocator<Workspace>().make_unique();
  if (this->workspace_ == nullptr || !this->decode_(*image, this->frame_width_, this->frame_height_)) {
    this->fail_("Could not decode the frame");
    return;
  }
  this->looks_ = 0;
  this->found_ = false;
  this->state_ = STATE_FINDING;
  if (!this->finder_model_->run(this))
    this->fail_("Could not start the finder model");
}

bool MeterReaderTFLiteAutoconfig::decode_(camera::CameraImage &image, int frame_width, int frame_height) {
  const uint32_t start = millis();
  const size_t length = image.get_data_length();
  if (length > static_cast<size_t>(INT_MAX))
    return false;
  const int divisor = decode_divisor(frame_width, frame_height);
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
  const int strip_rows = strip_size / (frame_width * 3);
  decoded = decoded && strip_rows >= divisor && strips * strip_rows >= frame_height;

  const int width = frame_width / divisor;
  const int height = frame_height / divisor;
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
  for (int row = 0; decoded && row < frame_height; row += strip_rows) {
    io.outbuf = strip.get();
    decoded = jpeg_dec_process(decoder, &io) == JPEG_ERR_OK;
    if (decoded) {
      const int rows = std::min(strip_rows, frame_height - row);
      shrink_rows(strip.get(), frame_width, rows, divisor, this->pixels_.get() + row_size * (row / divisor));
    }
  }
  jpeg_dec_close(decoder);
  this->picture_ = {this->pixels_.get(), width, height};
  ESP_LOGD(TAG, "Decoded the frame to %dx%d in %" PRIu32 " ms", this->picture_.width, this->picture_.height,
           millis() - start);
  return decoded;
}

std::span<const uint8_t> MeterReaderTFLiteAutoconfig::get_model_input() {
  if (this->state_ == STATE_DIGITS)
    return {this->digit_input_.get(), static_cast<size_t>(DIGIT_INPUT_SIZE) * DIGIT_INPUT_SIZE * 3};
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

bool MeterReaderTFLiteAutoconfig::on_model_result() {
  if (this->state_ == STATE_DIGITS) {
    this->found_ = this->locate_digits_();
    return false;
  }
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

bool MeterReaderTFLiteAutoconfig::locate_counter_() {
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

void MeterReaderTFLiteAutoconfig::on_model_end(bool succeeded) {
  if (this->state_ == STATE_DIGITS) {
    // Fewer wheels than this are not a counter.
    static constexpr int MIN_DIGITS = 3;
    if (!succeeded || !this->found_) {
      this->fail_("The digit-box model did not run", MODEL_RETRY_MS);
    } else if (this->digit_count_ < MIN_DIGITS) {
      this->fail_("No digit wheels found");
    } else {
      this->release_reader_();
    }
    return;
  }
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
  // The window was placed around the tilted counter, so it still holds all of it.
  // The same near a quarter turn, which is then done exactly, by the decoder.
  const float quarter = std::round(placement.rotation / 90.0f) * 90.0f;
  if (std::fabs(placement.rotation - quarter) < MIN_ROTATION)
    placement.rotation = quarter;
  this->apply_(placement);
}

#endif  // the search on the device

void MeterReaderTFLiteAutoconfig::apply_(const Placement &placement) {
  this->placement_ = placement;
  if (!this->camera_->set_window(placement.window_x, placement.window_y, placement.window_width,
                                 placement.window_height)) {
    this->fail_("The camera takes no window");
    return;
  }
  this->state_ = STATE_CHECKING;
  this->request_frame_();
}

#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
void MeterReaderTFLiteAutoconfig::find_digits_(camera::CameraImage &image) {
  static constexpr size_t SIZE = static_cast<size_t>(DIGIT_INPUT_SIZE) * DIGIT_INPUT_SIZE * 3;
  this->digit_input_ = RAMAllocator<uint8_t>().make_unique_array_for_overwrite(SIZE);
  auto row = RAMAllocator<float>().make_unique_array_for_overwrite(DIGIT_INPUT_SIZE * 3);
  if (this->digit_input_ == nullptr || row == nullptr ||
      !this->decode_(image, this->placement_.window_width, this->placement_.window_height) ||
      !prepare_digit_input(this->picture_, this->placement_.rotation, this->digit_input_.get(), row.get(),
                           this->digit_place_)) {
    this->fail_("Could not decode the frame");
    return;
  }
  // The model needs the memory of the decoded frame.
  this->pixels_.reset();
  this->picture_ = {};
  this->found_ = false;
  this->digit_count_ = 0;
  this->state_ = STATE_DIGITS;
  // The model's arena is one block of about 5.5 MB: what a search that fails for memory had.
  ESP_LOGD(TAG, "PSRAM before the digit-box model: %zu bytes free, largest block %zu",
           heap_caps_get_free_size(MALLOC_CAP_SPIRAM), heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
  if (!this->digit_model_->run(this))
    this->fail_("Could not start the digit-box model");
}

bool MeterReaderTFLiteAutoconfig::locate_digits_() {
  Map heat{};
  Map box{};
  for (size_t i = 0; i < this->digit_model_->output_count(); i++) {
    const TfLiteTensor *tensor = this->digit_model_->output_tensor(i);
    if (tensor->type != kTfLiteUInt8 || tensor->dims->size != 4 || tensor->dims->data[1] != DIGIT_MAP_SIZE)
      continue;
    const Map map{tensor->data.uint8, tensor->params.scale, static_cast<int>(tensor->params.zero_point)};
    if (tensor->dims->data[3] == 1) {
      heat = map;
    } else if (tensor->dims->data[3] == DIGIT_BOX_CHANNELS) {
      box = map;
    }
  }
  auto locator = RAMAllocator<DigitLocator>().make_unique();
  if (heat.data == nullptr || box.data == nullptr || locator == nullptr) {
    ESP_LOGE(TAG, "Could not read the outputs of the digit-box model");
    return false;
  }
  this->digit_count_ = locator->locate(heat, box, this->digit_place_, this->digits_);
  // The wheels were found on the decoded picture, which is a wide window shrunk: back to the window's pixels.
  const int divisor = decode_divisor(this->placement_.window_width, this->placement_.window_height);
  for (int i = 0; i < this->digit_count_; i++) {
    Zone &zone = this->digits_[i];
    zone = {zone.x1 * divisor, zone.y1 * divisor, zone.x2 * divisor, zone.y2 * divisor};
  }
  ESP_LOGD(TAG, "Found %d wheels", this->digit_count_);
  return true;
}

#endif  // the search on the device

void MeterReaderTFLiteAutoconfig::release_reader_() {
  const Placement &placement = this->placement_;
  Stored stored{placement, static_cast<int16_t>(this->frame_width_), static_cast<int16_t>(this->frame_height_), 0, {}};
  if (this->restoring_) {
    stored = this->stored_;
  } else {
    stored.digit_count = this->digit_count_;
    for (int i = 0; i < this->digit_count_; i++) {
      const Zone &zone = this->digits_[i];
      stored.digits[i][0] = zone.x1;
      stored.digits[i][1] = zone.y1;
      stored.digits[i][2] = zone.x2;
      stored.digits[i][3] = zone.y2;
    }
  }
  std::string zones = "[";
  for (int i = 0; i < stored.digit_count; i++) {
    char zone[32];
    snprintf(zone, sizeof(zone), "%s[%d,%d,%d,%d]", i == 0 ? "" : ",", stored.digits[i][0], stored.digits[i][1],
             stored.digits[i][2], stored.digits[i][3]);
    zones += zone;
  }
  zones += "]";
#ifndef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  this->digit_input_.reset();
#endif
  ESP_LOGI(TAG, "Crop zones: %s", zones.c_str());
  this->reader_->look_at(zones, placement.rotation, placement.window_width, placement.window_height);
  this->light_off_();
  this->reader_->set_hold(false);
  // One that was unloaded before the search, by hand, stays so.
  if (this->unloaded_reader_) {
    this->unloaded_reader_ = false;
    this->reader_->reload_resources();
  }
  this->state_ = STATE_IDLE;
  if (!this->restoring_) {
    this->stored_ = stored;
    this->placed_ = true;
    // Written to flash now, not at the next flash_write_interval: a power cut before then would lose the search.
    if (!this->preference_.save(&this->stored_) || !global_preferences->sync())
      ESP_LOGW(TAG, "Could not store where the counter is");
  }
  ESP_LOGI(TAG, "Camera window %dx%d at %d,%d, crop zone [%d,%d,%d,%d], rotation %.1f degrees", placement.window_width,
           placement.window_height, placement.window_x, placement.window_y, placement.zone_x1, placement.zone_y1,
           placement.zone_x2, placement.zone_y2, placement.rotation);
  char status[80];
  snprintf(status, sizeof(status), "Window %d,%d %dx%d, rotation %.1f", placement.window_x, placement.window_y,
           placement.window_width, placement.window_height, placement.rotation);
  const size_t used = strlen(status);
  snprintf(status + used, sizeof(status) - used, ", %u wheels", this->stored_.digit_count);
  this->publish_status_(status);
}

void MeterReaderTFLiteAutoconfig::free_memory_() {
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
  // Only after the task has set done: it writes into the call until then.
  this->call_.reset();
#else
  this->pixels_.reset();
  this->workspace_.reset();
  this->digit_input_.reset();
  this->picture_ = {};
#endif
}

void MeterReaderTFLiteAutoconfig::fail_(const char *reason) { this->fail_(reason, RETRY_MS); }

void MeterReaderTFLiteAutoconfig::fail_(const char *reason, uint32_t retry_ms) {
  ESP_LOGW(TAG, "%s", reason);
  this->publish_status_(reason);
  this->light_off_();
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

void MeterReaderTFLiteAutoconfig::publish_status_(const char *status) {
  if (this->status_text_sensor_ != nullptr)
    this->status_text_sensor_->publish_state(status);
}

}  // namespace esphome::meter_reader_tflite_autoconfig

#endif  // USE_METER_READER_TFLITE_AUTOCONFIG
