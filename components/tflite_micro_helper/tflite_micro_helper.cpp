#include "tflite_micro_helper.h"
#include "esphome/core/application.h"
#include <cstdlib>
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <esp_heap_caps.h>
#include "miniz.h"  // ROM inflate (tinfl), available on all ESP32 variants

namespace esphome::tflite_micro_helper {

static const char *const TAG = "tflite_micro_helper";

#ifdef USE_TFLITE_MODEL_SDCARD
// Where sd_mmc_card mounts the card: MOUNT_POINT in its ESP-IDF backend and the
// SD_MMC.begin() default in its Arduino backend.
static const char *const SD_CARD_MOUNT_POINT = "/sdcard";
#endif

void TFLiteMicroHelper::set_tensor_arena_size(size_t size) { this->tensor_arena_size_requested_ = size; }

void TFLiteMicroHelper::clear_model_source_() {
  this->release_model_buffer_();
  this->compressed_model_data_ = nullptr;
  this->compressed_model_length_ = 0;
#ifdef USE_TFLITE_MODEL_SDCARD
  this->sd_card_ = nullptr;
  this->sd_card_path_.clear();
#endif
  this->model_data_ = nullptr;
  this->model_length_ = 0;
}

void TFLiteMicroHelper::set_model(const uint8_t *model_data, size_t model_size) {
  this->clear_model_source_();
  this->model_data_ = model_data;
  this->model_length_ = model_size;
}

void TFLiteMicroHelper::set_compressed_model(const uint8_t *compressed_data, size_t compressed_size,
                                             size_t model_size) {
  this->clear_model_source_();
  this->compressed_model_data_ = compressed_data;
  this->compressed_model_length_ = compressed_size;
  this->model_length_ = model_size;
}

#ifdef USE_TFLITE_MODEL_SDCARD
void TFLiteMicroHelper::set_sdcard_model(sd_mmc_card::SdMmc *card, const std::string &path, size_t model_size) {
  this->clear_model_source_();
  this->sd_card_ = card;
  this->sd_card_path_ = path;
  this->model_length_ = model_size;
}
#endif

bool TFLiteMicroHelper::needs_model_buffer_() const {
#ifdef USE_TFLITE_MODEL_SDCARD
  if (this->sd_card_ != nullptr)
    return true;
#endif
  return this->compressed_model_data_ != nullptr;
}

void TFLiteMicroHelper::release_model_buffer_() {
  if (this->model_buffer_ == nullptr)
    return;
  this->model_buffer_.reset();
  this->model_data_ = nullptr;
}

uint8_t *TFLiteMicroHelper::allocate_model_buffer_() {
  // The flatbuffer must stay resident while the model is loaded, so put it in
  // PSRAM when available. TFLM expects 16-byte aligned model data.
  uint32_t caps = MemoryManager::has_psram() ? (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) : MALLOC_CAP_8BIT;
  auto *buffer = static_cast<uint8_t *>(heap_caps_aligned_alloc(16, this->model_length_, caps));
  if (buffer == nullptr) {
    ESP_LOGE(TAG, "Failed to allocate %zu bytes for the model", this->model_length_);
    return nullptr;
  }
  this->model_buffer_.reset(buffer);
  return buffer;
}

bool TFLiteMicroHelper::decompress_model_() {
  const size_t model_size = this->model_length_;
  ESP_LOGI(TAG, "Decompressing model: %zu -> %zu bytes", this->compressed_model_length_, model_size);

  uint8_t *buffer = this->allocate_model_buffer_();
  if (buffer == nullptr)
    return false;

  // The decompressor state is ~11 KB: keep it off the task stack.
  auto *inflator = static_cast<tinfl_decompressor *>(heap_caps_malloc(sizeof(tinfl_decompressor), MALLOC_CAP_8BIT));
  if (inflator == nullptr) {
    ESP_LOGE(TAG, "Failed to allocate %zu bytes for the decompressor", sizeof(tinfl_decompressor));
    this->model_buffer_.reset();
    return false;
  }
  tinfl_init(inflator);
  size_t in_size = this->compressed_model_length_;
  size_t out_size = model_size;
  uint32_t start = millis();
  tinfl_status status =
      tinfl_decompress(inflator, this->compressed_model_data_, &in_size, buffer, buffer, &out_size,
                       TINFL_FLAG_PARSE_ZLIB_HEADER | TINFL_FLAG_USING_NON_WRAPPING_OUTPUT_BUF);
  heap_caps_free(inflator);

  if (status != TINFL_STATUS_DONE || out_size != model_size) {
    ESP_LOGE(TAG, "Model decompression failed (status %d, %zu of %zu bytes)", static_cast<int>(status), out_size,
             model_size);
    this->model_buffer_.reset();
    return false;
  }

  this->model_data_ = buffer;
  ESP_LOGI(TAG, "Model decompressed in %u ms", static_cast<unsigned>(millis() - start));
  return true;
}

#ifdef USE_TFLITE_MODEL_SDCARD
bool TFLiteMicroHelper::read_model_from_sdcard_() {
  const char *path = this->sd_card_path_.c_str();
  const size_t model_size = this->model_length_;
  ESP_LOGI(TAG, "Reading model from SD card: %s (%zu bytes)", path, model_size);

  // file_size() returns (size_t) -1 when the file is missing. The expected size
  // comes from the build: a different file would fail the CRC check anyway, but
  // this gives a clearer error and avoids reading an arbitrarily large file.
  size_t file_size = this->sd_card_->file_size(path);
  if (file_size == static_cast<size_t>(-1)) {
    ESP_LOGE(TAG, "Model file not found on SD card: %s", path);
    return false;
  }
  if (file_size != model_size) {
    ESP_LOGE(TAG, "Model file %s is %zu bytes, the firmware was built for %zu bytes -- copy the matching model file",
             path, file_size, model_size);
    return false;
  }

  uint32_t start = millis();
  uint8_t *buffer = this->allocate_model_buffer_();
  if (buffer == nullptr)
    return false;

  // SdMmc::read_file() returns a std::vector, which would need a second
  // model-sized copy (it is not 16-byte aligned). Read the file straight into
  // the aligned buffer through the VFS mount of sd_mmc_card instead.
  std::string full_path = std::string(SD_CARD_MOUNT_POINT) + this->sd_card_path_;
  FILE *file = fopen(full_path.c_str(), "rb");
  if (file == nullptr) {
    ESP_LOGE(TAG, "Failed to open model file %s: %s", full_path.c_str(), strerror(errno));
    this->model_buffer_.reset();
    return false;
  }
  size_t len = fread(buffer, 1, model_size, file);
  int read_errno = ferror(file) != 0 ? errno : 0;  // before fclose(), which may change errno
  fclose(file);
  if (len != model_size) {
    ESP_LOGE(TAG, "Failed to read model file %s (%zu of %zu bytes): %s", path, len, model_size,
             read_errno != 0 ? strerror(read_errno) : "unexpected end of file");
    this->model_buffer_.reset();
    return false;
  }

  this->model_data_ = buffer;
  ESP_LOGI(TAG, "Model read from SD card in %u ms", static_cast<unsigned>(millis() - start));
  return true;
}
#endif

bool TFLiteMicroHelper::allocate_tensor_arena_() {
  ESP_LOGI(TAG, "Allocating tensor arena: %zu bytes", this->tensor_arena_size_requested_);
  this->tensor_arena_allocation_ = MemoryManager::allocate_tensor_arena(this->tensor_arena_size_requested_);
  if (!this->tensor_arena_allocation_) {
    ESP_LOGE(TAG, "Failed to allocate tensor arena");
    return false;
  }
  ESP_LOGI(TAG, "Tensor arena allocated: %zu bytes", this->tensor_arena_allocation_.actual_size);
  return true;
}

ModelConfig TFLiteMicroHelper::build_config_() {
  ModelConfig config;
  config.description = this->model_type_;
  config.output_processing = this->output_processing_;
  config.scale_factor = this->scale_factor_;
  return config;
}

bool TFLiteMicroHelper::validate_input_tensor_(const uint8_t *src_data, size_t src_size) const {
  if (!src_data) {
    ESP_LOGE(TAG, "Null input data pointer");
    return false;
  }
  const TfLiteTensor *input = this->model_handler_.input_tensor();
  if (!input) {
    ESP_LOGE(TAG, "Input tensor is null");
    return false;
  }
  if (src_size != input->bytes) {
    ESP_LOGE(TAG, "Input size mismatch: expected %zu, got %zu", input->bytes, src_size);
    return false;
  }
  if (input->type != kTfLiteUInt8 && input->type != kTfLiteInt8 && input->type != kTfLiteFloat32) {
    ESP_LOGE(TAG, "Unsupported input tensor type: %d", input->type);
    return false;
  }
  return true;
}

bool TFLiteMicroHelper::run_inference_on_buffer(const uint8_t *src_data, size_t src_size) {
  if (!this->is_model_loaded()) {
    ESP_LOGE(TAG, "Cannot run inference -- model not loaded");
    return false;
  }
  if (!this->validate_input_tensor_(src_data, src_size)) {
    return false;
  }
  TfLiteTensor *input = this->model_handler_.input_tensor();
  if (input->type == kTfLiteFloat32) {
    memcpy(input->data.f, src_data, src_size);
  } else if (input->type == kTfLiteInt8) {
    memcpy(input->data.int8, src_data, src_size);
  } else {
    memcpy(input->data.uint8, src_data, src_size);
  }
  if (this->model_handler_.invoke() != kTfLiteOk) {
    ESP_LOGE(TAG, "Model invocation failed");
    return false;
  }
  this->update_arena_stats_cache();
  return true;
}

ProcessedOutput TFLiteMicroHelper::run_inference(const uint8_t *src_data, size_t src_size) {
  if (!this->run_inference_on_buffer(src_data, src_size)) {
    return {0.0f, 0.0f};
  }
  TfLiteTensor *output = this->model_handler_.output_tensor();
  if (!output) {
    return {0.0f, 0.0f};
  }
  return this->model_handler_.process_output(output);
}

// Image model setters
void TFLiteMicroHelper::set_input_type(const std::string &t) { this->input_type_ = t; }
void TFLiteMicroHelper::set_input_channels(int c) { this->input_channels_ = c; }
void TFLiteMicroHelper::set_input_width(int w) { this->input_width_ = w; }
void TFLiteMicroHelper::set_input_height(int h) { this->input_height_ = h; }
void TFLiteMicroHelper::set_input_order(const std::string &o) { this->input_order_ = o; }
void TFLiteMicroHelper::set_normalize(bool n) { this->normalize_ = n; }
void TFLiteMicroHelper::set_invert(bool i) { this->invert_ = i; }

// Audio model setters.
// NOTE: TFLiteMicroHelper is *configuration-only* for audio (option b of the review
// plan). The setters below populate audio_config_ as a pass-through so consumers can
// read the validated values, but the streaming runtime (MRV, sliding window, stride
// management) is owned by the consumer (e.g. micro_wake_word::StreamingModel).
void TFLiteMicroHelper::set_probability_cutoff(float f) {
  // Saturating clamp [0.0, 1.0] plus NaN guard before the uint8 cast (E10).
  if (f != f) {
    f = 0.5f;  // NaN -> default midpoint
  }
  f = std::max(0.0f, std::min(1.0f, f));
  this->audio_config_.probability_cutoff = static_cast<uint8_t>(f * 255.0f);
}
void TFLiteMicroHelper::set_sliding_window_size(size_t n) { this->audio_config_.sliding_window_size = n; }
void TFLiteMicroHelper::set_features_step_size(uint8_t ms) { this->audio_config_.features_step_size = ms; }
void TFLiteMicroHelper::set_feature_count(size_t n) { this->audio_config_.feature_count = n; }

bool TFLiteMicroHelper::load_model() {
  // E2: single atomic state machine -- reject concurrent loads, only transition
  // LOADING -> READY at the very end on success.
  LoadState expected = LoadState::UNLOADED;
  if (!this->state_.compare_exchange_strong(expected, LoadState::LOADING)) {
    if (this->state_.load() == LoadState::READY) {
      ESP_LOGW(TAG, "load_model called while already loaded -- returning true");
      return true;
    }
    ESP_LOGE(TAG, "load_model called while another load is in progress");
    return false;
  }
  ESP_LOGI(TAG, "Loading TFLite model...");

  // 5.2: capture per-attempt load timing statistics.
  LoadStats stats;
  stats.load_start_ms = millis();

  if (this->needs_model_buffer_() && this->model_buffer_ == nullptr) {
    bool ok;
#ifdef USE_TFLITE_MODEL_SDCARD
    if (this->sd_card_ != nullptr) {
      ok = this->read_model_from_sdcard_();
    } else
#endif
    {
      ok = this->decompress_model_();
    }
    if (!ok) {
      stats.total_load_time_ms = millis() - stats.load_start_ms;
      this->last_load_stats_ = stats;
      this->state_.store(LoadState::UNLOADED);
      return false;
    }
  }

  if (this->model_data_ == nullptr || this->model_length_ == 0) {
    ESP_LOGE(TAG, "Model data is NULL or empty");
    stats.total_load_time_ms = millis() - stats.load_start_ms;
    this->last_load_stats_ = stats;
    this->state_.store(LoadState::UNLOADED);
    return false;
  }

  if (!this->model_handler_.verify_model_crc(this->model_data_, this->model_length_, this->expected_crc32_)) {
    ESP_LOGE(TAG, "Model CRC32 verification failed");
    // Also drops a bad RAM copy, so the next attempt inflates or reads it again.
    this->release_model_buffer_();
    stats.total_load_time_ms = millis() - stats.load_start_ms;
    this->last_load_stats_ = stats;
    this->state_.store(LoadState::UNLOADED);
    return false;
  }

  // E1: probe the actual required arena size (PSRAM-aware, replaces the old 1.5x
  // ESP32-S3 cache bump). Falls back to the configured size if probing fails.
  size_t probe_size = this->model_handler_.probe_arena_size(this->model_data_, this->tensor_arena_size_requested_);
  if (probe_size > 0 && probe_size < this->tensor_arena_size_requested_) {
    ESP_LOGI(TAG, "Probed arena size %zu bytes < configured %zu bytes -- using probed size", probe_size,
             this->tensor_arena_size_requested_);
    this->tensor_arena_size_requested_ = probe_size;
  } else if (probe_size > 0 && probe_size > this->tensor_arena_size_requested_) {
    ESP_LOGW(TAG, "Model needs %zu bytes > configured %zu bytes -- using probed size", probe_size,
             this->tensor_arena_size_requested_);
    this->tensor_arena_size_requested_ = probe_size;
  } else if (probe_size == 0) {
    ESP_LOGW(TAG, "Arena probe failed, using configured size: %zu bytes", this->tensor_arena_size_requested_);
  } else {
    ESP_LOGI(TAG, "Probed size matches configured size: %zu bytes", this->tensor_arena_size_requested_);
  }
  stats.parse_time_ms = millis() - stats.load_start_ms;

  uint32_t arena_alloc_start = millis();
  if (!this->allocate_tensor_arena_()) {
    this->release_model_buffer_();
    stats.arena_alloc_time_ms = millis() - arena_alloc_start;
    stats.total_load_time_ms = millis() - stats.load_start_ms;
    this->last_load_stats_ = stats;
    this->state_.store(LoadState::UNLOADED);
    return false;
  }
  stats.arena_alloc_time_ms = millis() - arena_alloc_start;

  ModelConfig config = this->build_config_();
  if (!this->model_handler_.load_model_with_arena(this->model_data_, this->model_length_,
                                                  this->tensor_arena_allocation_.data.get(),
                                                  this->tensor_arena_allocation_.actual_size, config)) {
    ESP_LOGE(TAG, "Failed to load model into interpreter");
    this->model_handler_.unload();
    this->tensor_arena_allocation_.data.reset();
    this->tensor_arena_allocation_.actual_size = 0;
    // After unload(), which destroys the interpreter reading the model.
    this->release_model_buffer_();
    stats.total_load_time_ms = millis() - stats.load_start_ms;
    this->last_load_stats_ = stats;
    this->state_.store(LoadState::UNLOADED);
    return false;
  }

  // Sync image config to ModelHandler for image models
  if (this->model_type_ == "image") {
    ImageModelConfig img_cfg;
    img_cfg.input_type = this->input_type_;
    img_cfg.input_channels = this->input_channels_;
    img_cfg.input_order = this->input_order_;
    img_cfg.input_size = {this->input_width_, this->input_height_};
    img_cfg.normalize = this->normalize_;
    img_cfg.invert = this->invert_;
    this->model_handler_.set_image_config(img_cfg);
  }

  stats.success = true;
  stats.total_load_time_ms = millis() - stats.load_start_ms;
  this->last_load_stats_ = stats;

  this->state_.store(LoadState::READY);
  ESP_LOGI(TAG, "Model loaded successfully");
#ifdef DEBUG_TFLITE_MICRO_HELPER
  ESP_LOGI(TAG, "Load stats: parse=%u ms, arena_alloc=%u ms, total=%u ms", stats.parse_time_ms,
           stats.arena_alloc_time_ms, stats.total_load_time_ms);
#endif
  return true;
}

void TFLiteMicroHelper::unload_model(bool reset_config) {
  ESP_LOGI(TAG, "Unloading model and freeing arena");
  this->model_handler_.unload();

  // Free the arena owned by this helper. ModelHandler::unload() only resets its
  // own (empty) allocation, so we must release the one allocated here.
  this->tensor_arena_allocation_.data.reset();
  this->tensor_arena_allocation_.actual_size = 0;

  // The RAM copy of a compressed or SD card model is only needed while it is
  // loaded; load_model() inflates or reads it again.
  this->release_model_buffer_();

  // E3: reset runtime state (stats cache + load state). Config fields (model data,
  // size, CRC, input/audio config) are intentionally preserved by default: the
  // consumer reload path (meter_reader_tflite::reload_resources) calls
  // unload_model() then load_model() without re-issuing set_model()/
  // set_expected_crc32().
  //
  // P1: when switching to a *different* model, call unload_model(true) to also
  // reset_config() -- otherwise the previous model's arena size, dimensions,
  // preprocessing, and audio config leak into the next load_model(), causing
  // incorrect inference or tensor-allocation failure.
  {
    std::scoped_lock<std::mutex> lock(this->arena_stats_mutex_);
    this->cached_arena_stats_ = ArenaStats{};
  }

  if (reset_config) {
    this->reset_config();
  }

  this->state_.store(LoadState::UNLOADED);
}

void TFLiteMicroHelper::reset_config() {
  ESP_LOGI(TAG, "Resetting model configuration to defaults");

  this->clear_model_source_();
  this->tensor_arena_size_requested_ = 100 * 1024;
  this->expected_crc32_ = 0;

  this->model_type_ = "default";
  this->input_type_ = "uint8";
  this->input_channels_ = 3;
  this->input_width_ = 32;
  this->input_height_ = 20;
  this->output_processing_ = "direct_class";
  this->scale_factor_ = 1.0f;
  this->input_order_ = "RGB";
  this->normalize_ = false;
  this->invert_ = false;

  this->image_config_ = ImageModelConfig{};
  this->audio_config_ = AudioModelConfig{};
}

ModelSpec TFLiteMicroHelper::get_model_spec() const {
  ModelSpec spec;
  spec.input_width = this->model_handler_.get_input_width();
  spec.input_height = this->model_handler_.get_input_height();
  spec.input_channels = this->model_handler_.get_input_channels();
  spec.normalize = this->model_handler_.get_image_config().normalize;
  spec.input_order = this->model_handler_.get_image_config().input_order;

  // E5: derive input type directly from the tensor type. The old heuristic
  // (bytes == num_elements * 4) mis-classified audio/3D models because
  // num_elements = 0*0*0 = 0 made the comparison always match.
  const TfLiteTensor *input = this->model_handler_.input_tensor();
  if (input != nullptr) {
    spec.input_type = (input->type == kTfLiteFloat32) ? 1 : 0;
  } else {
    spec.input_type = 0;
  }
  return spec;
}

ArenaStats TFLiteMicroHelper::get_arena_stats() const {
  std::scoped_lock<std::mutex> lock(this->arena_stats_mutex_);
  return this->cached_arena_stats_;
}

void TFLiteMicroHelper::update_arena_stats_cache() {
  ArenaStats stats;
  stats.total_size = this->tensor_arena_allocation_.actual_size;
  stats.used_bytes = this->model_handler_.get_arena_used_bytes();
  stats.wasted_bytes = (stats.total_size > stats.used_bytes) ? (stats.total_size - stats.used_bytes) : 0;
  stats.efficiency = (stats.total_size > 0) ? (100.0f * stats.used_bytes / stats.total_size) : 0.0f;
  std::scoped_lock<std::mutex> lock(this->arena_stats_mutex_);
  this->cached_arena_stats_ = stats;
}

void TFLiteMicroHelper::report_memory_status() {
  MemoryManager::report_memory_status(this->tensor_arena_size_requested_, this->tensor_arena_allocation_.actual_size,
                                      this->model_handler_.get_arena_used_bytes(), this->model_length_);

  // 5.1: monitor heap fragmentation -- warn when the largest contiguous free
  // block can no longer satisfy the arena requirement. Query the heap the
  // arena was actually allocated from (PSRAM vs internal) to avoid false
  // warnings when internal RAM is fragmented but PSRAM has sufficient free
  // contiguous space.
  uint32_t heap_caps = this->tensor_arena_allocation_.from_psram ? MALLOC_CAP_SPIRAM : MALLOC_CAP_INTERNAL;
  size_t total_free = heap_caps_get_free_size(heap_caps);
  size_t max_block = heap_caps_get_largest_free_block(heap_caps);

  ESP_LOGD(TAG, "Heap status - Total free: %zu bytes, Largest block: %zu bytes", total_free, max_block);

  if (max_block < this->tensor_arena_size_requested_) {
    ESP_LOGW(TAG, "WARNING: Largest free block (%zu) < required arena size (%zu)", max_block,
             this->tensor_arena_size_requested_);
  }
}

}  // namespace esphome::tflite_micro_helper
