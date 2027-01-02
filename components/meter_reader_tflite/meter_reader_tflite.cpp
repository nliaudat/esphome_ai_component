#include "meter_reader_tflite.h"
// Only present when the user wired `crop_zones_global` to a globals entry; that
// entry is what loads the `globals` component (it is MULTI_CONF, so it cannot be
// auto-loaded without forcing every user to declare one).
#ifdef USE_METER_READER_CROP_ZONES_GLOBAL
#include "esphome/components/globals/globals_component.h"
#endif
#include "esphome/core/application.h"

#include <esp_heap_caps.h>
#include <esp_cache.h>

#include <numeric>
#include <cmath>

#ifdef USE_WEB_SERVER
#include "esphome/components/esp32_camera_utils/preview_web_handler.h"
#endif

// Add missing include for DrawingUtils
#if !defined(USE_HOST) && defined(USE_CAMERA_DRAWING)
#include "esphome/components/esp32_camera_utils/drawing_utils.h"
#endif

namespace esphome {
namespace meter_reader_tflite {

static const char *const TAG = "meter_reader_tflite";

// RAII ScopedTimer -- replaces METER_DURATION_START/END macros
class ScopedTimer {
 public:
  ScopedTimer(const char *name) : name_(name), start_(millis()) {}
  ~ScopedTimer() { ESP_LOGD(TAG, "%s took %u ms", this->name_, static_cast<unsigned>(millis() - this->start_)); }
  uint32_t start_time() const { return this->start_; }

 private:
  const char *name_;
  uint32_t start_;
};

#ifdef SUPPORT_DOUBLE_BUFFERING
// Dynamic object pools for InferenceJob and InferenceResult
using InferenceJob = MeterReaderTFLite::InferenceJob;
using InferenceResult = MeterReaderTFLite::InferenceResult;

// Forward declaration of free functions for custom deleters
static void free_inference_job(InferenceJob *job);
static void free_inference_result(InferenceResult *res);

// Safe Ptr Types with Custom Deleters
using InferenceJobPtr = std::unique_ptr<InferenceJob, decltype(&free_inference_job)>;
using InferenceResultPtr = std::unique_ptr<InferenceResult, decltype(&free_inference_result)>;

// Pool size determined at runtime based on available memory
static std::atomic<size_t> INFERENCE_POOL_SIZE{4};  // Will be adjusted in setup
static constexpr size_t MIN_POOL_SIZE = 2;
static constexpr size_t MAX_POOL_SIZE = 8;

// Dynamic pool arrays (allocated at setup)
static std::unique_ptr<InferenceJob[]> inference_job_pool;
static std::unique_ptr<bool[]> inference_job_used;
static std::unique_ptr<InferenceResult[]> inference_result_pool;
static std::unique_ptr<bool[]> inference_result_used;

// Pool efficiency statistics
static std::atomic<uint32_t> pool_job_hits{0};
static std::atomic<uint32_t> pool_job_misses{0};
static std::atomic<uint32_t> pool_result_hits{0};
static std::atomic<uint32_t> pool_result_misses{0};

// Calculate optimal pool size based on available RAM
// Conservative for ESP32, more aggressive for ESP32-S3 with PSRAM
static size_t calculate_optimal_pool_size() {
  size_t free_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
  size_t free_internal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  size_t total_free = free_psram + free_internal;

  ESP_LOGD(TAG, "Memory available - PSRAM: %zu KB, Internal: %zu KB", free_psram / 1024, free_internal / 1024);

  // Each pool entry uses ~1-2KB (frame shared_ptr + crops vector + metadata)
  // Strategy: Very conservative on ESP32, moderate on ESP32-S3

  if (free_psram > 4 * 1024 * 1024) {
    // ESP32-S3 with >4MB PSRAM - can afford larger pool
    ESP_LOGI(TAG, "High PSRAM detected, using MAX pool size");
    return MAX_POOL_SIZE;
  } else if (free_psram > 2 * 1024 * 1024) {
    // ESP32-S3 with >2MB PSRAM - moderate pool
    ESP_LOGI(TAG, "Moderate PSRAM detected, using 6-entry pool");
    return 6;
  } else if (free_internal > 200 * 1024) {
    // ESP32 with good internal RAM - standard pool
    ESP_LOGI(TAG, "Sufficient internal RAM, using 4-entry pool");
    return 4;
  } else if (free_internal > 150 * 1024) {
    // ESP32 with limited RAM - conservative pool
    ESP_LOGW(TAG, "Limited internal RAM, using 3-entry pool");
    return 3;
  } else {
    // Very limited RAM - minimal pool
    ESP_LOGW(TAG, "Low memory detected, using MIN pool size");
    return MIN_POOL_SIZE;
  }
}

// Mutex protecting pool arrays from cross-core data races
static std::mutex pool_mutex;

static InferenceJobPtr allocate_inference_job() {
  {
    std::lock_guard<std::mutex> lock(pool_mutex);
    for (size_t i = 0; i < INFERENCE_POOL_SIZE.load(); ++i) {
      if (!inference_job_used[i]) {
        inference_job_used[i] = true;
        inference_job_pool[i].frame = nullptr;
        inference_job_pool[i].crops.clear();
        inference_job_pool[i].start_time = 0;
        pool_job_hits++;
        return InferenceJobPtr(&inference_job_pool[i], free_inference_job);
      }
    }
  }

  pool_job_misses++;
  uint32_t total = pool_job_hits + pool_job_misses;
  if (total > 0 && (total % 100 == 0)) {  // Log every 100 allocations
    ESP_LOGW(TAG, "InferenceJob pool exhausted (efficiency: %.1f%%) -- allocating on heap",
             100.0f * pool_job_hits / total);
  }
  ESP_LOGI(TAG, "Pool exhausted. Allocating new InferenceJob on heap.");
  return InferenceJobPtr(new InferenceJob(), free_inference_job);
}

static void free_inference_job(InferenceJob *job) {
  // Release resources immediately to free up camera framebuffer
  job->frame.reset();
  job->crops.clear();

  {
    std::lock_guard<std::mutex> lock(pool_mutex);
    for (size_t i = 0; i < INFERENCE_POOL_SIZE.load(); ++i) {
      if (job == &inference_job_pool[i]) {
        inference_job_used[i] = false;
        return;
      }
    }
  }
  // Not from pool -- heap-allocated fallback
  delete job;
}

static InferenceResultPtr allocate_inference_result() {
  {
    std::lock_guard<std::mutex> lock(pool_mutex);
    for (size_t i = 0; i < INFERENCE_POOL_SIZE.load(); ++i) {
      if (!inference_result_used[i]) {
        inference_result_used[i] = true;
        inference_result_pool[i].inference_time = 0;
        inference_result_pool[i].success = false;
        // Force memory release by swapping with empty temporary,
        // ensuring no hidden capacity grows indefinitely in the pool.
        inference_result_pool[i].readings = {};
        inference_result_pool[i].probabilities = {};
        pool_result_hits++;
        return InferenceResultPtr(&inference_result_pool[i], free_inference_result);
      }
    }
  }

  pool_result_misses++;
  uint32_t total = pool_result_hits + pool_result_misses;
  if (total > 0 && (total % 100 == 0)) {  // Log every 100 allocations
    ESP_LOGW(TAG, "InferenceResult pool exhausted (efficiency: %.1f%%) -- allocating on heap",
             100.0f * pool_result_hits / total);
  }
  return InferenceResultPtr(new InferenceResult(), free_inference_result);
}

static void free_inference_result(InferenceResult *res) {
  {
    std::lock_guard<std::mutex> lock(pool_mutex);
    for (size_t i = 0; i < INFERENCE_POOL_SIZE.load(); ++i) {
      if (res == &inference_result_pool[i]) {
        inference_result_used[i] = false;
        return;
      }
    }
  }
  // Not from pool -- heap-allocated fallback
  delete res;
}

// Only called while no inference task exists, so no job or result is in use.
static void allocate_inference_pools() {
  INFERENCE_POOL_SIZE.store(calculate_optimal_pool_size());
  ESP_LOGI(TAG, "Auto-configured inference pool size: %zu entries", INFERENCE_POOL_SIZE.load());

  std::lock_guard<std::mutex> lock(pool_mutex);
  // make_unique value-initializes, so every "used" flag starts false.
  inference_job_pool = std::make_unique<InferenceJob[]>(INFERENCE_POOL_SIZE.load());
  inference_result_pool = std::make_unique<InferenceResult[]>(INFERENCE_POOL_SIZE.load());
  inference_job_used = std::make_unique<bool[]>(INFERENCE_POOL_SIZE.load());
  inference_result_used = std::make_unique<bool[]>(INFERENCE_POOL_SIZE.load());
}

#endif

// Named constants for better readability (compile-time only)
static constexpr uint32_t MODEL_LOAD_DELAY_MS = 10000;
// Longest wait for a background inference result before the frame state is released.
[[maybe_unused]] static constexpr uint32_t PROCESSING_TIMEOUT_MS = 60000;

// Named constants for calibration timing (single source of truth -- .cpp only)
static constexpr uint32_t CALIBRATION_START_PRE_MS = 500;
static constexpr uint32_t CALIBRATION_END_PRE_MS = 100;
static constexpr uint32_t CALIBRATION_STEP_PRE_MS = 100;

static constexpr uint32_t CALIBRATION_START_POST_MS = 500;
static constexpr uint32_t CALIBRATION_END_POST_MS = 100;
static constexpr uint32_t CALIBRATION_STEP_POST_MS = 100;

void MeterReaderTFLite::setup() {
  ESP_LOGI(TAG, "Setting up Meter Reader TFLite (Refactored)...");

  // 1. Initial Config
  if (this->camera_coord_.get_width() == 0) {
    ESP_LOGE(TAG, "Camera dimensions not set!");
    if (this->main_logs_)
      this->main_logs_->publish_state("CRITICAL: Camera dimensions not set!");
    this->mark_failed();
    return;
  }

  // 2. Load Model
  // Load model first to ensure we can retrieve input specifications for camera configuration.
  ESP_LOGI(TAG, "Model loading will begin in %u ms...", static_cast<unsigned>(MODEL_LOAD_DELAY_MS));
  // Delayed to ensure WiFi logger captures these startup logs
  this->set_timeout(MODEL_LOAD_DELAY_MS, [this]() {
    ESP_LOGI(TAG, "Starting model loading...");
    esphome::App.feed_wdt();  // Feed before potentially long load
    if (!this->tflite_coord_.load_model()) {
      this->mark_failed();
      return;
    }

    // After model loaded, we have input specs. Update CameraCoord.
    auto spec = this->tflite_coord_.get_model_spec();

    // The camera is running by now, so a window's effect on the frame size is known.
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG
    // Not over the window the autoconfig has already set.
    if (this->esp32_camera_utils_ && !this->view_given_) {
#else
    if (this->esp32_camera_utils_) {
#endif
      const auto size = this->esp32_camera_utils_->published_frame_size(this->camera_coord_.get_width(),
                                                                        this->camera_coord_.get_height());
      // Updates the current size only; the full frame stays the one a window reset restores.
      this->camera_coord_.set_config(size.first, size.second, this->camera_coord_.get_format());
    }

    // [MOVED] Sync Rotation FIRST
    if (this->esp32_camera_utils_) {
      this->rotation_ = this->esp32_camera_utils_->get_rotation();
      ESP_LOGI(TAG, "Synced rotation from esp32_camera_utils: %.1f", this->rotation_);
      this->camera_coord_.set_rotation(this->rotation_);
    }

    // Pass preview setting to coordinator to enable caching if needed
    this->camera_coord_.set_enable_preview(this->generate_preview_);

    // Use consolidated helper (replaces 4 copies of ImageProcessorConfig construction)
    // The runtime's InputType enum is mapped onto ImageProcessorInputType here.
    int processor_input_type = TFLiteCoordinator::to_processor_input_type(spec.input_type);
    this->refresh_image_processor_config(processor_input_type);
    this->resource_state_ = ResourceState::LOADED;

// Setup Web Server Preview
#ifdef USE_WEB_SERVER
    if (this->web_server_) {
      this->web_server_->add_handler(
          new esphome::esp32_camera_utils::PreviewWebHandler([this]() { return this->get_preview_image(); }));
    }
    // Kick off frame capture immediately so preview is available without waiting for first poll cycle
    if (this->generate_preview_) {
      this->frame_state_.store(FrameState::REQUESTED);
      this->last_request_time_ = millis();
      this->camera_coord_.request_image();
      ESP_LOGI(TAG, "Preview mode: immediate frame requested");
    }
#endif

// Print debug info on success (legacy behavior)
#ifdef DEBUG_METER_READER_TFLITE
    this->print_debug_info();
#endif

// Publish static memory stats
#ifdef DEBUG_METER_READER_MEMORY
    if (this->tensor_arena_size_sensor_) {
      this->tensor_arena_size_sensor_->publish_state(this->tflite_coord_.get_tensor_arena_size());
    }
#endif
  });

  // 3. Setup Validation
  // Validation is now handled by external component wrapped in coordinator

  // 4. Setup Camera Callback

  // 5. Setup Flashlight Coordinator Callback
  this->flashlight_coord_.set_request_frame_callback([this]() {
    this->frame_state_.store(FrameState::REQUESTED);
    this->last_request_time_ = millis();
    this->camera_coord_.request_image();
    ESP_LOGD(TAG, "Frame requested via coordinator callback");
  });

#ifdef SUPPORT_DOUBLE_BUFFERING

  // 6. Setup Inference Object Pools
  allocate_inference_pools();

  // 7. Setup Double Buffering Pipeline
  this->start_inference_pipeline();
#endif

  // 8. Setup Dynamic Resource Buttons
  if (this->unload_button_) {
    this->unload_button_->add_on_press_callback([this]() { this->unload_resources(); });
  }
  if (this->reload_button_) {
    this->reload_button_->add_on_press_callback([this]() { this->reload_resources(); });
  }
}

void MeterReaderTFLite::set_camera(camera::Camera *camera) {  // -> CameraCoord callback
  this->camera_coord_.set_camera(static_cast<esp32_camera::ESP32Camera *>(camera));
  // Register listener
  ESP_LOGD(TAG, "Registering CameraListener for MeterReaderTFLite");
  camera->add_listener(this);
}

void MeterReaderTFLite::set_debug(bool debug) {
  this->debug_ = debug;
  // The referenced model's verbose logging is set by `debug:` on its
  // tflite_micro_runtime entry, not by this component's option.
  this->camera_coord_.set_debug(debug);
  this->flashlight_coord_.set_debug(debug);

// Also enable legacy debug mode if it exists but ideally we use debug_ everywhere
#ifdef DEBUG_METER_READER_TFLITE
  this->set_debug_mode(debug);
#endif
}

void MeterReaderTFLite::on_camera_image(const std::shared_ptr<camera::CameraImage> &image) {
  std::lock_guard<std::mutex> lock(this->frame_mutex_);
  FrameState expected = FrameState::REQUESTED;
  if (this->frame_state_.compare_exchange_strong(expected, FrameState::AVAILABLE)) {
    this->pending_frame_ = image;
    this->pending_frame_acquisition_time_ = millis();
  }
}

#ifdef USE_METER_READER_TFLITE_AUTOCONFIG
bool MeterReaderTFLite::is_busy() const {
#ifdef USE_DATA_COLLECTOR
  if (this->collection_state_.load() != COLLECTION_IDLE)
    return true;
#endif
  // Setup Mode keeps the flash on for good.
  return this->frame_state_.load() != FrameState::IDLE ||
         (!this->generate_preview_ && this->flashlight_coord_.is_active());
}

void MeterReaderTFLite::set_hold(bool hold) {
  this->hold_ = hold;
  // A preview or a forced reading under way would switch the light off in the middle of a search.
  if (hold)
    this->flashlight_coord_.cancel_manual_sequences();
}

void MeterReaderTFLite::look_at(const std::string &zones_json, float rotation, int width, int height) {
  this->view_given_ = true;
  this->rotation_ = rotation;
  this->camera_coord_.set_rotation(rotation);
  this->camera_coord_.set_config(width, height, this->camera_coord_.get_format());
  if (this->esp32_camera_utils_)
    this->esp32_camera_utils_->set_rotation(rotation);
  // Before the model is loaded, the load takes these over.
  if (this->resource_state_ == ResourceState::LOADED) {
    auto spec = this->tflite_coord_.get_model_spec();
    this->refresh_image_processor_config(TFLiteCoordinator::to_processor_input_type(spec.input_type));
  }
  this->set_crop_zones(zones_json);
}
#endif  // USE_METER_READER_TFLITE_AUTOCONFIG

void MeterReaderTFLite::update() {
  ESP_LOGD(TAG, "Update triggered (Interval cycle)");
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG
  if (this->hold_) {
    ESP_LOGD(TAG, "On hold; skipping this reading");
    return;
  }
#endif
  if (this->crop_zone_handler_.has_global_zones_changed()) {
    this->crop_zone_handler_.apply_global_zones();
  }
  // Trigger updates for external camera utils sensors if available
  if (this->esp32_camera_utils_) {
    this->esp32_camera_utils_->update_memory_sensors();
  }

  // 2. Crop Zones Processing
  // If paused, we still might want to update preview if enabled
  if (this->pause_processing_.load() && !this->generate_preview_ && !this->request_preview_.load()) {
    ESP_LOGD(TAG, "Processing paused, skipping update");
    return;
  }

  // Calibration Cycle
  if (this->is_calibrating()) {
    // Calibration flash itself via inference results
    return;  // Skip normal processing during calibration
  }

  // Setup Mode: Flash always on, ignore scheduling
  if (this->generate_preview_) {
    // Ensure flash is on (redundant check but safe) but do NOT run scheduler
    if (!this->flashlight_coord_.is_active()) {
      // In case it was turned off by something else, force it back
      this->flashlight_coord_.enable_flash();
    }

    // Trigger frame request for preview update
    // (Similar to continuous mode but specifically for preview)
    FrameState state = this->frame_state_.load();
    if (state == FrameState::IDLE) {
      this->frame_state_.store(FrameState::REQUESTED);
      this->last_request_time_ = millis();
    } else if (state == FrameState::AVAILABLE) {
      this->process_available_frame();
    }
    return;  // Skip standard scheduling
  }

  // The flashlight coordinator returns true if it is handling the cycle (scheduling or waiting)
  bool busy = this->flashlight_coord_.update_scheduling();

  if (!busy) {
    // Normal cycle
    FrameState state = this->frame_state_.load();
    if (state == FrameState::IDLE) {
      this->frame_state_.store(FrameState::REQUESTED);
      this->last_request_time_ = millis();
      ESP_LOGD(TAG, "Requesting frame (Continuous/No-Flash)");
    } else if (state == FrameState::AVAILABLE) {
      this->process_available_frame();
    }
  }
}

void MeterReaderTFLite::loop() {
  if (this->is_failed())
    return;

  // Watchdog: If frame requested but not arrived, reset state
  FrameState state = this->frame_state_.load();
  if (state == FrameState::REQUESTED && (millis() - this->last_request_time_ > this->frame_request_timeout_ms_)) {
    FrameState expected = FrameState::REQUESTED;
    if (this->frame_state_.compare_exchange_strong(expected, FrameState::IDLE)) {
      ESP_LOGE(TAG, "Frame request timed out (%u ms)! Camera Frame Failure.",
               static_cast<unsigned>(this->frame_request_timeout_ms_));
      if (this->main_logs_) {
        char msg[100];
        snprintf(msg, sizeof(msg), "CRITICAL: Camera Frame Failure (Timeout %ums)",
                 static_cast<unsigned>(this->frame_request_timeout_ms_));
        this->main_logs_->publish_state(msg);
      }
      // Check if we need to force reset camera or just continue
    }
  }

#ifdef SUPPORT_DOUBLE_BUFFERING
  // A result the inference task could not queue never arrives: do not stay PROCESSING forever.
  if (state == FrameState::PROCESSING && millis() - this->processing_since_ > PROCESSING_TIMEOUT_MS) {
    FrameState processing = FrameState::PROCESSING;
    if (this->frame_state_.compare_exchange_strong(processing, FrameState::IDLE)) {
      ESP_LOGW(TAG, "No inference result after %u ms, releasing the frame state",
               static_cast<unsigned>(PROCESSING_TIMEOUT_MS));
    }
  }
#endif

  state = this->frame_state_.load();
  if (state == FrameState::AVAILABLE) {
    this->process_available_frame();
  }

#ifdef SUPPORT_DOUBLE_BUFFERING
  // Check for async results
  InferenceResult *res_ptr = nullptr;
  if (this->output_queue_ && xQueueReceive(this->output_queue_, &res_ptr, 0) == pdTRUE) {
    if (res_ptr) {
      ESP_LOGD(TAG, "Async inference finished in %lu ms (Total: %lu ms)", res_ptr->inference_time,
               millis() - res_ptr->total_start_time);

      // Reconstruct combined reading
      std::string digit_str;
      float final_val = this->combine_readings(res_ptr->readings, digit_str);

#ifdef DEBUG_METER_READER_MEMORY
      if (this->debug_memory_enabled_ && this->tensor_arena_used_sensor_) {
        // tensor_arena_used_sensor_->publish_state(res_ptr->arena_used_bytes);
      }
#endif

      if (this->total_inference_time_sensor_) {
        this->total_inference_time_sensor_->publish_state(millis() - res_ptr->total_start_time);
      }
      if (this->capture_to_publish_time_sensor_) {
        this->capture_to_publish_time_sensor_->publish_state(millis() - res_ptr->request_time);
      }

      // Validate
      float avg_conf = 0.0f;
      if (!res_ptr->probabilities.empty()) {
        float sum = 0.0f;
        for (float c : res_ptr->probabilities)
          sum += c;
        avg_conf = sum / res_ptr->probabilities.size();
      }

      float validated_val = 0.0f;
      bool valid = res_ptr->success &&
                   this->validate_and_update_reading(res_ptr->readings, res_ptr->probabilities, validated_val);
      this->publish_inference_result(digit_str, avg_conf, validated_val, valid, res_ptr->readings,
                                     res_ptr->probabilities);
      this->update_calibration(avg_conf);

// Publish pool efficiency statistics
#ifdef DEBUG_METER_READER_MEMORY
      static uint32_t last_pool_stats_publish = 0;
      if (millis() - last_pool_stats_publish > 60000) {  // Every 60 seconds
        last_pool_stats_publish = millis();

        if (this->pool_job_efficiency_sensor_) {
          uint32_t hits = pool_job_hits.load();
          uint32_t total = hits + pool_job_misses.load();
          if (total > 0) {
            this->pool_job_efficiency_sensor_->publish_state(100.0f * hits / total);
          }
        }

        if (this->pool_result_efficiency_sensor_) {
          uint32_t hits = pool_result_hits.load();
          uint32_t total = hits + pool_result_misses.load();
          if (total > 0) {
            this->pool_result_efficiency_sensor_->publish_state(100.0f * hits / total);
          }
        }

        // Publish arena efficiency
        if (this->arena_efficiency_sensor_) {
          auto arena_stats = this->tflite_coord_.get_arena_stats();
          this->arena_efficiency_sensor_->publish_state(arena_stats.efficiency);
        }

        // Publish heap fragmentation
        if (this->heap_fragmentation_sensor_) {
          multi_heap_info_t info;

          // Check PSRAM first (if available), fallback to internal RAM
          size_t free_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
          if (free_psram > 0) {
            // PSRAM available - measure PSRAM fragmentation
            heap_caps_get_info(&info, MALLOC_CAP_SPIRAM);
          } else {
            // No PSRAM - measure internal RAM fragmentation
            heap_caps_get_info(&info, MALLOC_CAP_INTERNAL);
          }

          // Calculate fragmentation: 100% - (largest_free_block / total_free * 100)
          // Lower is better. 0% = no fragmentation, 100% = highly fragmented
          float fragmentation = 0.0f;
          if (info.total_free_bytes > 0) {
            float efficiency = static_cast<float>(info.largest_free_block) / info.total_free_bytes;
            fragmentation = (1.0f - efficiency) * 100.0f;
          }

          this->heap_fragmentation_sensor_->publish_state(fragmentation);
        }
      }
#endif

      // Cleanup
      free_inference_result(res_ptr);

      // Request next frame if configured.
      // Note: 'update()' triggers 'take_picture', so this maintains the loop if continuous mode is enabled.
    }
    // Release only the state this result belongs to: a frame requested meanwhile (data
    // collection) must not be dropped.
    FrameState processing = FrameState::PROCESSING;
    this->frame_state_.compare_exchange_strong(processing, FrameState::IDLE);
  }
#endif
}

#ifdef USE_DATA_COLLECTOR
void MeterReaderTFLite::trigger_low_confidence_collection(const std::string &value, float confidence,
                                                          const std::string &metadata) {
  if (!this->collect_low_confidence_ || !this->data_collector_)
    return;
  if (this->collection_state_ != COLLECTION_IDLE)
    return;

  // Prevent collection during Setup Mode (Preview) or calibration
  if (this->generate_preview_ || this->is_calibrating()) {
    ESP_LOGD(TAG, "Data collection skipped (Setup Mode/Calibration active)");
    return;
  }

  ESP_LOGI(TAG, "Low confidence (%.2f%%) detected. Retaking with flash for data collection...", confidence * 100.0f);

  this->pending_collection_ = {value, confidence, metadata};
  this->collection_state_ = COLLECTION_WAITING_FOR_FLASH;

  // Force Flash via Coordinator
  this->flashlight_coord_.enable_flash();

  // Wait for stabilization
  uint32_t stabilization_delay = this->flashlight_coord_.get_pre_time();
  // Safety clamp
  if (stabilization_delay < 500)
    stabilization_delay = 500;
  if (stabilization_delay > 5000)
    stabilization_delay = 5000;

  this->set_timeout(stabilization_delay, [this]() {
    ESP_LOGD(TAG, "Flash stabilized. Requesting data collection frame.");
    this->collection_state_ = COLLECTION_WAITING_FOR_FRAME;
    this->frame_state_.store(FrameState::REQUESTED);
    this->last_request_time_ = millis();
    this->camera_coord_.request_image();
  });
}
#endif

void MeterReaderTFLite::process_available_frame() {
  this->frame_state_.store(FrameState::PROCESSING);
  this->processing_since_ = millis();

  std::shared_ptr<camera::CameraImage> frame;
  {
    std::lock_guard<std::mutex> lock(this->frame_mutex_);
    frame = this->pending_frame_;
    this->pending_frame_.reset();
  }

// Data Collection Interception
#ifdef USE_DATA_COLLECTOR
  if (this->collection_state_ == COLLECTION_WAITING_FOR_FRAME) {
    if (this->data_collector_) {
      this->data_collector_->collect_image(frame, this->camera_coord_.get_width(), this->camera_coord_.get_height(),
                                           this->camera_coord_.get_format(), this->pending_collection_.value,
                                           this->pending_collection_.confidence,
                                           this->pending_collection_.extra_metadata);
    }
    this->collection_state_ = COLLECTION_IDLE;
    this->flashlight_coord_.disable_flash();
    this->frame_state_.store(FrameState::IDLE);
    return;
  }
#endif

  // With background inference the state stays PROCESSING until loop() receives the result.
  const bool result_pending = frame && this->process_full_image(frame);
  if (!result_pending)
    this->frame_state_.store(FrameState::IDLE);
}

bool MeterReaderTFLite::process_full_image(std::shared_ptr<camera::CameraImage> frame) {
  ScopedTimer timer("Total Processing");
  uint32_t start_time = timer.start_time();

  if (!this->tflite_coord_.is_model_loaded() || this->resource_state_ == ResourceState::UNLOADING) {
    ESP_LOGW(TAG, "Skipping frame - Model not loaded");
    return false;
  }

  // Check processing state
  bool pause = this->pause_processing_.load();
  bool preview_needed = this->generate_preview_ || this->request_preview_.load();

  if (pause && !preview_needed) {
    ESP_LOGI(TAG, "Setup Mode active & No Preview: Skipping.");
    return false;
  } else if (pause) {
    ESP_LOGI(TAG, "Setup Mode active: Processing for Preview only.");
  } else {
    ESP_LOGD(TAG, "Processing allowed: Starting inference.");
  }

  // Inference
  const auto &zones = this->crop_zone_handler_.get_zones();
  ESP_LOGD(TAG, "Processing Image: Found %zu crop zones", zones.size());
  // Always log zones JSON at INFO for debugging (crop zone positions change per board)
#ifdef DEBUG_METER_READER_TFLITE
  {
    std::string zones_json = "[";
    for (size_t i = 0; i < zones.size(); i++) {
      if (i > 0)
        zones_json += ",";
      char buf[64];
      snprintf(buf, sizeof(buf), "[%d,%d,%d,%d]", zones[i].x1, zones[i].y1, zones[i].x2, zones[i].y2);
      zones_json += buf;
    }
    zones_json += "]";
    ESP_LOGI(TAG, "Crop zones: %s", zones_json.c_str());
  }
#endif

  // C++20: Range-based for loop
  for (const auto &zone : zones) {
    ESP_LOGD(TAG, "  Zone: [%d,%d, %d,%d]", zone.x1, zone.y1, zone.x2, zone.y2);
  }
  // Process frame -> buffers
  esphome::App.feed_wdt();

  uint32_t preprocess_start = millis();
  if (this->debug_) {
    ESP_LOGD(TAG, "Processing full image: Requesting frame processing from CameraCoordinator");
  }
  auto processed_buffers = this->camera_coord_.process_frame(frame, zones);

  // Valid only if this frame was decoded in full, even when every crop failed afterwards. The coordinator clears
  // the statistics when it returns early, so values of a previous frame are not published again.
  const auto frame_stats = this->camera_coord_.get_last_frame_stats();
  if (frame_stats.valid) {
    if (this->frame_red_sensor_)
      this->frame_red_sensor_->publish_state(frame_stats.mean_red);
    if (this->frame_green_sensor_)
      this->frame_green_sensor_->publish_state(frame_stats.mean_green);
    if (this->frame_blue_sensor_)
      this->frame_blue_sensor_->publish_state(frame_stats.mean_blue);
    if (this->frame_brightness_sensor_)
      this->frame_brightness_sensor_->publish_state(frame_stats.brightness);
  }

  // Check for debug image (last processed master)
  if (this->generate_preview_ || this->request_preview_.load()) {
    auto preview = this->camera_coord_.get_debug_image();
    ESP_LOGD(TAG, "Checking for preview image. Ptr: %p", preview ? preview.get() : nullptr);

    if (preview) {
      // Draw crop zones on the preview image for debugging visualization.
      if (this->show_crop_areas_) {
        const auto &draw_zones = this->crop_zone_handler_.get_zones();
        // The processor only caches RotatedPreviewImage. Its size and format are
        // those of the processed frame: rotated, windowed or grayscale.
        auto *image = static_cast<esp32_camera_utils::RotatedPreviewImage *>(preview.get());
        const int w = image->get_width();
        const int h = image->get_height();
        int channels = 0;
        if (image->get_format() == PIXFORMAT_GRAYSCALE) {
          channels = 1;
        } else if (image->get_format() == PIXFORMAT_RGB888) {
          channels = 3;
        }
        uint8_t *buf = image->get_data_buffer();
        if (buf != nullptr && channels != 0 && image->get_data_length() >= static_cast<size_t>(w) * h * channels) {
#ifdef USE_CAMERA_DRAWING
          for (const auto &zone : draw_zones) {
            int zone_w = zone.x2 - zone.x1;
            int zone_h = zone.y2 - zone.y1;
            // Draw light green rectangle per crop zone
            esp32_camera_utils::DrawingUtils::draw_rectangle(buf, zone.x1, zone.y1, zone_w, zone_h, w, h, channels,
                                                             0x07E0);
          }
#endif
        }
      }
      this->update_preview_image(preview);
    } else if (frame) {
      // Fallback: the image processor did not cache a preview (a preview requested
      // outside Setup Mode, a non-JPEG format or memory pressure).
      // Copy the raw frame's JPEG data so /preview serves it directly.
      size_t len = frame->get_data_length();

      // The cached image owns its copy: the web server may still be reading the previous one.
      bool is_spiram = true;
      uint8_t *copy_dst = static_cast<uint8_t *>(heap_caps_malloc(len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
      if (copy_dst == nullptr) {
        is_spiram = false;
        copy_dst = static_cast<uint8_t *>(heap_caps_malloc(len, MALLOC_CAP_8BIT));
      }
      if (copy_dst != nullptr) {
        memcpy(copy_dst, frame->get_data_buffer(), len);
        // Neither jpeg-aligned nor pooled, so it is released with heap_caps_free().
        esp32_camera_utils::ImageProcessor::UniqueBufferPtr tracked_buf(
            new esp32_camera_utils::ImageProcessor::TrackedBuffer(copy_dst, is_spiram, false, false, len));
        auto cached = std::make_shared<esp32_camera_utils::RotatedPreviewImage>(
            std::move(tracked_buf), len, this->camera_coord_.get_width(), this->camera_coord_.get_height(),
            PIXFORMAT_JPEG);
        this->update_preview_image(cached);
        ESP_LOGD(TAG, "Preview: cached raw frame fallback (%zu bytes, spiram=%s)", len, is_spiram ? "yes" : "no");
      }
    }
    if (this->request_preview_.load())
      this->request_preview_.store(false);
  }

#ifdef DEBUG_METER_READER_TIMING
  if (this->debug_timing_) {
    // Acquisition: Time from Request (last_request_time_) to Arrival (pending_frame_acquisition_time_)
    // Wait: Time from Arrival to Start of Processing (preprocess_start)
    ESP_LOGI(TAG, "Image Acquisition took %u ms",
             static_cast<unsigned>(this->pending_frame_acquisition_time_ - this->last_request_time_));
    ESP_LOGI(TAG, "Preprocessing (Crop/Scale) took %u ms", static_cast<unsigned>(millis() - preprocess_start));
  }
#endif

  ESP_LOGD(TAG, "Processed Buffers Size: %zu", processed_buffers.size());

#ifdef SUPPORT_DOUBLE_BUFFERING
  ESP_LOGD(TAG, "Double Buffering IS ENABLED. Entering Async Path.");
  // Async Path
  if (processed_buffers.empty()) {
    ESP_LOGW(TAG, "Processed buffers empty. Skipping inference (Async).");
    return false;
  }

  // If we are paused (Setup Mode/Preview Only), we stop here.
  if (this->pause_processing_) {
    return false;
  }

  InferenceJobPtr job = allocate_inference_job();
  ESP_LOGD(TAG, "Allocated InferenceJob. Assigning resources...");

  job->frame = frame;  // Keep alive
  job->crops = std::move(processed_buffers);
  // Use the start_time from ScopedTimer
  job->start_time = start_time;
  job->request_time = this->last_request_time_;  // Pass request time for cycle calculation

  ESP_LOGD(TAG, "Job prepared. Enqueuing... (Preprocessing took %u ms)", static_cast<unsigned>(millis() - start_time));

// Flush data cache for any PSRAM-backed crop buffers before cross-core read.
// Core 1 writes these buffers to PSRAM, Core 0 reads them for inference.
// Without a writeback on ESP32-S3 (which has data cache), Core 0 reads stale
// cache lines -> subtly wrong pixel data -> lower accuracy.
// esp_cache_msync() is a no-op on ESP32 (no data cache), so it's safe always.
#ifdef SUPPORT_DOUBLE_BUFFERING
  for (const auto &crop : job->crops) {
    if (crop.data && crop.data->get()) {
      esp_cache_msync(crop.data->get(), crop.size, ESP_CACHE_MSYNC_FLAG_DIR_C2M);
    }
  }
#endif

  InferenceJob *job_ptr = job.get();
  if (xQueueSend(this->input_queue_, &job_ptr, 0) != pdTRUE) {
    ESP_LOGW(TAG, "Inference Queue Full - Dropping Frame");
    // job destructor will cleanup automatically (calls free_inference_job)
  } else {
    ESP_LOGD(TAG, "Job successfully enqueued.");
    job.release();  // Ownership transferred to queue
    return true;  // loop() publishes the result and releases the frame state
  }
  return false;

#endif

  // Buffers -> Inference (Synchronous Fallback)
  ESP_LOGD(TAG, "Entering Synchronous Inference Path (Single Core Fallback)");

// Buffers -> Inference

// Capture Peak Memory State *during* processing (buffers allocated)
#ifdef DEBUG_METER_READER_MEMORY
  if (this->debug_memory_enabled_) {
    if (this->process_free_heap_sensor_)
      this->process_free_heap_sensor_->publish_state(heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    if (this->process_free_psram_sensor_)
      this->process_free_psram_sensor_->publish_state(heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
  }
#endif

  // Async Path (already checks empty above) but sync path needs it too
  if (processed_buffers.empty()) {
    ESP_LOGE(TAG, "No processed buffers generated (JPEG decode failed?). Skipping inference.");
    if (this->main_logs_)
      this->main_logs_->publish_state("ERROR: JPEG Decode Failed / No Buffers");
    return false;
  }

  ESP_LOGD(TAG, "Context: %zu buffers ready. Running synchronous inference...", processed_buffers.size());
  auto results = this->tflite_coord_.run_inference(processed_buffers);
  ESP_LOGD(TAG, "Synchronous inference complete. Results: %zu", results.size());

#ifdef DEBUG_METER_READER_MEMORY
  if (this->debug_memory_enabled_ && this->tensor_arena_used_sensor_) {
    // tensor_arena_used_sensor_->publish_state(tflite_coord_.get_arena_used_bytes());
  }
#endif

  // Publish Timing Sensors (Sync Path)
  if (this->total_inference_time_sensor_) {
    this->total_inference_time_sensor_->publish_state(millis() - start_time);
  }
  if (this->capture_to_publish_time_sensor_) {
    this->capture_to_publish_time_sensor_->publish_state(millis() - this->last_request_time_);
  }

  // Collect readings
  esphome::StaticVector<float, 16> readings, confidences;
  int digit_index = 0;
  bool complete = true;
  for (const auto &res : results) {
    if (res.success) {
      ESP_LOGD(TAG, "Digit %d: %.0f (%.2f)", digit_index, res.value, res.confidence);
      readings.push_back(res.value);
      confidences.push_back(res.confidence);
    } else {
      ESP_LOGW(TAG, "Digit %d: Failed to infer", digit_index);
      complete = false;  // A missing digit would shorten the number
    }

    if (this->debug_) {
      ESP_LOGD(TAG, "Digit %d: Val=%.2f, Conf=%.2f, Success=%s", digit_index, res.value, res.confidence,
               res.success ? "YES" : "NO");
    }

    digit_index++;
  }

  if (!readings.empty()) {
    // Use helper to combine readings and log details (matches legacy behavior)
    std::string digit_str;
    float final_val = this->combine_readings(readings, digit_str);

    float avg_conf = std::accumulate(confidences.begin(), confidences.end(), 0.0f) / confidences.size();

    float validated_val = final_val;
    bool valid = complete && this->validate_and_update_reading(readings, confidences, validated_val);

    // Use shared publishing method (eliminates duplication with async path)
    this->publish_inference_result(digit_str, avg_conf, validated_val, valid, readings, confidences);

    // Calibration Logic Hook
    this->update_calibration(avg_conf);
  }
  return false;
}

void MeterReaderTFLite::publish_inference_result(const std::string &digit_str, float avg_conf, float validated_val,
                                                 bool valid, const esphome::StaticVector<float, 16> &readings,
                                                 const esphome::StaticVector<float, 16> &confidences) {
  // Publish to inference logs text sensor
  if (this->inference_logs_) {
    char inference_log[150];
    snprintf(inference_log, sizeof(inference_log),
             "Reading: %s -> %.1f (valid: %s, confidence: %.1f%%, threshold: %.1f%%)", digit_str.c_str(), validated_val,
             valid ? "yes" : "no", avg_conf * 100.0f, this->confidence_threshold_ * 100.0f);
    this->inference_logs_->publish_state(inference_log);
  }

  // Build confidence list string for logging
  std::string conf_list = "[";
  for (int i = 0; const auto &score : confidences) {
    if (i < 5) {  // Limit logging to top 5 categories
      ESP_LOGD(TAG, "  Class %d: %.3f", i, score);
    }
    if (i > 0)
      conf_list += ", ";
    char buf[8];
    snprintf(buf, sizeof(buf), "%.3f", score);
    conf_list += buf;
    i++;
  }
  conf_list += "]";

  bool accepted = false;
#ifdef USE_VALUE_VALIDATOR
  if (this->validation_coord_.has_validator()) {
    accepted = valid;
    if (this->value_sensor_ && valid && std::isfinite(validated_val)) {
      // Publish only readings the validator accepted, and the value it validated.
      // The raw digit string stays visible in the inference log (see above) and in
      // the validator's own raw reading sensor.
      this->value_sensor_->publish_state(validated_val);
    }
    if (this->confidence_sensor_)
      this->confidence_sensor_->publish_state(avg_conf * 100.0f);
  } else
#endif
  {
    // No validator: gate on confidence only (existing behavior)
    accepted = valid && avg_conf >= this->confidence_threshold_;
    if (accepted) {
      if (this->value_sensor_)
        this->value_sensor_->publish_state(validated_val);
      if (this->confidence_sensor_)
        this->confidence_sensor_->publish_state(avg_conf * 100.0f);
    }
  }
  ESP_LOGI(TAG, "Result: %s (Raw: %s, Conf: %.3f, %s)", accepted ? "VALID" : "INVALID", digit_str.c_str(), avg_conf,
           conf_list.c_str());

#ifdef USE_DATA_COLLECTOR
  // Data collection: every rejected reading, and accepted readings whose average or
  // any digit confidence is below the collect_min_* floors (0 disables a floor).
  bool trigger_collection = !accepted;

  // Detect suspicious patterns
  bool suspicious = false;
#ifdef USE_VALUE_VALIDATOR
  if (this->validation_coord_.has_validator()) {
    suspicious = this->validation_coord_.get_validator()->is_hallucination_pattern(readings);
  }
#endif

  // Check thresholds
  if (!trigger_collection && this->collect_min_global_confidence_ > 0 &&
      avg_conf < this->collect_min_global_confidence_) {
    trigger_collection = true;
    ESP_LOGW(TAG, "Data Collection Triggered: Global Confidence %.2f < %.2f", avg_conf,
             this->collect_min_global_confidence_);
  }

  if (!trigger_collection && this->collect_min_digit_confidence_ > 0) {
    for (float c : confidences) {
      if (c < this->collect_min_digit_confidence_) {
        trigger_collection = true;
        ESP_LOGW(TAG, "Data Collection Triggered: A digit confidence %.2f < %.2f", c,
                 this->collect_min_digit_confidence_);
        break;
      }
    }
  }

  if (trigger_collection) {
    std::string metadata = "";
    metadata = this->serialize_inference_metadata(digit_str, avg_conf, readings, confidences,
                                                  this->camera_coord_.get_width(), this->camera_coord_.get_height());

    ESP_LOGW(TAG, "Data Collection Triggered: Reading Invalid/LowConf (Conf: %.1f%%, Suspicious: %s)",
             avg_conf * 100.0f, suspicious ? "YES" : "NO");
    this->trigger_low_confidence_collection(digit_str, avg_conf, metadata);
  }
#endif
}

void MeterReaderTFLite::set_crop_zones(const std::string &zones_json) {
  this->crop_zone_handler_.update_zones(zones_json);
}

#ifdef USE_METER_READER_CROP_ZONES_GLOBAL
void MeterReaderTFLite::set_crop_zones_global(globals::GlobalsComponent<std::string> *global_var) {
  // The handler only needs the backing string, not the component, so passing its
  // value() reference keeps esp32_camera_utils free of any globals dependency.
  this->crop_zone_handler_.set_crop_zones_global(global_var == nullptr ? nullptr : &global_var->value());
}
#endif

// Config Delegators
void MeterReaderTFLite::set_camera_image_format(int w, int h, const std::string &fmt) {
  this->camera_coord_.set_config(w, h, fmt);
  // Update ImageProcessor config if model is loaded
  if (this->tflite_coord_.is_model_loaded()) {
    auto spec = this->tflite_coord_.get_model_spec();
    const std::string input_order =
        this->input_order_.empty() ? TFLiteCoordinator::to_input_order_name(spec.input_channels) : this->input_order_;
    this->camera_coord_.update_image_processor_config(spec.input_width, spec.input_height, spec.input_channels,
                                                      TFLiteCoordinator::to_processor_input_type(spec.input_type),
                                                      this->normalize_, input_order);
  }
}

void MeterReaderTFLite::set_last_valid_value(float value) {
  ESP_LOGI(TAG, "Manual override: Setting last valid value to %.1f", value);
  this->validation_coord_.set_last_valid_reading(static_cast<int>(value));

  // Immediately publish this as the truth to the sensor
  if (this->value_sensor_) {
    this->value_sensor_->publish_state(value);
  }
}

void MeterReaderTFLite::set_last_valid_value(const std::string &value) {
  // Try to parse just to publish to sensor if valid number
  char *end = nullptr;
  float f = strtof(value.c_str(), &end);
  if (end != value.c_str()) {
    if (this->value_sensor_) {
      this->value_sensor_->publish_state(f);
    }
  }

  // Pass string to validator to preserve digit count (leading zeros)
  this->validation_coord_.set_last_valid_reading(value);
}

void MeterReaderTFLite::set_flash_light(light::LightState *light) {
  this->flashlight_coord_.setup(this, light, nullptr);
}
#ifdef USE_FLASH_LIGHT_CONTROLLER
void MeterReaderTFLite::set_flash_controller(flash_light_controller::FlashLightController *c) {
  this->flashlight_coord_.setup(this, nullptr, c);
}
#endif
void MeterReaderTFLite::set_generate_preview(bool generate) {
  this->generate_preview_ = generate;

  // Update Coordinator to enable/disable image caching dynamically
  this->camera_coord_.set_enable_preview(generate);

  // Refresh ImageProcessor config if model is loaded (uses consolidated helper)
  if (this->tflite_coord_.is_model_loaded()) {
    auto spec = this->tflite_coord_.get_model_spec();
    int processor_input_type = TFLiteCoordinator::to_processor_input_type(spec.input_type);
    this->refresh_image_processor_config(processor_input_type);
  }

  // Setup Mode Logic: Force light ON when preview is enabled
  bool keep_light = false;
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG
  keep_light = this->hold_;  // a search has the light on
#endif
  if (generate) {
    ESP_LOGI(TAG, "Setup Mode (Preview) Enabled: Turning Flashlight ON");
    this->flashlight_coord_.enable_flash();
  } else if (!keep_light) {
    ESP_LOGI(TAG, "Setup Mode (Preview) Disabled: Turning Flashlight OFF");
    this->flashlight_coord_.disable_flash();
  }
}

void MeterReaderTFLite::set_flash_pre_time(uint32_t ms) {
  this->flashlight_coord_.set_timing(ms, this->flashlight_coord_.get_post_time());
}
void MeterReaderTFLite::set_flash_post_time(uint32_t ms) {
  this->flashlight_coord_.set_timing(this->flashlight_coord_.get_pre_time(), ms);
}

// Preview
void MeterReaderTFLite::take_preview_image() { this->capture_preview(); }
void MeterReaderTFLite::capture_preview() {
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG
  if (this->hold_) {
    ESP_LOGW(TAG, "On hold; no preview now");
    return;
  }
#endif
  this->request_preview_.store(true);
  this->flashlight_coord_.capture_preview_sequence([this]() {
    this->frame_state_.store(FrameState::REQUESTED);
    this->last_request_time_ = millis();
    this->camera_coord_.request_image();
  });
}
std::shared_ptr<camera::CameraImage> MeterReaderTFLite::get_preview_image() {
  // Called by the web server: have the next processed frame refresh the preview,
  // so /preview also works outside Setup Mode.
  this->request_preview_.store(true);
  std::lock_guard<std::mutex> lock(this->preview_mutex_);
  return this->last_preview_image_;
}
void MeterReaderTFLite::update_preview_image(std::shared_ptr<camera::CameraImage> image) {
  std::lock_guard<std::mutex> lock(this->preview_mutex_);
  this->last_preview_image_ = image;
}

#ifdef USE_WEB_SERVER
void MeterReaderTFLite::set_web_server(web_server_base::WebServerBase *web_server) { this->web_server_ = web_server; }
#endif

// Logic Helpers
// The one rule that turns a model output into a digit: round up from .7, and 10 wraps to 0.
static int reading_to_digit(float reading) {
  const float decimal_part = reading - std::floor(reading);
  const int digit = static_cast<int>(decimal_part >= 0.7f ? std::ceil(reading) : std::floor(reading));
  return digit >= 10 ? 0 : digit;
}

float MeterReaderTFLite::combine_readings(const esphome::StaticVector<float, 16> &readings, std::string &out_str) {
  std::string digit_string;

  ESP_LOGI(TAG, "Processing %d readings:", readings.size());

  // Convert each reading to integer digit and handle wrap-around based on Ground Truth labeling
  for (size_t i = 0; i < readings.size(); i++) {
    const int digit = reading_to_digit(readings[i]);
    ESP_LOGD(TAG, "Zone %d: Raw=%.1f -> Computed=%d", i + 1, readings[i], digit);

    // E7: avoid std::string += std::to_string(digit) heap allocs in the hot path.
    char digit_buf[12];  // a single digit plus NUL; sized for the full int range
    snprintf(digit_buf, sizeof(digit_buf), "%d", digit);
    digit_string += digit_buf;
  }

  ESP_LOGI(TAG, "Concatenated digit string: %s", digit_string.c_str());
  // Output the string
  out_str = digit_string;

  std::string readings_str;
  for (const auto &reading : readings) {
    if (!readings_str.empty()) {
      readings_str += ", ";
    }
    char buffer[16];
    snprintf(buffer, sizeof(buffer), "%.1f", reading);
    readings_str += buffer;
  }
  ESP_LOGD(TAG, "Raw readings: [%s]", readings_str.c_str());

  float combined_value = 0.0f;
  // Guaranteed to be numeric string from logic above
  if (!digit_string.empty()) {
    combined_value = std::stof(digit_string);
  }
  ESP_LOGI(TAG, "Final combined value: %.0f", combined_value);
  return combined_value;
}

bool MeterReaderTFLite::validate_and_update_reading(const esphome::StaticVector<float, 16> &digits,
                                                    const esphome::StaticVector<float, 16> &confidences, float &val) {
  int oval = 0;
  // Validate the digits that are logged and published, not the raw model outputs.
  esphome::StaticVector<float, 16> rounded;
  for (float reading : digits)
    rounded.push_back(static_cast<float>(reading_to_digit(reading)));
  bool valid = this->validation_coord_.validate_reading(rounded, confidences, oval);
  val = static_cast<float>(oval);
  return valid;
}

// Window Control
void MeterReaderTFLite::set_camera_window_offset_x(int x) {
  this->camera_coord_.set_window_config(x, -1, -1, -1);
  if (this->window_active_)
    this->camera_coord_.apply_window();
}
void MeterReaderTFLite::set_camera_window_offset_y(int y) {
  this->camera_coord_.set_window_config(-1, y, -1, -1);
  if (this->window_active_)
    this->camera_coord_.apply_window();
}
void MeterReaderTFLite::set_camera_window_width(int w) {
  this->camera_coord_.set_window_config(-1, -1, w, -1);
  if (this->window_active_)
    this->camera_coord_.apply_window();
}
void MeterReaderTFLite::set_camera_window_height(int h) {
  this->camera_coord_.set_window_config(-1, -1, -1, h);
  if (this->window_active_)
    this->camera_coord_.apply_window();
}
void MeterReaderTFLite::set_camera_window_configured(bool c) {
  this->window_active_ = c;
  if (c) {
    // Trigger window application logic now that configuration is complete.
    if (this->camera_coord_.apply_window()) {
      ESP_LOGD(TAG, "Window configuration applied successfully.");
    } else {
      ESP_LOGW(TAG, "Failed to apply window configuration.");
      this->window_active_ = false;  // Revert if failed
    }
  } else {
    this->reset_camera_window();
  }
}

bool MeterReaderTFLite::reset_camera_window() {
  bool success = this->camera_coord_.reset_window();
  // Only clear active flag if reset was successful.
  if (success) {
    this->window_active_ = false;
  }
  return success;
}

bool MeterReaderTFLite::set_camera_window(int offset_x, int offset_y, int width, int height) {
  bool success = this->camera_coord_.set_window(offset_x, offset_y, width, height);
  if (success) {
    this->window_active_ = true;
    // Also update the stored config so partial setters work later
    this->camera_coord_.set_window_config(offset_x, offset_y, width, height);
  }
  return success;
}

// Destructor
MeterReaderTFLite::~MeterReaderTFLite() {
#ifdef SUPPORT_DOUBLE_BUFFERING
  while (!this->try_stop_inference_pipeline_())
    vTaskDelay(pdMS_TO_TICKS(10));
#endif
}

void MeterReaderTFLite::set_update_interval(uint32_t ms) {
  ESP_LOGI(TAG, "Setting update interval: %u ms", static_cast<unsigned>(ms));
  PollingComponent::set_update_interval(ms);
}

void MeterReaderTFLite::force_flash_inference() {
#ifdef USE_METER_READER_TFLITE_AUTOCONFIG
  if (this->hold_) {
    ESP_LOGW(TAG, "On hold; no reading now");
    return;
  }
#endif
  this->flashlight_coord_.force_inference([this]() {
    this->frame_state_.store(FrameState::REQUESTED);
    this->last_request_time_ = millis();
    this->camera_coord_.request_image();
  });
}

// Debug Handlers
#ifdef DEBUG_METER_READER_TFLITE
void MeterReaderTFLite::set_debug_image(const uint8_t *data, size_t size) {
  this->debug_coord_.set_debug_image(data, size, this->camera_coord_.get_width(), this->camera_coord_.get_height());
}
void MeterReaderTFLite::test_with_debug_image() { this->debug_coord_.run_debug_tests(this->tflite_coord_); }
void MeterReaderTFLite::set_debug_mode(bool m) { this->debug_coord_.set_debug_mode(m); }
void MeterReaderTFLite::debug_test_with_pattern() { this->debug_coord_.test_with_pattern(this->tflite_coord_); }
#endif

void MeterReaderTFLite::print_debug_info() {
  this->debug_coord_.print_info(this->tflite_coord_, this->camera_coord_.get_width(), this->camera_coord_.get_height(),
                                this->camera_coord_.get_format());
}

void MeterReaderTFLite::dump_config() {
  ESP_LOGCONFIG(TAG, "Meter Reader TFLite:");
  ESP_LOGCONFIG(TAG, "  Confidence Threshold: %.2f", this->confidence_threshold_);
  ESP_LOGCONFIG(TAG, "  Update Interval: %u ms", static_cast<unsigned>(this->get_update_interval()));

#ifdef SUPPORT_DOUBLE_BUFFERING
  ESP_LOGCONFIG(TAG, "  Pipeline: Double Buffering (Dual Core) ENABLED");
#else
  ESP_LOGCONFIG(TAG, "  Pipeline: Single Core (Sequential)");
#endif

  // E10: report model + camera state so diagnostics reflect the running config.
  ESP_LOGCONFIG(TAG, "  Model Loaded: %s", this->tflite_coord_.is_model_loaded() ? "YES" : "NO");
  ESP_LOGCONFIG(TAG, "  Camera: %dx%d %s, Rotation: %.1f", this->camera_coord_.get_width(),
                this->camera_coord_.get_height(), this->camera_coord_.get_format().c_str(), this->rotation_);
  ESP_LOGCONFIG(TAG, "  Window: %s", this->camera_coord_.is_window_configured() ? "configured" : "not configured");
  ESP_LOGCONFIG(TAG, "  Preview: %s", this->generate_preview_ ? "enabled" : "disabled");

  if (this->is_failed()) {
    ESP_LOGE(TAG, "  Component FAILED to setup");
  }
}

// Consolidated ImageProcessorConfig refresh -- replaces 4+ copies of the same logic
void MeterReaderTFLite::refresh_image_processor_config(int processor_input_type) {
  auto spec = this->tflite_coord_.get_model_spec();
  // The runtime no longer carries the model's channel order or normalization:
  // the kind pipelines own them. A consumer-driven model states them itself,
  // falling back to luma for a single-channel input and RGB otherwise.
  const std::string input_order =
      this->input_order_.empty() ? TFLiteCoordinator::to_input_order_name(spec.input_channels) : this->input_order_;

  // Update Camera Coordinator first
  this->camera_coord_.update_image_processor_config(spec.input_width, spec.input_height, spec.input_channels,
                                                    processor_input_type, this->normalize_, input_order);

  // Sync Utils if present
  if (this->esp32_camera_utils_) {
    this->esp32_camera_utils_->set_camera_image_format(
        this->camera_coord_.get_width(), this->camera_coord_.get_height(), this->camera_coord_.get_format());

    esp32_camera_utils::ImageProcessorConfig config;
    config.camera_width = this->camera_coord_.get_width();
    config.camera_height = this->camera_coord_.get_height();
    if (spec.input_channels == 1) {
      config.pixel_format = "GRAYSCALE";
    } else {
      config.pixel_format = this->camera_coord_.get_format();
    }
    config.model_width = spec.input_width;
    config.model_height = spec.input_height;
    config.model_channels = spec.input_channels;
    config.rotation = this->rotation_;
    config.input_type = static_cast<esp32_camera_utils::ImageProcessorInputType>(processor_input_type);
    config.normalize = this->normalize_;
    config.input_order = input_order;

    this->esp32_camera_utils_->reinitialize_image_processor(config);
  }
}

}  // namespace meter_reader_tflite
}  // namespace esphome
// The definitions below are outside the namespace in every build, not only with the task
using namespace esphome::meter_reader_tflite;

#ifdef SUPPORT_DOUBLE_BUFFERING

void MeterReaderTFLite::inference_task(void *arg) {
  auto *self = static_cast<MeterReaderTFLite *>(arg);
  InferenceJob *job = nullptr;

  while (self->task_running_.load()) {
    // Idle until a job arrives (or shutdown is signalled via a poison pill).
    job = nullptr;

    // Use timeout to allow periodic checking of task_running_
    if (xQueueReceive(self->input_queue_, &job, 500 / portTICK_PERIOD_MS) == pdTRUE) {
      if (job == nullptr) {
        // Poison pill received -- clean shutdown. The task deletes itself below,
        // so stack-local destructors (InferenceResultPtr, job) run and pool slots
        // are released instead of leaked by a force-delete.
        break;
      }

      ESP_LOGD(TAG, "Inference Task: Job received. Starting TFLite...");
      uint32_t start = millis();

      // Invoke TFLite (Thread-Safe because only this task calls it)
      auto tflite_results = self->tflite_coord_.run_inference(job->crops);

      InferenceResultPtr res = allocate_inference_result();
      res->inference_time = millis() - start;
      res->total_start_time = job->start_time;
      res->request_time = job->request_time;
#ifdef DEBUG_METER_READER_MEMORY
      res->arena_used_bytes = self->tflite_coord_.get_arena_used_bytes();
#endif
      res->success = true;

      for (auto &r : tflite_results) {
        res->readings.push_back(r.value);
        res->probabilities.push_back(r.confidence);
        res->success = res->success && r.success;
      }

      // Clean up job inputs
      free_inference_job(job);

      // Send back
      ESP_LOGD(TAG, "Inference Task: TFLite done in %u ms. Sending to output queue...",
               static_cast<unsigned>(millis() - start));
      InferenceResult *res_ptr = res.get();
      if (xQueueSend(self->output_queue_, &res_ptr, 100 / portTICK_PERIOD_MS) != pdTRUE) {
        // Queue push failed, likely due to main loop backpressure. Drop result to prevent blocking.
        // res unique_ptr will auto-cleanup via free_inference_result when it goes out of scope
      } else {
        res.release();  // Ownership transferred to queue consumer
      }
      job = nullptr;
    }
  }
  ESP_LOGI(TAG, "Inference task stopping...");
  self->task_exited_.store(true);
  vTaskDelete(nullptr);
}

void MeterReaderTFLite::start_inference_pipeline() {
  if (this->inference_task_handle_ != nullptr)
    return;  // Already running

  ESP_LOGI(TAG, "Initializing Double Buffering Pipeline...");
  this->input_queue_ = xQueueCreate(1, sizeof(InferenceJob *));      // Pointer depth 1 (Backpressure)
  this->output_queue_ = xQueueCreate(2, sizeof(InferenceResult *));  // Pointer depth 2

  if (!this->input_queue_ || !this->output_queue_) {
    ESP_LOGE(TAG, "Failed to create queues!");
    if (this->main_logs_)
      this->main_logs_->publish_state("CRITICAL: Failed to create queues!");
    this->mark_failed();
    return;
  }

  this->task_exited_ = false;
  this->task_running_ = true;
  BaseType_t res = xTaskCreatePinnedToCore(MeterReaderTFLite::inference_task, "inference_task",
                                           16384,  // Stack size
                                           this,   // Pass this instance
                                           1,      // Priority (Low)
                                           &this->inference_task_handle_,
                                           0  // Pin to Core 0 (Main Loop is usually Core 1)
  );

  if (res != pdPASS) {
    ESP_LOGE(TAG, "Failed to create inference task!");
    if (this->main_logs_)
      this->main_logs_->publish_state("CRITICAL: Failed to create inference task!");
    this->task_running_ = false;
    this->mark_failed();
    return;
  }
  ESP_LOGI(TAG, "Double Buffering active on Core 0");
}

bool MeterReaderTFLite::try_stop_inference_pipeline_() {
  if (!this->inference_task_handle_)
    return true;

  if (this->task_running_.exchange(false)) {
    ESP_LOGI(TAG, "Stopping Inference Pipeline...");
    // Poison pill: a nullptr InferenceJob* wakes a blocked inference task. When
    // the queue is full instead, the task sees task_running_ after its job.
    InferenceJob *poison = nullptr;
    xQueueSend(this->input_queue_, &poison, 0);
  }
  if (!this->task_exited_.load())
    return false;
  this->inference_task_handle_ = nullptr;

  // Drain input queue to free InferenceJob pointers
  InferenceJob *leaked_job = nullptr;
  while (xQueueReceive(this->input_queue_, &leaked_job, 0) == pdTRUE) {
    if (leaked_job)
      free_inference_job(leaked_job);
  }

  // Drain output queue
  InferenceResult *res_ptr = nullptr;
  while (xQueueReceive(this->output_queue_, &res_ptr, 0) == pdTRUE) {
    if (res_ptr)
      free_inference_result(res_ptr);
  }

  vQueueDelete(this->input_queue_);
  vQueueDelete(this->output_queue_);
  this->input_queue_ = nullptr;
  this->output_queue_ = nullptr;

  ESP_LOGI(TAG, "Inference Pipeline Stopped");
  return true;
}

#endif

void MeterReaderTFLite::start_flash_calibration() {
  if (!this->enable_flash_calibration_) {
    ESP_LOGW(TAG, "Flash calibration is disabled in config");
    if (this->main_logs_)
      this->main_logs_->publish_state("Flash calibration disabled");
    return;
  }
  ESP_LOGI(TAG, "Starting flash calibration...");
  if (this->main_logs_)
    this->main_logs_->publish_state("Starting flash calibration...");

  // Initialize/Reset Calibration State (single source of truth from .cpp constexpr)
  this->calibration_.state = FlashCalibrationHandler::CALIBRATING_PRE;
  this->calibration_.start_pre = CALIBRATION_START_PRE_MS;
  this->calibration_.end_pre = CALIBRATION_END_PRE_MS;
  this->calibration_.step_pre = CALIBRATION_STEP_PRE_MS;

  this->calibration_.start_post = CALIBRATION_START_POST_MS;
  this->calibration_.end_post = CALIBRATION_END_POST_MS;
  this->calibration_.step_post = CALIBRATION_STEP_POST_MS;

  this->calibration_.current_pre = this->calibration_.start_pre;
  this->calibration_.current_post = this->calibration_.start_post;
  this->calibration_.baseline_confidence = 0.0f;
  this->calibration_.best_confidence = 0.0f;

  // Set initial timing
  this->flashlight_coord_.set_timing(this->calibration_.current_pre, this->calibration_.current_post);

  // Trigger first inference
  this->force_flash_inference();
}

void MeterReaderTFLite::update_calibration(float confidence) {
  if (!this->enable_flash_calibration_)
    return;
  if (!this->is_calibrating())
    return;

  char log_msg[100];
  bool next_step = false;

  // 1. Establish Baseline (First run of Pre-Phase)
  if (this->calibration_.baseline_confidence == 0.0f) {
    this->calibration_.baseline_confidence = confidence;
    this->calibration_.best_pre = this->calibration_.current_pre;
    this->calibration_.best_post = this->calibration_.current_post;
    this->calibration_.best_confidence = confidence;
    snprintf(log_msg, sizeof(log_msg), "Baseline Conf: %.1f%%. Testing Pre: %u", confidence * 100.0f,
             static_cast<unsigned>(this->calibration_.current_pre));
    next_step = true;
  } else {
    // Check if worse
    if (confidence < (this->calibration_.baseline_confidence - 0.05f)) {  // 5% drop threshold
      snprintf(log_msg, sizeof(log_msg), "Conf dropped to %.1f%% (Baseline %.1f%%). Step Failed.", confidence * 100.0f,
               this->calibration_.baseline_confidence * 100.0f);
      // Dropped too much, stop this phase or revert
      if (this->calibration_.state == FlashCalibrationHandler::CALIBRATING_PRE) {
        this->calibration_.state = FlashCalibrationHandler::CALIBRATING_POST;
        this->calibration_.current_pre = this->calibration_.best_pre;     // Revert
        this->calibration_.current_post = this->calibration_.start_post;  // Start Post phase
        snprintf(log_msg, sizeof(log_msg), "Pre-Phase Done. Best: %ums. Starting Post-Phase.",
                 static_cast<unsigned>(this->calibration_.best_pre));
      } else if (this->calibration_.state == FlashCalibrationHandler::CALIBRATING_POST) {
        this->calibration_.state = FlashCalibrationHandler::FINISHED;
        this->calibration_.current_post = this->calibration_.best_post;  // Revert
        snprintf(log_msg, sizeof(log_msg), "Calibration Done! Best: Pre=%ums, Post=%ums",
                 static_cast<unsigned>(this->calibration_.best_pre),
                 static_cast<unsigned>(this->calibration_.best_post));
        if (this->main_logs_)
          this->main_logs_->publish_state(log_msg);
      }
    } else {
      // Good result, store as best and continue
      this->calibration_.best_confidence = confidence;
      if (this->calibration_.state == FlashCalibrationHandler::CALIBRATING_PRE) {
        this->calibration_.best_pre = this->calibration_.current_pre;
        snprintf(log_msg, sizeof(log_msg), "Pre-Time %ums OK (Wait 1s...)",
                 static_cast<unsigned>(this->calibration_.current_pre));
        next_step = true;
      } else {
        this->calibration_.best_post = this->calibration_.current_post;
        snprintf(log_msg, sizeof(log_msg), "Post-Time %ums OK (Wait 1s...)",
                 static_cast<unsigned>(this->calibration_.current_post));
        next_step = true;
      }
    }
  }

  ESP_LOGI(TAG, "%s", log_msg);
  if (this->main_logs_)
    this->main_logs_->publish_state(log_msg);
  if (this->inference_logs_)
    this->inference_logs_->publish_state(log_msg);

  if (this->calibration_.state != FlashCalibrationHandler::FINISHED && next_step) {
    // Advance parameters
    if (this->calibration_.state == FlashCalibrationHandler::CALIBRATING_PRE) {
      if (this->calibration_.current_pre > (this->calibration_.end_pre + this->calibration_.step_pre)) {
        this->calibration_.current_pre -= this->calibration_.step_pre;
      } else {
        // Reached end of range
        this->calibration_.state = FlashCalibrationHandler::CALIBRATING_POST;
        this->calibration_.current_pre = this->calibration_.best_pre;
        this->calibration_.current_post = this->calibration_.start_post;
      }
    } else {
      if (this->calibration_.current_post > (this->calibration_.end_post + this->calibration_.step_post)) {
        this->calibration_.current_post -= this->calibration_.step_post;
      } else {
        this->calibration_.state = FlashCalibrationHandler::FINISHED;
      }
    }
  }

  if (this->calibration_.state != FlashCalibrationHandler::FINISHED) {
    this->flashlight_coord_.set_timing(this->calibration_.current_pre, this->calibration_.current_post);
    this->set_timeout(1000, [this]() { this->force_flash_inference(); });
  } else {
    // Finished, do final logging
    char fin[100];
    snprintf(fin, sizeof(fin), "Done. Optimal: Pre=%ums, Post=%ums", static_cast<unsigned>(this->calibration_.best_pre),
             static_cast<unsigned>(this->calibration_.best_post));
    if (this->main_logs_)
      this->main_logs_->publish_state(fin);
    if (this->inference_logs_)
      this->inference_logs_->publish_state(fin);

    this->calibration_.state = FlashCalibrationHandler::IDLE;
  }
}

void MeterReaderTFLite::unload_resources() {
  if (this->resource_state_ != ResourceState::LOADED) {
    ESP_LOGW(TAG, "Unload ignored: resources are %s",
             this->resource_state_ == ResourceState::UNLOADED ? "already unloaded" : "still loading or unloading");
    return;
  }
  ESP_LOGI(TAG, "Unloading MeterReaderTFLite resources...");
  this->resource_state_ = ResourceState::UNLOADING;

  // 1. Pause processing
  this->pause_processing_.store(true);

  // 2. Stop Flashlight (stop timers/sequences)
  this->flashlight_coord_.disable_flash();

  this->finish_unload_();
}

void MeterReaderTFLite::finish_unload_() {
#ifdef SUPPORT_DOUBLE_BUFFERING
  // A running inference owns the model and its locks; come back when it is done.
  if (!this->try_stop_inference_pipeline_()) {
    this->set_timeout("finish_unload", 100, [this]() { this->finish_unload_(); });
    return;
  }
#endif

  // 3. Unload TFLite Model & Arena
  this->tflite_coord_.unload_model();

  // 4. Unload Camera ImageProcessor
  this->camera_coord_.unload();

#ifdef SUPPORT_DOUBLE_BUFFERING
  // 5. Free Object Pools
  inference_job_pool.reset();
  inference_result_pool.reset();
  inference_job_used.reset();
  inference_result_used.reset();
#endif
  this->resource_state_ = ResourceState::UNLOADED;

  // 6. Force Heap Collection/Debug
  ESP_LOGI(TAG, "Resources unloaded. Heap status:");
  heap_caps_check_integrity_all(true);
  ESP_LOGI(TAG, "  Internal Free: %d bytes", heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
  ESP_LOGI(TAG, "  SPIRAM Free: %d bytes", heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
}

void MeterReaderTFLite::reload_resources() {
  if (this->resource_state_ != ResourceState::UNLOADED) {
    ESP_LOGW(TAG, "Reload ignored: unload the resources first");
    return;
  }
  ESP_LOGI(TAG, "Reloading MeterReaderTFLite resources...");
  this->resource_state_ = ResourceState::LOADING;

  // Use timeout to schedule on main loop tick to avoid stack issues/recursion
  this->set_timeout(100, [this]() {
    if (!this->tflite_coord_.load_model()) {
      ESP_LOGE(TAG, "Failed to reload model!");
      this->resource_state_ = ResourceState::UNLOADED;
      return;
    }

    // Use consolidated helper (replaces duplicated ImageProcessorConfig construction)
    auto spec = this->tflite_coord_.get_model_spec();
    int processor_input_type = TFLiteCoordinator::to_processor_input_type(spec.input_type);
    this->refresh_image_processor_config(processor_input_type);

#ifdef SUPPORT_DOUBLE_BUFFERING
    allocate_inference_pools();
    this->start_inference_pipeline();
#endif

    // Resume processing
    this->resource_state_ = ResourceState::LOADED;
    this->pause_processing_.store(false);
    ESP_LOGI(TAG, "Resources reloaded and processing resumed.");
  });
}

#ifdef USE_DATA_COLLECTOR
// Data Collection Helper to serialize inference results to JSON
std::string MeterReaderTFLite::serialize_inference_metadata(const std::string &value, float confidence,
                                                            const esphome::StaticVector<float, 16> &readings,
                                                            const esphome::StaticVector<float, 16> &confidences,
                                                            int width, int height) {
  // Simple JSON construction
  // Format: {"val":"VALUE","conf":0.95,"w":WIDTH,"h":HEIGHT,"digits":[{"val":1,"conf":0.99,"box":[x,y,w,h]},...]}

  std::string json;
  json.reserve(512);

  char buffer[128];
  snprintf(buffer, sizeof(buffer), "{\"val\":\"%s\",\"conf\":%.3f,\"w\":%d,\"h\":%d", value.c_str(), confidence, width,
           height);
  json += buffer;

  float rot = (this->esp32_camera_utils_) ? this->esp32_camera_utils_->get_rotation() : this->rotation_;
  snprintf(buffer, sizeof(buffer), ",\"rot\":%.1f", rot);
  json += buffer;

  json += ",\"digits\":[";

  // E5: bind the handler's zones by const-ref -- avoids a heap std::vector copy
  // (this path only runs on a collection trigger, but the copy is trivially avoidable).
  const auto &zones = this->crop_zone_handler_.get_zones();

  for (size_t i = 0; i < readings.size(); i++) {
    if (i > 0)
      json += ",";

    // Find crop zone for this index
    int x = 0, y = 0, w = 0, h = 0;
    if (i < zones.size()) {
      x = zones[i].x1;
      y = zones[i].y1;
      w = zones[i].x2 - zones[i].x1;
      h = zones[i].y2 - zones[i].y1;
    }

    float digit_val = 0.0f;
    if (i < readings.size()) {
      digit_val = readings[i];
      if (digit_val >= 9.99f && digit_val <= 10.01f) {
        digit_val = 0.0f;
      }
    }

    float conf = 0.0f;
    if (i < confidences.size())
      conf = confidences[i];

    snprintf(buffer, sizeof(buffer), "{\"val\":%g,\"conf\":%.3f,\"box\":[%d,%d,%d,%d]}", digit_val, conf, x, y, w, h);
    json += buffer;
  }

  json += "]}";
  return json;
}
#endif
