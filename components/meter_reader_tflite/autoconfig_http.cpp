// The search on a server (tools/autoconfig_server): one whole frame goes there, and the window, the rotation and the
// zones come back as JSON. Compiled only with a server_url.

#include "autoconfig.h"

#ifdef USE_METER_READER_TFLITE_AUTOCONFIG_SERVER

#include <cmath>
#include <cstring>
#include <new>

#include <esp_http_client.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <sdkconfig.h>
#ifdef CONFIG_MBEDTLS_CERTIFICATE_BUNDLE
#include <esp_crt_bundle.h>
#endif

#include "esphome/components/json/json_util.h"
#include "esphome/core/log.h"

namespace esphome::meter_reader_tflite_autoconfig {

ESPHOME_LOG_TAG(TAG, "meter_reader_tflite_autoconfig");

// A free cloud host may take a minute to wake.
static constexpr int SERVER_TIMEOUT_MS = 90000;
static constexpr uint32_t UNREACHED_RETRY_MS = 60 * 1000;
// A server that answers with a failure is asked less often: a public one counts the searches.
static constexpr uint32_t REFUSED_RETRY_MS = 10 * 60 * 1000;
static constexpr uint32_t LIMITED_RETRY_MS = 60 * 60 * 1000;
// Enough for TLS.
static constexpr uint32_t TASK_STACK = 8192;
// As for a search on the device.
static constexpr int MIN_DIGITS = 3;

void MeterReaderTFLiteAutoconfig::server_task_(void *arg) {
  auto *call = static_cast<ServerCall *>(arg);
  esp_http_client_config_t config{};
  config.url = call->url;
  config.method = HTTP_METHOD_POST;
  config.timeout_ms = SERVER_TIMEOUT_MS;
#ifdef CONFIG_MBEDTLS_CERTIFICATE_BUNDLE
  config.crt_bundle_attach = esp_crt_bundle_attach;
#endif
  esp_http_client_handle_t client = esp_http_client_init(&config);
  if (client != nullptr) {
    esp_http_client_set_header(client, "Content-Type", "image/jpeg");
    if (call->api_key[0] != '\0')
      esp_http_client_set_header(client, "X-Api-Key", call->api_key);
    const int length = static_cast<int>(call->length);
    if (esp_http_client_open(client, length) == ESP_OK) {
      const char *data = reinterpret_cast<const char *>(call->jpeg.get());
      int sent = 0;
      while (sent < length) {
        const int written = esp_http_client_write(client, data + sent, length - sent);
        if (written <= 0)
          break;
        sent += written;
      }
      if (sent == length && esp_http_client_fetch_headers(client) >= 0) {
        const int read = esp_http_client_read_response(client, call->response, sizeof(call->response) - 1);
        if (read >= 0) {
          call->response[read] = '\0';
          call->status = esp_http_client_get_status_code(client);
        }
      }
    }
    esp_http_client_cleanup(client);
  }
  // Nothing of the call may be touched after this: the component frees it.
  call->done.store(true);
  vTaskDelete(nullptr);
}

void MeterReaderTFLiteAutoconfig::send_frame_(camera::CameraImage &image) {
  this->call_.reset(new (std::nothrow) ServerCall());
  const size_t length = image.get_data_length();
  if (this->call_ != nullptr)
    this->call_->jpeg = RAMAllocator<uint8_t>().make_unique_array_for_overwrite(length);
  if (this->call_ == nullptr || this->call_->jpeg == nullptr) {
    this->fail_("No memory for the picture");
    return;
  }
  // A copy: the camera needs its buffer back long before the server answers.
  std::memcpy(this->call_->jpeg.get(), image.get_data_buffer(), length);
  this->call_->length = length;
  this->call_->url = this->server_url_;
  this->call_->api_key = this->api_key_;
  ESP_LOGD(TAG, "Sending %zu bytes to %s", length, this->server_url_);
  this->state_ = STATE_SERVER;
  if (xTaskCreate(server_task_, "autoconfig", TASK_STACK, this->call_.get(), 1, nullptr) != pdPASS) {
    this->fail_("Could not start the request");
    return;
  }
  this->enable_loop();
}

void MeterReaderTFLiteAutoconfig::poll_server_() {
  if (!this->call_->done.load())
    return;
  this->disable_loop();
  const int status = this->call_->status;
  if (status == 200 && this->read_answer_(this->call_->response)) {
    this->call_.reset();
    this->apply_(this->placement_);
    return;
  }
  // The server says why in "error".
  std::string reason = status == 0 ? "Server not reached" : "Unusable answer from the server";
  if (status != 0 && status != 200) {
    json::parse_json(std::string(this->call_->response), [&reason](JsonObject root) -> bool {
      reason = root["error"] | "The server refused the picture";
      return true;
    });
    ESP_LOGW(TAG, "The server answered %d", status);
  }
  this->fail_(reason.c_str(), status == 0 ? UNREACHED_RETRY_MS : status == 429 ? LIMITED_RETRY_MS : REFUSED_RETRY_MS);
}

bool MeterReaderTFLiteAutoconfig::read_answer_(const char *answer) {
  return json::parse_json(std::string(answer), [this](JsonObject root) -> bool {
    // Nothing of the answer is taken on trust: it moves the camera's window.
    if ((root["version"] | 0) != 1 || !(root["ok"] | false) || (root["frame"][0] | 0) != this->frame_width_ ||
        (root["frame"][1] | 0) != this->frame_height_)
      return false;
    const int x = root["window"]["x"] | -1;
    const int y = root["window"]["y"] | -1;
    const int width = root["window"]["width"] | 0;
    const int height = root["window"]["height"] | 0;
    // Whole JPEG blocks from a multiple of four pixels, as place_counter() makes them.
    if (x < 0 || y < 0 || x % 4 != 0 || y % 4 != 0 || width <= 0 || height <= 0 || width % 16 != 0 || height % 8 != 0 ||
        x + width > this->frame_width_ || y + height > this->frame_height_)
      return false;
    const float rotation = root["rotation"] | 0.0f;
    if (!std::isfinite(rotation) || std::fabs(rotation) > 180.0f)
      return false;
    const meter_window_reader::Rotation canvas(rotation, width, height);
    JsonArray zones = root["zones"];
    const int count = static_cast<int>(zones.size());
    if (count < MIN_DIGITS || count > MAX_DIGITS)
      return false;
    Zone bounds{canvas.width(), canvas.height(), 0, 0};
    for (int i = 0; i < count; i++) {
      const Zone zone{zones[i][0] | -1, zones[i][1] | -1, zones[i][2] | -1, zones[i][3] | -1};
      if (zone.x1 < 0 || zone.y1 < 0 || zone.x1 >= zone.x2 || zone.y1 >= zone.y2 || zone.x2 > canvas.width() ||
          zone.y2 > canvas.height())
        return false;
      this->digits_[i] = zone;
      bounds = {std::min(bounds.x1, zone.x1), std::min(bounds.y1, zone.y1), std::max(bounds.x2, zone.x2),
                std::max(bounds.y2, zone.y2)};
    }
    this->digit_count_ = count;
    this->placement_ = {
        static_cast<int16_t>(x),         static_cast<int16_t>(y),         static_cast<int16_t>(width),
        static_cast<int16_t>(height),    static_cast<int16_t>(bounds.x1), static_cast<int16_t>(bounds.y1),
        static_cast<int16_t>(bounds.x2), static_cast<int16_t>(bounds.y2), rotation};
    return true;
  });
}

}  // namespace esphome::meter_reader_tflite_autoconfig

#endif  // USE_METER_READER_TFLITE_AUTOCONFIG_SERVER
