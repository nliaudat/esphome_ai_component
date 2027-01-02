#include "tflite_meter_window.h"

#ifdef USE_TFLITE_MICRO_HELPER

#include "esphome/core/log.h"

namespace esphome::tflite_meter_window {

ESPHOME_LOG_TAG(TAG, "tflite_meter_window");

bool MeterWindowDecoder::decode(TfLiteTensor *const *outputs, size_t count) {
  this->reading_ = {};
  if (count != 1 || outputs == nullptr || outputs[0] == nullptr || outputs[0]->dims == nullptr) {
    ESP_LOGE(TAG, "A meter window model needs 1 output, this one has %zu", count);
    return false;
  }
  const TfLiteTensor *tensor = outputs[0];
  const TfLiteIntArray *dims = tensor->dims;
  if (dims->size != 3 || dims->data[0] != 1 || dims->data[1] <= 0 || dims->data[2] != static_cast<int>(CLASSES)) {
    ESP_LOGE(TAG, "The output tensor is not [1, slots, %zu]", CLASSES);
    return false;
  }
  bool read = true;
  const bool valid = read_window(this->reading_, static_cast<size_t>(dims->data[1]), this->blank_threshold_,
                                 [tensor, &read](size_t index) {
                                   float value = 0.0f;
                                   if (!tflite_output_processor::read_tensor_value(tensor, index, &value))
                                     read = false;
                                   return value;
                                 });
  if (!valid || !read) {
    this->reading_ = {};
    ESP_LOGE(TAG, "The output tensor cannot be read as digits");
    return false;
  }
  return true;
}

}  // namespace esphome::tflite_meter_window

#endif  // USE_TFLITE_MICRO_HELPER
