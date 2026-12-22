#pragma once
// Minimal stand-in for ESPHome, only for the host tests.
#include <cstddef>
#include <cstdint>

namespace esphome {
namespace setup_priority {
inline constexpr float DATA = 600.0f;
}
class Component {
 public:
  virtual ~Component() = default;
  virtual void setup() {}
  virtual void dump_config() {}
  virtual float get_setup_priority() const { return 0.0f; }
};
inline uint32_t g_millis = 1000;  // Advanced by the tests
inline uint32_t millis() { return g_millis; }
inline uint32_t fnv1_hash(const char * /*str*/) { return 1; }
}  // namespace esphome
