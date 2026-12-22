#pragma once
// In-memory stand-in for the ESPHome preferences: one int slot.
#include <cstdint>

namespace esphome {
inline int g_stored = 0;
inline bool g_has_stored = false;
struct ESPPreferenceObject {
  bool save(const int *value) {
    g_stored = *value;
    g_has_stored = true;
    return true;
  }
  bool load(int *value) {
    if (g_has_stored)
      *value = g_stored;
    return g_has_stored;
  }
};
struct ESPPreferences {
  template<class T> ESPPreferenceObject make_preference(uint32_t /*key*/) { return {}; }
  bool sync() { return true; }
};
inline ESPPreferences g_preferences;
inline ESPPreferences *global_preferences = &g_preferences;
}  // namespace esphome
