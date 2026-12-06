#include "nvs_storage.hpp"

#if defined(ARDUINO) && defined(ESP32)
#include <Preferences.h>

namespace fc::hw {

namespace {
Preferences g_prefs;
constexpr uint32_t kCfgMagic = 0xFC530002u;
}  // namespace

bool NvsConfigStorage::begin(const char* ns) {
  ns_ = ns;
  ready_ = g_prefs.begin(ns_, false);
  return ready_;
}

bool NvsConfigStorage::load(FlightConfig& cfg) {
  if (!ready_) return false;
  if (g_prefs.getUInt("magic", 0) != kCfgMagic) {
    return false;
  }
  const size_t n = g_prefs.getBytes("cfg", &cfg, sizeof(FlightConfig));
  return (n == sizeof(FlightConfig));
}

bool NvsConfigStorage::save(const FlightConfig& cfg) {
  if (!ready_) return false;
  const size_t n = g_prefs.putBytes("cfg", &cfg, sizeof(FlightConfig));
  g_prefs.putUInt("magic", kCfgMagic);
  return (n == sizeof(FlightConfig));
}

bool NvsConfigStorage::reset_defaults() {
  if (!ready_) return false;
  return g_prefs.clear();
}

}  // namespace fc::hw

#else
namespace fc::hw {
bool NvsConfigStorage::begin(const char*) { return false; }
bool NvsConfigStorage::load(FlightConfig&) { return false; }
bool NvsConfigStorage::save(const FlightConfig&) { return false; }
bool NvsConfigStorage::reset_defaults() { return false; }
}  // namespace fc::hw
#endif
