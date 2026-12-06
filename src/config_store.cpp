#include "config_store.hpp"

#include "blackbox.hpp"

#if defined(ARDUINO) && defined(ESP32)
#include <Preferences.h>
#include <cstring>

namespace fc::hw {

namespace {
constexpr uint32_t kConfigMagic = 0x46435333u;  // "FCS3"
struct StoredBlob {
  uint32_t magic = kConfigMagic;
  FlightConfig cfg{};
  uint16_t crc16 = 0;
};
}  // namespace

bool ConfigStore::load(FlightConfig& cfg) const {
  Preferences prefs;
  if (!prefs.begin("fpv_fc", true)) return false;
  StoredBlob blob{};
  const size_t n = prefs.getBytes("cfg", &blob, sizeof(blob));
  prefs.end();
  if (n != sizeof(blob) || blob.magic != kConfigMagic) return false;
  const uint16_t crc = blackbox_crc16(reinterpret_cast<const uint8_t*>(&blob),
                                      sizeof(blob) - sizeof(blob.crc16));
  if (crc != blob.crc16) return false;
  cfg = blob.cfg;
  return true;
}

bool ConfigStore::save(const FlightConfig& cfg) const {
  StoredBlob blob{};
  blob.magic = kConfigMagic;
  blob.cfg = cfg;
  blob.crc16 = blackbox_crc16(reinterpret_cast<const uint8_t*>(&blob),
                              sizeof(blob) - sizeof(blob.crc16));
  Preferences prefs;
  if (!prefs.begin("fpv_fc", false)) return false;
  const size_t written = prefs.putBytes("cfg", &blob, sizeof(blob));
  prefs.end();
  return written == sizeof(blob);
}

bool ConfigStore::clear() const {
  Preferences prefs;
  if (!prefs.begin("fpv_fc", false)) return false;
  const bool ok = prefs.clear();
  prefs.end();
  return ok;
}

}  // namespace fc::hw

#else
namespace fc::hw {
bool ConfigStore::load(FlightConfig&) const { return false; }
bool ConfigStore::save(const FlightConfig&) const { return false; }
bool ConfigStore::clear() const { return false; }
}  // namespace fc::hw
#endif
