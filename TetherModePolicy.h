#pragma once
#include <stdint.h>

// The Pi MUST select a mode explicitly after USB HELLO; unknown mode stays stopped.
// MAPPING (and BASE/LOCALIZATION) bypass the tether; NAVIGATION applies it.
enum TetherRunMode : uint8_t {
  TETHER_MODE_UNSET = 0,
  TETHER_MODE_MAPPING = 1,
  TETHER_MODE_NAVIGATION = 2
};

inline float tetherDriveFactor(TetherRunMode mode, float sensorFactor, bool sensorFresh) {
  if (mode == TETHER_MODE_MAPPING) return 1.0f;
  if (mode == TETHER_MODE_NAVIGATION && sensorFresh) return sensorFactor;
  return 0.0f;  // Unknown mode or stale ADC in navigation: no motor commands.
}
