#pragma once
#include <stdint.h>

struct LidarPoint {
  uint16_t angle_cdeg;  // centi-degrees: 0..35999 (0.01°)
  uint16_t dist_mm;     // distance in mm
  uint8_t  quality;     // 0..63 in legacy node (6 bit), wie save as 0..255
  uint8_t  flags;       // e.g. syncbit/newScan etc. (optional)
};
