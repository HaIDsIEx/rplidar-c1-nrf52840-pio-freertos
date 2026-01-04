#pragma once
#include <stdint.h>
#include "../types/LidarPoint.h"
#include "RplidarTypes.h"

static inline LidarPoint convertLegacyNodeToPoint(const rplidar_response_measurement_node_t& n) {
  LidarPoint p{};

  const uint8_t quality6 = (n.sync_quality >> 2); // 0..63
  const uint16_t angle_q6 = (n.angle_q6_checkbit >> 1); // 15 bit
  const uint16_t dist_mm = (n.distance_q2 >> 2); // /4

  // angle_q6: degrees * 64
  // centi-deg = degrees * 100 = angle_q6 * 100 / 64
  const uint32_t angle_cdeg = (uint32_t(angle_q6) * 100u + 32u) / 64u; // +32 => rounding

  p.quality = quality6;
  p.angle_cdeg = uint16_t(angle_cdeg % 36000u);
  p.dist_mm = dist_mm;

  // syncbit is Bit0 in sync_quality
  p.flags = (n.sync_quality & RPLIDAR_RESP_MEASUREMENT_SYNCBIT) ? 1 : 0;

  return p;
}
