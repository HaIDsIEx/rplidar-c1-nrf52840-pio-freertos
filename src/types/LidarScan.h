#pragma once
#include <stdint.h>
#include "LidarPoint.h"
#include "../app/Config.h"

struct LidarScan {
  uint32_t t_start_us = 0;
  uint32_t t_end_us   = 0;
  uint16_t count      = 0;

  // How many overflow do we have?
  uint16_t dropped_in_scan = 0;

  LidarPoint pts[LIDAR_MAX_POINTS_PER_SCAN];
};
