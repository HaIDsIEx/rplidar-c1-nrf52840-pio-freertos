#pragma once
#include "../core/RingBufferSPSC.hpp"
#include "../types/LidarScan.h"
#include "../app/Config.h"

class LidarScanQueue {
public:
  RingBufferSPSC<LidarScan, LIDAR_SCAN_QUEUE_CAP>& rb() { return rb_; }

  uint32_t droppedScans() const { return rb_.overflowCount(); }

private:
  RingBufferSPSC<LidarScan, LIDAR_SCAN_QUEUE_CAP> rb_;
};
