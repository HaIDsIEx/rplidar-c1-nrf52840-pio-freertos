#pragma once
#include <Arduino.h>
#include <cstddef>
#include <cstdio>

extern "C" {
  #include "FreeRTOS.h"
  #include "task.h"
}

#include "../core/RingBufferSPSC.hpp"
#include "../types/LidarScan.h"
#include "../app/Config.h"

class LidarComputeScanTask {
public:
  LidarComputeScanTask(RingBufferSPSC<LidarScan, LIDAR_SCAN_QUEUE_CAP>& scanRb)
  : scan_rb_(scanRb) {}

  void begin() {
    const uint16_t stackWords = 4096;
    const UBaseType_t prio = 1;

    xTaskCreate(&LidarComputeScanTask::taskEntry,
                "LidarComputeScan",
                stackWords,
                this,
                prio,
                &handle_);
  }

  TaskHandle_t handle() const { return handle_; }

  uint32_t processedScans() const { return processed_scans_; }
  uint32_t processedPoints() const { return processed_points_; }
  uint32_t emptyWakeups() const { return empty_wakeups_; }

private:
  static void taskEntry(void* arg) {
    static_cast<LidarComputeScanTask*>(arg)->taskLoop();
  }

  void taskLoop() {
    for (;;) {
      // Block until scans are ready
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

      // There could be multiple scans:
      LidarScan scan;
      bool gotAny = false;
      while (scan_rb_.pop(scan)) {
        gotAny = true;
        processScan(scan);
        processed_scans_++;
        processed_points_ += scan.count;
      }
      if (!gotAny) empty_wakeups_++;
    }
  }

  void processScan(const LidarScan& scan) {
    Serial.print("LidarComputeScanTask.h::processScan: Scan points: ");
    Serial.println(scan.count);

    for (uint16_t i = 0; i < scan.count; i++) {
      const LidarPoint& p = scan.pts[i];
      // p.angle_cdeg, p.dist_mm, p.quality
      // TODO: do something usefull!
    }
  }


private:
  RingBufferSPSC<LidarScan, LIDAR_SCAN_QUEUE_CAP>& scan_rb_;
  TaskHandle_t handle_ = nullptr;

  volatile uint32_t processed_scans_  = 0;
  volatile uint32_t processed_points_ = 0;
  volatile uint32_t empty_wakeups_    = 0;
};
