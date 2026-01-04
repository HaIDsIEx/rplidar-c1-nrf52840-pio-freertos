#pragma once
#include <Arduino.h>

extern "C" {
  #include "FreeRTOS.h"
  #include "task.h"
}

#include "../core/RingBufferSPSC.hpp"
#include "../types/LidarScan.h"
#include "RplidarTypes.h"
#include "RplidarLegacyNodeParser.h"
#include "RplidarConvert.h"
#include "../app/Config.h"

class LidarRxTask {
public:
  LidarRxTask(HardwareSerial& serial,
              uint32_t baud,
              RingBufferSPSC<LidarScan, LIDAR_SCAN_QUEUE_CAP>* scanQueueRb = nullptr);

  void begin();

  // --- Commands ---
  u_result stop();
  u_result startScanNormal(bool force, uint32_t timeout_ms);
  u_result getHealth(rplidar_response_device_health_t& healthinfo, uint32_t timeout_ms);
  u_result getDeviceInfo(rplidar_response_device_info_t& info, uint32_t timeout_ms);

  // Wiring for compute notification (optional)
  void setComputeHandle(TaskHandle_t h) { compute_handle_ = h; }

  // Stats
  uint32_t producedScans() const { return produced_scans_; }
  uint32_t producedPoints() const { return produced_points_; }
  uint32_t droppedScans() const { return scanQueueRb_? scanQueueRb_->overflowCount() : 0; }

private:
  static void taskEntry(void* arg);
  void taskLoop();

  // --- helpers ---
  u_result sendCommand(uint8_t cmd, const void* payload=nullptr, size_t payloadSize=0);
  u_result waitResponseHeader(rplidar_ans_header_t& header, uint32_t timeout_ms);
  bool readByteUntil(uint8_t& out, TickType_t deadline);
  static TickType_t makeDeadline(uint32_t timeout_ms);
  static bool deadlineReached(TickType_t deadline);

  void drainSerialInput(uint32_t ms);

  // scan builder helpers
  void startNewScan(uint32_t now_us);
  void finalizeAndEnqueueScan(uint32_t now_us);

private:
  HardwareSerial& serial_;
  const uint32_t baud_;

  TaskHandle_t handle_ = nullptr;
  TaskHandle_t compute_handle_ = nullptr;

  RingBufferSPSC<LidarScan, LIDAR_SCAN_QUEUE_CAP>* scanQueueRb_ = nullptr;

  // Parser + scan building state
  RplidarLegacyNodeParser parser_;
  LidarScan cur_scan_{};
  bool cur_scan_active_ = false;

  bool is_scanning_ = false;

  volatile uint32_t produced_scans_ = 0;
  volatile uint32_t produced_points_ = 0;
};
