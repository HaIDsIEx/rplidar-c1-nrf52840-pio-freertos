#include "LidarRxTask.h"
#include "../app/Config.h"

LidarRxTask::LidarRxTask(HardwareSerial& serial,
                         uint32_t baud,
                         RingBufferSPSC<LidarScan, LIDAR_SCAN_QUEUE_CAP>* scanQueueRb)
: serial_(serial), baud_(baud), scanQueueRb_(scanQueueRb) {}

void LidarRxTask::begin() {
  serial_.begin(baud_);

  const uint16_t stackWords = 4096;
  const UBaseType_t prio = TASK_PRIO_LIDAR_RX;

  xTaskCreate(&LidarRxTask::taskEntry,
              "LidarRXScan",
              stackWords,
              this,
              prio,
              &handle_);
}

void LidarRxTask::taskEntry(void* arg) {
  static_cast<LidarRxTask*>(arg)->taskLoop();
}

// --------------------
// Deadline helpers
// --------------------
TickType_t LidarRxTask::makeDeadline(uint32_t timeout_ms) {
  return xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
}
bool LidarRxTask::deadlineReached(TickType_t deadline) {
  return (int32_t)(deadline - xTaskGetTickCount()) <= 0;
}

bool LidarRxTask::readByteUntil(uint8_t& out, TickType_t deadline) {
  while (!deadlineReached(deadline)) {
    int b = serial_.read();
    if (b >= 0) {
      out = (uint8_t)b;
      return true;
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  return false;
}

u_result LidarRxTask::waitResponseHeader(rplidar_ans_header_t& header, uint32_t timeout_ms) {
  uint8_t* hb = reinterpret_cast<uint8_t*>(&header);
  size_t recvPos = 0;

  const TickType_t deadline = makeDeadline(timeout_ms);

  while (recvPos < sizeof(rplidar_ans_header_t)) {
    uint8_t byte = 0;
    if (!readByteUntil(byte, deadline)) return RESULT_OPERATION_TIMEOUT;

    switch (recvPos) {
      case 0:
        if (byte != RPLIDAR_ANS_SYNC_BYTE1) continue;
        hb[recvPos++] = byte;
        break;
      case 1:
        if (byte != RPLIDAR_ANS_SYNC_BYTE2) { recvPos = 0; continue; }
        hb[recvPos++] = byte;
        break;
      default:
        hb[recvPos++] = byte;
        break;
    }
  }
  return RESULT_OK;
}

u_result LidarRxTask::sendCommand(uint8_t cmd, const void* payload, size_t payloadSize) {
  uint8_t pkt[2];
  pkt[0] = RPLIDAR_CMD_SYNC_BYTE;

  uint8_t cmd_flag = cmd;
  if (payload && payloadSize) cmd_flag |= RPLIDAR_CMDFLAG_HAS_PAYLOAD;
  pkt[1] = cmd_flag;

  serial_.write(pkt, sizeof(pkt));

  if (cmd_flag & RPLIDAR_CMDFLAG_HAS_PAYLOAD) {
    uint8_t checksum = 0;
    checksum ^= RPLIDAR_CMD_SYNC_BYTE;
    checksum ^= cmd_flag;
    checksum ^= (payloadSize & 0xFF);

    const uint8_t sizeByte = (uint8_t)(payloadSize & 0xFF);
    serial_.write(&sizeByte, 1);

    const uint8_t* p = reinterpret_cast<const uint8_t*>(payload);
    for (size_t i = 0; i < payloadSize; i++) checksum ^= p[i];

    serial_.write(p, sizeByte);
    serial_.write(&checksum, 1);
  }

  serial_.flush();
  return RESULT_OK;
}

void LidarRxTask::drainSerialInput(uint32_t ms) {
  const uint32_t t0 = millis();
  while ((millis() - t0) < ms) {
    while (serial_.read() >= 0) { /* discard */ }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

// --------------------
// Commands
// --------------------
u_result LidarRxTask::stop() {
  u_result ans = sendCommand(RPLIDAR_CMD_STOP);
  if (ans != RESULT_OK) return ans;
  is_scanning_ = false;
  drainSerialInput(10);
  return RESULT_OK;
}

u_result LidarRxTask::startScanNormal(bool force, uint32_t timeout_ms) {
  if (is_scanning_) return RESULT_ALREADY_DONE;

  stop();
  drainSerialInput(10);

  const uint8_t cmd = force ? RPLIDAR_CMD_FORCE_SCAN : RPLIDAR_CMD_SCAN;
  u_result ans = sendCommand(cmd);
  if (ans != RESULT_OK) return ans;

  rplidar_ans_header_t resp{};
  ans = waitResponseHeader(resp, timeout_ms);
  if (ans != RESULT_OK) return ans;

  if (resp.type != RPLIDAR_ANS_TYPE_MEASUREMENT) return RESULT_INVALID_DATA;

  const uint32_t header_size = (resp.size_q30_subtype & RPLIDAR_ANS_HEADER_SIZE_MASK);
  if (header_size < sizeof(rplidar_response_measurement_node_t)) return RESULT_INVALID_DATA;

  is_scanning_ = true;
  return RESULT_OK;
}

u_result LidarRxTask::getHealth(rplidar_response_device_health_t& healthinfo, uint32_t timeout_ms) {
  // Not while streaming Points!
  stop();
  drainSerialInput(10);

  u_result ans = sendCommand(RPLIDAR_CMD_GET_DEVICE_HEALTH);
  if (ans != RESULT_OK) return ans;

  rplidar_ans_header_t resp{};
  ans = waitResponseHeader(resp, timeout_ms);
  if (ans != RESULT_OK) return ans;

  if (resp.type != RPLIDAR_ANS_TYPE_DEVHEALTH) return RESULT_INVALID_DATA;

  const uint32_t size = (resp.size_q30_subtype & RPLIDAR_ANS_HEADER_SIZE_MASK);
  if (size < sizeof(rplidar_response_device_health_t)) return RESULT_INVALID_DATA;

  const TickType_t deadline = makeDeadline(timeout_ms);
  uint8_t* p = reinterpret_cast<uint8_t*>(&healthinfo);
  for (size_t i = 0; i < sizeof(rplidar_response_device_health_t); i++) {
    uint8_t byte = 0;
    if (!readByteUntil(byte, deadline)) return RESULT_OPERATION_TIMEOUT;
    p[i] = byte;
  }
  return RESULT_OK;
}

u_result LidarRxTask::getDeviceInfo(rplidar_response_device_info_t& info, uint32_t timeout_ms) {
  // Not while streaming Points!
  stop();
  drainSerialInput(10);

  u_result ans = sendCommand(RPLIDAR_CMD_GET_DEVICE_INFO);
  if (ans != RESULT_OK) return ans;

  rplidar_ans_header_t resp{};
  ans = waitResponseHeader(resp, timeout_ms);
  if (ans != RESULT_OK) return ans;

  if (resp.type != RPLIDAR_ANS_TYPE_DEVINFO) return RESULT_INVALID_DATA;

  const uint32_t size = (resp.size_q30_subtype & RPLIDAR_ANS_HEADER_SIZE_MASK);
  if (size < sizeof(rplidar_response_device_info_t)) return RESULT_INVALID_DATA;

  const TickType_t deadline = makeDeadline(timeout_ms);
  uint8_t* p = reinterpret_cast<uint8_t*>(&info);

  for (size_t i = 0; i < sizeof(rplidar_response_device_info_t); i++) {
    uint8_t byte = 0;
    if (!readByteUntil(byte, deadline)) return RESULT_OPERATION_TIMEOUT;
    p[i] = byte;
  }

  return RESULT_OK;
}


// --------------------
// Scan builder
// --------------------
void LidarRxTask::startNewScan(uint32_t now_us) {
  cur_scan_ = LidarScan{};
  cur_scan_.t_start_us = now_us;
  cur_scan_active_ = true;
}

void LidarRxTask::finalizeAndEnqueueScan(uint32_t now_us) {
  if (!cur_scan_active_) return;
  cur_scan_.t_end_us = now_us;

  if (cur_scan_.count > LIDAR_MIN_POINTS_PER_SCAN && scanQueueRb_) {
    scanQueueRb_->push(cur_scan_);
    produced_scans_++;

    if (compute_handle_) {
      xTaskNotifyGive(compute_handle_);
    }
  }
  cur_scan_active_ = false;
}

void LidarRxTask::taskLoop() {
  rplidar_response_measurement_node_t node{};

  for (;;) {
    if (!is_scanning_) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }

    int avail = serial_.available();
    if (avail <= 0) {
      vTaskDelay(pdMS_TO_TICKS(1));
      continue;
    }

    while (avail-- > 0) {
      int ib = serial_.read();
      if (ib < 0) break;
      uint8_t b = (uint8_t)ib;

      if (!parser_.feed(b, node)) continue;

      const uint32_t now_us = micros();
      const LidarPoint p = convertLegacyNodeToPoint(node);
      produced_points_++;

      const bool is_sync = (p.flags & 0x01) != 0;

      if (is_sync) {
        finalizeAndEnqueueScan(now_us);
        startNewScan(now_us);
      }

      if (!cur_scan_active_) continue;

      if (cur_scan_.count < LIDAR_MAX_POINTS_PER_SCAN) {
        cur_scan_.pts[cur_scan_.count++] = p;
      } else {
        cur_scan_.dropped_in_scan++;
      }
    }

    taskYIELD();
  }
}
