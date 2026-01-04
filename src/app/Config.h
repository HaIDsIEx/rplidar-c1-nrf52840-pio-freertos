#pragma once
#include <stdint.h>

// ===============================
// LIDAR CONFIG
// ===============================

// UART
static constexpr uint32_t LIDAR_UART_BAUD = 460800;

// RX byte buffer (UART → Parser)
static constexpr size_t LIDAR_RX_BYTE_BUFFER = 8192;

// Max points per single 360° scan
// Usually about ~512
static constexpr uint16_t LIDAR_MAX_POINTS_PER_SCAN = 600;
static constexpr uint16_t LIDAR_MIN_POINTS_PER_SCAN = 400;

// How many complete scans may be queued
// effective capacity = N-1 (RingBufferSPSC)
static constexpr size_t LIDAR_SCAN_QUEUE_CAP = 10;

// ===============================
// TASK PRIORITIES
// ===============================

static constexpr UBaseType_t TASK_PRIO_LIDAR_RX     = 3;
static constexpr UBaseType_t TASK_PRIO_SCAN_BUILDER = 2;
static constexpr UBaseType_t TASK_PRIO_COMPUTE      = 1;