#pragma once
#include <stdint.h>

// ---- Result codes ----
using u_result = int;

static constexpr u_result RESULT_OK                = 0;
static constexpr u_result RESULT_OPERATION_FAIL    = -1;
static constexpr u_result RESULT_OPERATION_TIMEOUT = -2;
static constexpr u_result RESULT_INVALID_DATA      = -3;
static constexpr u_result RESULT_ALREADY_DONE      = -4;

// ---- RPLidar protocol constants (Slamtec) ----
static constexpr uint8_t RPLIDAR_CMD_SYNC_BYTE        = 0xA5;
static constexpr uint8_t RPLIDAR_CMDFLAG_HAS_PAYLOAD  = 0x80;
static constexpr uint8_t RPLIDAR_CMD_HQ_MOTOR_SPEED_CTRL = 0xA8;

static constexpr uint8_t RPLIDAR_ANS_SYNC_BYTE1       = 0xA5;
static constexpr uint8_t RPLIDAR_ANS_SYNC_BYTE2       = 0x5A;

// Commands (Basis)
static constexpr uint8_t RPLIDAR_CMD_STOP             = 0x25;
static constexpr uint8_t RPLIDAR_CMD_SCAN             = 0x20;
static constexpr uint8_t RPLIDAR_CMD_FORCE_SCAN       = 0x21;
static constexpr uint8_t RPLIDAR_CMD_GET_DEVICE_HEALTH= 0x52;
static constexpr uint8_t RPLIDAR_CMD_GET_DEVICE_INFO  = 0x50;
static constexpr uint8_t RPLIDAR_CMD_RESET            = 0x40;

// Answer types
static constexpr uint8_t RPLIDAR_ANS_TYPE_MEASUREMENT = 0x81;
static constexpr uint8_t RPLIDAR_ANS_TYPE_DEVHEALTH   = 0x06;
static constexpr uint8_t RPLIDAR_ANS_TYPE_DEVINFO     = 0x04;

static constexpr uint8_t RPLIDAR_RESP_MEASUREMENT_CHECKBIT = (0x1<<0);
static constexpr uint8_t RPLIDAR_RESP_MEASUREMENT_SYNCBIT = (0x1<<0);

static constexpr uint32_t RPLIDAR_ANS_HEADER_SIZE_MASK = 0x3FFFFFFF;

// ---- Packed structs matching Slamtec layout ----
#pragma pack(push, 1)

struct rplidar_cmd_packet_t {
  uint8_t syncByte;   // 0xA5
  uint8_t cmd_flag;   // cmd | payload flag
};

struct rplidar_ans_header_t {
  uint8_t  syncByte1;          // 0xA5
  uint8_t  syncByte2;          // 0x5A
  uint32_t size_q30_subtype;   // size in lower 30 bits
  uint8_t  type;               // answer type
};

struct rplidar_response_device_health_t {
  uint8_t  status;     // 0=Good, 1=Warning, 2=Error
  uint16_t error_code; // vendor-specific
};

struct rplidar_response_measurement_node_t {
  uint8_t  sync_quality;
  uint16_t angle_q6_checkbit;
  uint16_t distance_q2;
};

struct rplidar_payload_hq_spd_ctrl_t {
  uint16_t rpm;
};

struct rplidar_response_device_info_t {
  uint8_t  model;
  uint16_t firmware_version;
  uint8_t  hardware_version;
  uint8_t  serialnum[16];
};

#pragma pack(pop)

