#pragma once
#include <stdint.h>
#include "RplidarTypes.h"

// Parser für rplidar_response_measurement_node_t (5 bytes)
class RplidarLegacyNodeParser {
public:
  bool feed(uint8_t b, rplidar_response_measurement_node_t& out) {
    buf_[pos_++] = b;

    if (pos_ == 1) {
      uint8_t currentbyte = buf_[0];
      uint8_t tmp = (currentbyte >> 1);
      if (((tmp ^ currentbyte) & 0x1) == 0) {
        pos_ = 0;
      }
      return false;
    }

    if (pos_ == 2) {
      // checkbit (LSB) must be 1
      if ((buf_[1] & RPLIDAR_RESP_MEASUREMENT_CHECKBIT) == 0) {
        pos_ = 0;
      }
      return false;
    }

    if (pos_ < sizeof(rplidar_response_measurement_node_t)) {
      return false;
    }

    // Node done
    const rplidar_response_measurement_node_t* n =
      reinterpret_cast<const rplidar_response_measurement_node_t*>(buf_);
    out = *n;

    pos_ = 0;
    return true;
  }

  void reset() { pos_ = 0; }

private:
  uint8_t buf_[sizeof(rplidar_response_measurement_node_t)] = {};
  uint8_t pos_ = 0;
};
