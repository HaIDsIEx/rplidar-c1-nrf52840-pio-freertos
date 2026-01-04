#include <Arduino.h>
#include <Adafruit_TinyUSB.h>

#include "app/LidarComputeScanTask.h"
#include "drivers/LidarScanQueue.h"
#include "drivers/LidarRxTask.h"

#include "app/Config.h"

LidarScanQueue scanQueue;
LidarComputeScanTask lidarCompute(scanQueue.rb());
LidarRxTask lidarRx(Serial1, LIDAR_UART_BAUD, &scanQueue.rb());


void setup() {
  Serial.begin(1000000); // For point transmition over Serial -> as fast as possible
  delay(200);

  Serial.println("Boot");

  lidarCompute.begin();
  lidarRx.setComputeHandle(lidarCompute.handle());
  lidarRx.begin();

  delay(2000);

  rplidar_response_device_info_t info{};
  u_result di = lidarRx.getDeviceInfo(info, 500);
  Serial.print("DeviceInfo result: "); Serial.println(di);

  if (di == RESULT_OK) {
    Serial.print("Model: "); Serial.println(info.model);
    Serial.print("FW: "); Serial.println(info.firmware_version);
    Serial.print("HW: "); Serial.println(info.hardware_version);

    Serial.print("Serial: ");
    for (int i = 0; i < 16; i++) {
      if (info.serialnum[i] < 16) Serial.print("0");
      Serial.print(info.serialnum[i], HEX);
    }
    Serial.println();
  }

  rplidar_response_device_health_t health{};
  Serial.println(lidarRx.getHealth(health, 500));

  Serial.println(lidarRx.startScanNormal(false, 500));
}

void loop() {
  static uint32_t last = 0;
  if (millis() - last > 1000) {
    last = millis();

    Serial.print(" | ScanQ size: ");
    Serial.print(scanQueue.rb().size());
    Serial.print(" dropped scans: ");
    Serial.print(scanQueue.droppedScans());

    Serial.print(" | processed scans: ");
    Serial.print(lidarCompute.processedScans());
    Serial.print(" processed pts: ");
    Serial.println(lidarCompute.processedPoints());
  }
  delay(10);
}
