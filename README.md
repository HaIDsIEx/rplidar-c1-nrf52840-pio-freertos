# SLAMTEC RPLidar C1 on Adafruit nRF52840 (PlatformIO + FreeRTOS Example)

This repository provides a **working reference implementation** for using an **SLAMTEC RPLidar C1** with **Adafruit nRF52840 boards** (ItsyBitsy / Feather) using **Arduino + FreeRTOS (PlatformIO)**.

The focus is **not** on a polished library API, but on a **clean project structure** and a **robust data pipeline** that others can build upon.



## What this project does

- Communicates with **RPLidar C1 via UART**
- Parses legacy measurement nodes
- Groups measurements into **full 360° scans** using the sync bit
- Buffers **complete scans**
- Exposes clear drop counters (points / scans)

This avoids many common pitfalls when using RPLidar on small MCUs.



## Architecture overview

- SLAMTEC RPLidar C1 (UART)
- LidarRxTask
  - continuously reads UART byte stream
  - parses legacy measurement nodes
  - converts nodes into custom LidarPoints
  - groups points into full 360° scans using the sync bit
- ScanQueue (RingBuffer of full scans)
- Example LidarComputeScanTask (FreeRTOS task)

**Idea:**  
The RPLidar C1 data stream is continuously consumed and converted into complete 360° scans. These scans are buffered and processed asynchronously, allowing robust operation even under high computational load.


### About drops (aka: a lot of data for a small MCU)

Drops of scans (if the MCU is e.g. overloaded) are **expected and measurable**:

- **Dropped points**: scan exceeded internal max size (typical a full 360° scan has about 512 Points; if more are found (e.g. ~600), excess points are dropped. This can happen if the sync bit is lost temporarily)
- **Dropped scans**: compute side cannot keep up



## Hardware setup

- **Lidar**: RPLidar C1
- **Board**: Adafruit ItsyBitsy nRF52840 (Feather nRF52840 should also work)
- **UART connection**
  - Lidar TX → MCU RX (Pin 0)
  - Lidar RX → MCU TX (Pin 1)
  - GND → GND
  - Lidar needs 5V ("If the voltage is not enough, the measurement will not be accurate." ~SLAMTEC RPLidar Datasheet C1 v1.1 en.pdf)
- **Baudrate**: `460800` (fixed for RPLidar C1)



## Software setup

- PlatformIO
- Arduino framework
- FreeRTOS (comes with Adafruit nRF52 core)

The main configuration lives in:

`app/Config.h`

This includes:
- scan queue size
- max points per scan (until a sync bit is there again)
- task priorities
- UART baudrate



## Basic usage example

### Get Device info


```cpp
#include "drivers/LidarRxTask.h"

// Command only mode (without LidarScanQueue)
LidarRxTask lidarRx(Serial1, LIDAR_UART_BAUD);
lidarRx.begin();

rplidar_response_device_info_t info{};
u_result di = lidarRx.getDeviceInfo(info, 500);

Serial.print("DeviceInfo result: ");
Serial.println(di);

if (di == RESULT_OK) {
  Serial.print("Model: ");
  Serial.println(info.model);

  Serial.print("FW: ");
  Serial.println(info.firmware_version);

  Serial.print("HW: ");
  Serial.println(info.hardware_version);

  Serial.print("Serial: ");
  for (int i = 0; i < 16; i++) {
    if (info.serialnum[i] < 16) Serial.print("0");
    Serial.print(info.serialnum[i], HEX);
  }
  Serial.println();
}
```

### Start scanning with Lidar Scans Queue:
```cpp
#include "drivers/LidarRxTask.h"
#include "drivers/LidarScanQueue.h"

#include "app/LidarComputeScanTask.h"

// <Other Stuff>

LidarScanQueue scanQueue;
LidarComputeScanTask lidarCompute(scanQueue.rb());
LidarRxTask lidarRx(Serial1, LIDAR_UART_BAUD);

void setup() {
    // <Other Stuff like Serial.begin or so>

    lidarCompute.begin();
    lidarRx.setComputeHandle(lidarCompute.handle());
    lidarRx.begin();

    Serial.println(lidarRx.startScanNormal(false, 500)); // Should print a 0
}

void loop() {
    // <Other Stuff>
    // Gives us some nice states: 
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
```

### Processing scans
Scans are delivered to LidarComputeScanTask as complete 360° sweeps:
`lidarRx.setComputeHandle(lidarCompute.handle());`
In `LidarComputeScanTask` we can do with the scans whatever we like:
```cpp
void processScan(const LidarScan& scan) {
  Serial.print("Scan points: ");
  Serial.println(scan.count);

  for (uint16_t i = 0; i < scan.count; i++) {
    const LidarPoint& p = scan.pts[i];
    // p.angle_cdeg, p.dist_mm, p.quality
  }
}
```

### (Optional) Print 360° scans to serial & display it with Python:
Call in the `processScan` method in `LidarComputeScanTask.h` the `debugWriteScanBinary` method like this:
```cpp
  void processScan(const LidarScan& scan) {
    static uint32_t scan_idx = 0;
    scan_idx++;
    if ((scan_idx % 1) == 0) {
      //debugWriteScanBinary(scan);
    }
  }

  void debugWriteScanBinary(const LidarScan& scan) {
    if (!Serial) return;

    const char magic1[4] = {'S','C','A','N'};
    const char magic2[4] = {'E','N','D','!'};
    const uint8_t version = 1;
    const uint16_t count = scan.count;

    Serial.write((const uint8_t*)magic1, 4);
    Serial.write(&version, 1);
    Serial.write((const uint8_t*)&count, sizeof(count));
    Serial.write((const uint8_t*)&scan.t_start_us, sizeof(scan.t_start_us));
    Serial.write((const uint8_t*)&scan.t_end_us, sizeof(scan.t_end_us));

    // Points
    for (uint16_t i = 0; i < count; i++) {
      const LidarPoint& p = scan.pts[i];
      Serial.write((const uint8_t*)&p.angle_cdeg, sizeof(p.angle_cdeg));
      Serial.write((const uint8_t*)&p.dist_mm, sizeof(p.dist_mm));
      Serial.write((const uint8_t*)&p.quality, sizeof(p.quality));
      Serial.write((const uint8_t*)&p.flags, sizeof(p.flags));
    }

    Serial.write((const uint8_t*)magic2, 4);
  }
```

This optional helper allows streaming full 360° scans over USB serial and visualizing
them in real time using Python and matplotlib.

<details>

<summary>Corresponding python script for visualisation</summary>

```
pip install pyserial
pip install matplotlib
```

```python
import struct
import serial
import matplotlib.pyplot as plt

PORT = "/dev/tty.usbmodem1301"       # or "/dev/ttyACM0" or COM7 (Windows) or ...
BAUD = 1000000

MAGIC1 = b"SCAN"
MAGIC2 = b"END!"
VERSION = 1

def read_exact(ser, n):
    data = b""
    while len(data) < n:
        chunk = ser.read(n - len(data))
        if not chunk:
            continue
        data += chunk
    return data

def sync_to_magic(ser):
    buf = b""
    while True:
        buf += ser.read(1)
        if len(buf) > 4:
            buf = buf[-4:]
        if buf == MAGIC1:
            return

with serial.Serial(PORT, BAUD, timeout=1) as ser:
    plt.ion()
    fig, ax = plt.subplots()

    while True:
        sync_to_magic(ser)

        ver = read_exact(ser, 1)[0]
        if ver != VERSION:
            # skip unknown version
            continue

        count = struct.unpack("<H", read_exact(ser, 2))[0]
        t_start = struct.unpack("<I", read_exact(ser, 4))[0]
        t_end   = struct.unpack("<I", read_exact(ser, 4))[0]

        angles = []
        dists = []

        for _ in range(count):
            angle_cdeg = struct.unpack("<H", read_exact(ser, 2))[0]
            dist_mm    = struct.unpack("<H", read_exact(ser, 2))[0]
            quality    = read_exact(ser, 1)[0]
            flags      = read_exact(ser, 1)[0]

            # optional: quality filter
            if dist_mm > 0 and quality > 0:
                angles.append(angle_cdeg / 100.0)
                dists.append(dist_mm / 1000.0)

        end = read_exact(ser, 4)
        if end != MAGIC2:
            # framing error -> resync
            continue

        # polar -> xy plot
        import math
        xs, ys = [], []
        for a_deg, r_m in zip(angles, dists):
            a = -math.radians(a_deg)
            xs.append(r_m * math.cos(a))
            ys.append(r_m * math.sin(a))

        ax.clear()
        ax.set_xlim(-7, 7)
        ax.set_ylim(-7, 7)
        ax.scatter(xs, ys, s=5)
        ax.set_aspect('equal', 'box')
        ax.set_title(f"Scan: {count} pts  dt={(t_end - t_start)/1e6:.3f}s")
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        plt.pause(0.001)
```
</details>



# Troubleshooting
## USB Serial linker error (PlatformIO / nRF52840)

If you see linker errors related to Adafruit_USBD_CDC or Serial, add this to platformio.ini:

` lib_archive = no `

And include TinyUSB explicitly:

` #include <Adafruit_TinyUSB.h> `



# Scope & limitations

- Tested on RPLidar C1 only
- This repository is intended as a reference implementation, not a full SDK.



# Why this exists

There is currently no public reference for running an RPLidar C1 on Adafruit nRF52840 boards with a clean, RTOS-based structure.

This project aims to fill that gap and save others from rediscovering the same pitfalls.

SLAMTEC and RPLidar are trademarks of SLAMTEC.
This project is not affiliated with or endorsed by SLAMTEC.


# License
See LICENSE file.