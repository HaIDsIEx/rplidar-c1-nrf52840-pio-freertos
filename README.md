# rplidar-c1-nrf52840-pio-freertos
Reference implementation for running an RPLidar C1 on Adafruit nRF52840 boards using Arduino + FreeRTOS (PlatformIO). Parses UART data, builds full 360° scans using the sync bit, buffers scans safely and exposes drop statistics. Focus on clean structure.
