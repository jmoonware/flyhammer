# flyhammer
ESP32 temperature logger - killing a fly with a hammer

Uses a [Waveshare ESP32 s3 eth](https://www.waveshare.com/esp32-s3-eth.htm) eval board, powered by PoE, and reads a BME280 over I2C periodically. Communicates over WiFi using UDP packets. Also included is a Python client that can communicate with the ESP32 from a workstation.
