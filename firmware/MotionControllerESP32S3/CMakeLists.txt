# Open Micro Stage firmware - ESP32-S3 port (ESP-IDF >= 6.1)
cmake_minimum_required(VERSION 3.22)

set(IDF_TARGET esp32s3)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(MotionControllerESP32S3)
