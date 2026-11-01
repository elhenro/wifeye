cmake_minimum_required(VERSION 3.16)

# Target is selected by the build script: IDF_TARGET=esp32s2 (default) or any
# other ESP32 with SOC_WIFI_CSI_SUPPORT.
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(heartbeat)
