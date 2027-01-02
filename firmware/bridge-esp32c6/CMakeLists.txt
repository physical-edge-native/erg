# erg bridge between the PC (USB) and the legs' radio (ESP-NOW), Issue #244. Build with ESP-IDF 5.5:
#   idf.py set-target esp32c6 && idf.py build flash
cmake_minimum_required(VERSION 3.16)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(erg_bridge)
