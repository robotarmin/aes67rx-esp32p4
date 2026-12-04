# A kód mesterséges intelligencia segítségével készült. Ezt az egyetemi szabályzatnak megfelelően itt jelölöm. [AI1]
# aes67rx - AES67 vevo ESP32-P4-re (ESP-IDF >= 6.0).
#   idf.py set-target esp32p4 && idf.py build flash monitor
cmake_minimum_required(VERSION 3.22)
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(aes67rx)
