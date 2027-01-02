# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(pilot_test)
set(pilot ${CMAKE_CURRENT_SOURCE_DIR}/../../lib/ac_charge)
target_include_directories(app PRIVATE ${pilot} ../../include)
target_sources(app PRIVATE main.c ${pilot}/cp_decode.c ${pilot}/charge_state.c)
target_include_directories(app PRIVATE ../../app/src)
target_sources(app PRIVATE watchdog.c ../../app/src/pilot_watchdog.c)
