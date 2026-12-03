# SPDX-License-Identifier: GPL-2.0-only
#
# openvrx-wsdr: the Wi-Fi adapter bridge. A separate program, GPL-2.0-only,
# because it links wifi-sdr and devourer (both GPL-2.0-only), which cannot be
# combined into OpenVRX's GPL-3.0-or-later code. OpenVRX runs it as a child
# process and reads samples from its stdout (see README.md).
#
# Everything it needs is in this folder: libusb, devourer (only the
# RTL8822B/C/E parts) and wifi-sdr's receive core under third_party/, and the
# chip-side streamer programs pre-assembled under fw/ (fw/regen.sh rebuilds
# them from third_party/wifi-sdr/src/fw/*.S with MIPS binutils).
#
#   cmake -S host/wsdr -B host/wsdr/build && cmake --build host/wsdr/build -j 4
cmake_minimum_required(VERSION 3.21)
project(openvrx_wsdr C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
  message(FATAL_ERROR "openvrx-wsdr is built for Linux only for now (libusb's usbfs backend)")
endif()

set(TP ${CMAKE_CURRENT_SOURCE_DIR}/third_party)
set(LIBUSB_DIR ${TP}/libusb CACHE PATH "libusb source tree")
set(DEVOURER_DIR ${TP}/devourer CACHE PATH "devourer source tree")
set(WSDR_DIR ${TP}/wifi-sdr CACHE PATH "wifi-sdr source tree")
find_package(Threads REQUIRED)

# ---- libusb (LGPL-2.1-or-later), static, Linux usbfs + netlink hotplug ----
add_library(usb-1.0-static STATIC
  ${LIBUSB_DIR}/libusb/core.c ${LIBUSB_DIR}/libusb/descriptor.c ${LIBUSB_DIR}/libusb/hotplug.c
  ${LIBUSB_DIR}/libusb/io.c ${LIBUSB_DIR}/libusb/strerror.c ${LIBUSB_DIR}/libusb/sync.c
  ${LIBUSB_DIR}/libusb/os/linux_usbfs.c ${LIBUSB_DIR}/libusb/os/linux_netlink.c
  ${LIBUSB_DIR}/libusb/os/events_posix.c ${LIBUSB_DIR}/libusb/os/threads_posix.c)
target_include_directories(usb-1.0-static PRIVATE ${LIBUSB_DIR}/libusb/os)
target_include_directories(usb-1.0-static PUBLIC ${LIBUSB_DIR}/libusb)
target_compile_options(usb-1.0-static PRIVATE -w)
target_link_libraries(usb-1.0-static PUBLIC Threads::Threads)
# libusb includes "config.h": give it ours under that name.
file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/libusb-config)
configure_file(cmake/libusb-config.h ${CMAKE_CURRENT_BINARY_DIR}/libusb-config/config.h COPYONLY)
target_include_directories(usb-1.0-static PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/libusb-config)
# devourer includes <libusb-1.0/libusb.h>, the installed layout.
configure_file(${LIBUSB_DIR}/libusb/libusb.h ${CMAKE_CURRENT_BINARY_DIR}/libusb-include/libusb-1.0/libusb.h COPYONLY)
target_include_directories(usb-1.0-static PUBLIC ${CMAKE_CURRENT_BINARY_DIR}/libusb-include)

# ---- devourer (GPL-2.0-only): the generation-agnostic core, Jaguar2 with the
# 8822B (RTL8812BU) and Jaguar3 with the 8822C / 8822E (RTL8812CU / EU), as
# wifi-sdr builds it. Source lists follow devourer's own CMakeLists.txt.
include(cmake/devourer-sources.cmake)
add_library(devourer STATIC ${DEVOURER_SOURCES})
target_compile_features(devourer PUBLIC cxx_std_20)
target_compile_definitions(devourer PUBLIC
  DEVOURER_HAVE_JAGUAR2=1 DEVOURER_HAVE_JAGUAR2_8822B=1
  DEVOURER_HAVE_JAGUAR3=1 DEVOURER_HAVE_JAGUAR3_8822C=1 DEVOURER_HAVE_JAGUAR3_8822E=1)
target_include_directories(devourer PUBLIC
  ${DEVOURER_DIR}/hal ${DEVOURER_DIR}/hal/phydm/rtl8822b ${DEVOURER_DIR}/hal/phydm/rtl8822c
  ${DEVOURER_DIR}/hal/phydm/rtl8822e ${DEVOURER_DIR}/src)
target_compile_options(devourer PRIVATE -w)
target_link_libraries(devourer PUBLIC usb-1.0-static)

# ---- wifi-sdr's receive core (GPL-2.0-only) ----
add_library(wsdrcore STATIC
  ${WSDR_DIR}/src/rtlreg.cpp ${WSDR_DIR}/src/session.cpp ${WSDR_DIR}/src/la88xx.cpp
  ${WSDR_DIR}/src/cpu88xx.cpp ${WSDR_DIR}/src/c2h88xx.cpp ${WSDR_DIR}/src/stream88xx.cpp
  ${WSDR_DIR}/src/cpu8822c.cpp ${WSDR_DIR}/src/stream_cu.cpp ${WSDR_DIR}/src/receiver.cpp
  ${WSDR_DIR}/src/usbmode.cpp)
# fw/: the pre-assembled streamer programs (stream8822b.h, stream8822c.h).
target_include_directories(wsdrcore PUBLIC ${WSDR_DIR}/src ${DEVOURER_DIR}/examples/common
                           ${CMAKE_CURRENT_SOURCE_DIR}/fw)
target_link_libraries(wsdrcore PUBLIC devourer Threads::Threads)

# ---- the bridge ----
add_executable(openvrx-wsdr src/openvrx_wsdr.cpp)
target_link_libraries(openvrx-wsdr PRIVATE wsdrcore)
target_compile_options(openvrx-wsdr PRIVATE -Wall -Wextra)
