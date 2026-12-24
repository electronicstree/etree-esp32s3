# etree-esp32s3 - build with Visual Studio: File -> Open -> Folder, pick this folder,
# choose the "x64-Release" configuration, Build -> Build All.
cmake_minimum_required(VERSION 3.20)
project(etree-esp32s3 CXX RC)

if(NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
  message(FATAL_ERROR "etree-esp32s3 must be built as 64-bit (x64): libqemu-xtensa.dll is 64-bit")
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(etree-esp32s3 main.cpp lcdcam.inc ulp.inc bt.cpp bt.h btlink.h nowlink.cpp nowlink.h wpa.cpp wpa.h esp32link.h qemu_s3_api.h etree-esp32s3.rc)
target_compile_definitions(etree-esp32s3 PRIVATE _CRT_SECURE_NO_WARNINGS)
# static C runtime: users don't need the VC++ redistributable
set_property(TARGET etree-esp32s3 PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
