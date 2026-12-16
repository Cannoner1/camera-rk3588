cmake_minimum_required(VERSION 3.13)
project(rknn_rtsp_camera VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)

# ── RKNN (librknn_api, 需自行放入 3rdparty/librknn_api/aarch64/) ──
set(RKNN_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/librknn_api/include"
    CACHE PATH "RKNN API include directory")
set(RKNN_LIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/librknn_api/aarch64"
    CACHE PATH "RKNN API library directory")

if(NOT EXISTS "${RKNN_INCLUDE_DIR}/rknn_api.h")
    message(FATAL_ERROR "rknn_api.h not found in ${RKNN_INCLUDE_DIR}")
endif()

# ── Rockchip MPP (H.264 硬件编码) ────────────────────────
# 【移植时额外修改】原版本工程用 pkg-config 查找 gstreamer-1.0 /
# gstreamer-app-1.0 / gstreamer-rtsp-server-1.0 三个模块;
# 改成手写 RTSP + MPP 硬编后不再需要 GStreamer, 只需要 MPP 的
# 头文件 <rockchip/rk_mpi.h> (mpp_buffer.h / mpp_frame.h / mpp_packet.h)
# 和动态库 librockchip_mpp.so。
# 如果 MPP 没装在 toolchain 默认搜索路径, 可以手动指定:
#   cmake -DMPP_INCLUDE_DIR=/path/to/mpp/include -DMPP_LIBRARY=/path/to/librockchip_mpp.so ..
find_path(MPP_INCLUDE_DIR rockchip/rk_mpi.h
    HINTS
        ${CMAKE_SYSROOT}/usr/include
        /usr/include
        ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/mpp/include
)
find_library(MPP_LIBRARY rockchip_mpp
    HINTS
        ${CMAKE_SYSROOT}/usr/lib
        ${CMAKE_SYSROOT}/usr/lib64
        ${CMAKE_SYSROOT}/usr/lib/aarch64-linux-gnu
        /usr/lib
        /usr/lib64
        /usr/lib/aarch64-linux-gnu
        ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty/mpp/lib
)
if(NOT MPP_INCLUDE_DIR OR NOT MPP_LIBRARY)
    message(FATAL_ERROR
        "Rockchip MPP not found. Install rockchip-mpp dev files into the "
        "aarch64 sysroot, or pass -DMPP_INCLUDE_DIR=<dir with rockchip/rk_mpi.h> "
        "-DMPP_LIBRARY=<path to librockchip_mpp.so>")
endif()

add_executable(rknn_rtsp_camera
    src/main.cpp
    src/pipeline/pipeline.cpp
    src/camera/v4l2_camera.cpp
    src/image/image_ops.cpp
    src/inference/rknn_engine.cpp
    src/inference/yolov5_postprocess.cpp
    src/encoder/mpp_encoder.cpp
    src/rtsp/rtsp_server.cpp
    src/rtsp/rtp_packetizer.cpp
)

target_include_directories(rknn_rtsp_camera PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${RKNN_INCLUDE_DIR}
    ${MPP_INCLUDE_DIR}
)

target_link_directories(rknn_rtsp_camera PRIVATE
    ${RKNN_LIB_DIR}
)

target_link_libraries(rknn_rtsp_camera PRIVATE
    Threads::Threads
    rknn_api
    ${MPP_LIBRARY}
)

target_compile_options(rknn_rtsp_camera PRIVATE -Wall -Wextra -O2)

install(TARGETS rknn_rtsp_camera RUNTIME DESTINATION bin)
