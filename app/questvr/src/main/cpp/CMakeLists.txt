cmake_minimum_required(VERSION 3.18)
project(questvr CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(questvr SHARED
    questvr.cpp
    oxr_loader.cpp
    # dma-buf -> AHardwareBuffer (shared with the wayland bridge): the game's GPU frames
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../services/waylandbridge/awl_ahb.cpp)

target_include_directories(questvr PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../xr/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../services/waylandbridge
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../include)

# libandroid: AHardwareBuffer/android_dlopen_ext; EGL/GLESv3: the eye renderer.
target_link_libraries(questvr log android nativewindow EGL GLESv3)
