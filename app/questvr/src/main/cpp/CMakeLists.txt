cmake_minimum_required(VERSION 3.18)
project(questvr CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(questvr SHARED
    questvr.cpp
    oxr_loader.cpp)

target_include_directories(questvr PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../xr/include)

# libandroid: AHardwareBuffer/android_dlopen_ext; EGL/GLESv3: the eye renderer.
target_link_libraries(questvr log android EGL GLESv3)
