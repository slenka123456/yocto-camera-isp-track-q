cmake_minimum_required(VERSION 3.16)

project(isp-app LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBCAMERA REQUIRED IMPORTED_TARGET libcamera)
pkg_check_modules(LIBYUV REQUIRED IMPORTED_TARGET libyuv)

pkg_check_modules(LIBJPEG REQUIRED IMPORTED_TARGET libjpeg)

pkg_check_modules(GSTREAMER REQUIRED IMPORTED_TARGET
    gstreamer-1.0
    gstreamer-app-1.0
    gstreamer-rtsp-server-1.0
)

pkg_check_modules(LIBPNG REQUIRED IMPORTED_TARGET libpng)

add_executable(isp-app main.cpp)

target_link_libraries(isp-app
    PRIVATE
    PkgConfig::LIBCAMERA
    PkgConfig::LIBYUV
    PkgConfig::LIBJPEG
    PkgConfig::GSTREAMER
    PkgConfig::LIBPNG
)

install(TARGETS isp-app
    RUNTIME DESTINATION bin
)
