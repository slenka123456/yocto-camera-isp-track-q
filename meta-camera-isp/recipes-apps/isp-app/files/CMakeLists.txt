cmake_minimum_required(VERSION 3.16)

project(isp-app LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBCAMERA REQUIRED IMPORTED_TARGET libcamera)
pkg_check_modules(LIBYUV REQUIRED IMPORTED_TARGET libyuv)

pkg_check_modules(LIBJPEG REQUIRED IMPORTED_TARGET libjpeg)

add_executable(isp-app main.cpp)

target_link_libraries(isp-app
    PRIVATE
    PkgConfig::LIBCAMERA
    PkgConfig::LIBYUV
    PkgConfig::LIBJPEG
)

install(TARGETS isp-app
    RUNTIME DESTINATION bin
)
