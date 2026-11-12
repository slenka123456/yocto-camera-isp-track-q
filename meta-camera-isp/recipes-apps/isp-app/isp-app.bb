
SUMMARY = "Virtual Camera ISP Application"
DESCRIPTION = "Libcamera-based camera capture and ISP application"
LICENSE = "MIT"
LIC_FILES_CHKSUM = "file://LICENSE;md5=246dac80b8052623b86dbea452c99ee8"

SRC_URI = " \
    file://CMakeLists.txt \
    file://main.cpp \
    file://LICENSE \
"

S = "${WORKDIR}"

inherit cmake pkgconfig

DEPENDS += "libcamera libyuv"

RDEPENDS:${PN} += "libcamera libyuv"

DEPENDS += "libjpeg-turbo"

RDEPENDS:${PN} += "libjpeg-turbo"
