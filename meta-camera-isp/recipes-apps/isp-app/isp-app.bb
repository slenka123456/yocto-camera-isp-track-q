
SUMMARY = "Virtual Camera ISP Application"
DESCRIPTION = "Libcamera-based camera capture and ISP application"

LICENSE = "MIT"
LIC_FILES_CHKSUM = "file://LICENSE;md5=246dac80b8052623b86dbea452c99ee8"

SRC_URI = " \
    file://CMakeLists.txt \
    file://main.cpp \
    file://LICENSE \
    file://isp-app.service \
"

S = "${WORKDIR}"

inherit cmake pkgconfig systemd

DEPENDS += " \
    libcamera \
    libyuv \
    libjpeg-turbo \
    gstreamer1.0 \
    gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good \
    gstreamer1.0-rtsp-server \
    libpng \
"

RDEPENDS:${PN} += " \
    libcamera \
    libyuv \
    libjpeg-turbo \
    gstreamer1.0 \
    gstreamer1.0-plugins-base \
    gstreamer1.0-plugins-good \
    gstreamer1.0-rtsp-server \
    libpng \
"

SYSTEMD_SERVICE:${PN} = "isp-app.service"
SYSTEMD_AUTO_ENABLE:${PN} = "enable"

do_install:append() {
    install -d ${D}${systemd_system_unitdir}
    install -m 0644 ${WORKDIR}/isp-app.service \
        ${D}${systemd_system_unitdir}/isp-app.service
}

FILES:${PN} += "${systemd_system_unitdir}/isp-app.service"

