
SUMMARY = "libyuv - YUV scaling and conversion library"
HOMEPAGE = "https://chromium.googlesource.com/libyuv/libyuv/"
LICENSE = "BSD-3-Clause"
LIC_FILES_CHKSUM = "file://LICENSE;md5=464282cfb405b005b9637f11103a7325"

SRC_URI = "git://chromium.googlesource.com/libyuv/libyuv.git;protocol=https;branch=main"
SRCREV = "93b1b332cd60b56ab90aea14182755e379c28a80"

S = "${WORKDIR}/git"

DEPENDS += "libjpeg-turbo"

inherit cmake pkgconfig

EXTRA_OECMAKE += "-DBUILD_SHARED_LIBS=ON"

do_install:append() {
    install -d ${D}${libdir}/pkgconfig

    cat > ${D}${libdir}/pkgconfig/libyuv.pc << EOF
prefix=${prefix}
exec_prefix=${prefix}
libdir=${libdir}
includedir=${includedir}

Name: libyuv
Description: YUV scaling and conversion library
Version: 0.0.0
Libs: -L${libdir} -lyuv
Cflags: -I${includedir}
EOF
}

FILES_SOLIBSDEV = ""
FILES:${PN} += "${libdir}/libyuv.so"
FILES:${PN}-dev:remove = "${libdir}/libyuv.so"
FILES:${PN}-dev += "${libdir}/pkgconfig/libyuv.pc"

