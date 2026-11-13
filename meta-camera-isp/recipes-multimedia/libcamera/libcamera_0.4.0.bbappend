FILESEXTRAPATHS:prepend := "${THISDIR}/files:"

LIBCAMERA_PIPELINES = "virtual"

DEPENDS += "libyuv libjpeg-turbo"

SRC_URI += "file://libcamera-virtual-nv12-metadata.patch"

do_install:append() {
    install -d ${D}${datadir}/libcamera/pipeline/virtual

    install -m 0644 \
        ${S}/src/libcamera/pipeline/virtual/data/virtual.yaml \
        ${D}${datadir}/libcamera/pipeline/virtual/virtual.yaml
}

FILES:${PN} += "${datadir}/libcamera/pipeline/virtual/virtual.yaml"
