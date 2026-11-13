SUMMARY = "Camera ISP QEMU Image"
LICENSE = "MIT"

require recipes-core/images/core-image-minimal.bb

IMAGE_FEATURES += "debug-tweaks"

IMAGE_INSTALL:append = " \
    isp-app \
    libcamera \
    libyuv \
    libjpeg-turbo \
    openssh \
    systemd \
"
