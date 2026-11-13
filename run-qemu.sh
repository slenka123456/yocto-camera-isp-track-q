#!/bin/bash
set -e

DEPLOY_DIR="$HOME/yocto-camera/build/tmp/deploy/images/qemuarm64"

qemu-system-aarch64 \
    -machine virt \
    -cpu cortex-a57 \
    -smp 4 \
    -m 2048 \
    -kernel "$DEPLOY_DIR/Image" \
    -drive file="$DEPLOY_DIR/isp-image-qemuarm64.rootfs.ext4",if=none,format=raw,id=hd0 \
    -device virtio-blk-device,drive=hd0 \
    -append "root=/dev/vda rw console=ttyAMA0,115200 console=hvc0 swiotlb=0 ip=dhcp" \
    -netdev user,id=net0,hostfwd=tcp::2222-:22,hostfwd=tcp::8554-:8554 \
    -device virtio-net-device,netdev=net0 \
    -device virtio-gpu-pci \
    -nographic
