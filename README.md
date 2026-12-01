# Camera ISP Channel on Yocto — Track Q

**Public repository:** https://github.com/slenka123456/yocto-camera-isp-track-q

Track Q implementation of the Camera ISP assignment. The project builds a Yocto image for `qemuarm64`, boots it in QEMU, captures frames through libcamera's virtual pipeline, applies a software ISP, and exposes an MJPEG stream over RTSP.

## 1. Implementation summary

- **Yocto release:** Scarthgap (5.0 LTS)
- **Build orchestration:** KAS (configuration format version 14)
- **Target machine:** `qemuarm64`
- **Distribution:** `isp-qemu`
- **Image target:** `isp-image`
- **Camera source:** libcamera 0.4.0 virtual pipeline
- **Application:** C++17, CMake, libcamera C++ API
- **Output:** GStreamer RTSP server carrying MJPEG (I420 input to `jpegenc`, quality 80)
- **Init system:** systemd
- **Development host used:** Ubuntu Server 24.04 ARM64 virtual machine on an Apple M4 Mac

The capture path now separates libcamera request completion from frame ingestion and ISP processing. The QEMU virtual camera provides NV12 frames rather than a physical sensor's RAW Bayer stream. The application converts the virtual input and creates a synthetic RGGB Bayer mosaic so that the software ISP stages can be exercised. This is a software test path, not a simulation of a physical sensor's analogue or optical behaviour.

## 2. Repository contents

The public repository contains the project-specific source and configuration:

```text
yocto-camera-isp-track-q/
├── .gitignore
├── kas/
│   └── isp-qemu.yml
├── meta-camera-isp/
│   ├── conf/
│   │   ├── distro/isp-qemu.conf
│   │   └── layer.conf
│   ├── recipes-apps/isp-app/
│   │   ├── isp-app.bb
│   │   └── files/
│   │       ├── main.cpp
│   │       ├── CMakeLists.txt
│   │       ├── isp-app.service
│   │       ├── LICENSE
│   │       └── callback_fix.patch
│   ├── recipes-core/images/isp-image.bb
│   ├── recipes-kernel/linux/
│   │   ├── linux-yocto_%.bbappend
│   │   └── files/dma-buf-heaps.cfg
│   ├── recipes-multimedia/libcamera/
│   │   ├── libcamera_0.4.0.bbappend
│   │   └── files/
│   │       ├── libcamera-virtual-nv12-metadata.patch
│   │       └── virtual.cpp.original
│   └── recipes-multimedia/libyuv/libyuv_git.bb
├── evidence/
├── run-qemu.sh
└── README.md / REPORT.md
```

The repository includes the application callback fix (`callback_fix.patch`) and the libcamera virtual-pipeline metadata patch (`libcamera-virtual-nv12-metadata.patch`), along with the recipes that integrate them.

The external upstream layers `poky` and `meta-openembedded`, and generated Yocto build output, are intentionally not vendored in this repository. KAS obtains the external layers using the URLs and branches declared in `kas/isp-qemu.yml`.

## 3. Prerequisites

The build was developed in an Ubuntu 24.04 ARM64 VM. A fresh build host needs the standard Yocto build tools and libraries, Git, Python 3, and KAS. Install the host packages required by the Yocto Scarthgap documentation for the host distribution, then install KAS using the method documented by the KAS project.

The exact host package list can vary by Ubuntu release and architecture. This project was built in Ubuntu Server 24.04 ARM64.

## 4. Clone and build

```bash
git clone https://github.com/slenka123456/yocto-camera-isp-track-q.git
cd yocto-camera-isp-track-q

kas build kas/isp-qemu.yml
```

The checked-in KAS configuration specifies:

- `qemuarm64` machine
- `isp-qemu` distribution
- `isp-image` target
- Poky repository: `https://git.yoctoproject.org/poky`, branch `scarthgap`
- meta-openembedded repository: `https://git.openembedded.org/meta-openembedded`, branch `scarthgap`
- Layers: `meta`, `meta-poky`, `meta-oe`, `meta-python`, and `meta-multimedia`
- Local project layer: `meta-camera-isp`

**Dependency revision note:** The current KAS file selects the `scarthgap` branches; it does not contain fixed commit hashes or a KAS lockfile. Therefore, the exact upstream commits fetched on a future date may differ from those used for the original build. The project-specific source and patches are tracked, but this is not yet a bit-for-bit locked build.

The build output is generated under the KAS build directory. The expected deployment directory is:

```text
build/tmp/deploy/images/qemuarm64/
```

The root filesystem image is expected to be named similar to:

```text
isp-image-qemuarm64.rootfs.ext4
```

Use the actual filename present in the deploy directory.

## 5. Run in QEMU

Make the launcher executable once:

```bash
chmod +x run-qemu.sh
```

Start QEMU:

```bash
./run-qemu.sh
```

The launcher uses the built `qemuarm64` kernel and root filesystem. Inspect `run-qemu.sh` for the exact QEMU arguments and port forwarding configured in this checkout.

Connect from the Ubuntu build host in another terminal:

```bash
ssh -p 2222 root@localhost
```

If SSH reports that the host key changed after rebuilding the image, remove only the old forwarded-port entry and reconnect:

```bash
ssh-keygen -f ~/.ssh/known_hosts -R '[localhost]:2222'
ssh -p 2222 root@localhost
```

The development image uses `debug-tweaks` for convenient root access. This is a development convenience and must be replaced with an appropriate authentication policy for a production image.

## 6. Service and application

The image packages `isp-app` and enables `isp-app.service` for startup.

Inside the QEMU guest:

```bash
systemctl status isp-app.service --no-pager
systemctl is-enabled isp-app.service
journalctl -u isp-app.service -b --no-pager
```

Stop or restart the service when required:

```bash
systemctl stop isp-app.service
systemctl start isp-app.service
```

The systemd service launches the application in continuous mode. The application source defines its other command-line modes.

## 7. RTSP stream and snapshots

The RTSP endpoint used in the test environment was:

```text
rtsp://192.168.64.2:8554/isp
```

The exact guest address depends on the QEMU networking configuration. The launcher and the evidence folder contain the configuration and captured validation evidence used for this submission.

Example host-side stream inspection:

```bash
ffprobe -rtsp_transport tcp \
  -select_streams v:0 \
  -show_entries stream=codec_name,width,height,r_frame_rate,pix_fmt,color_range,color_space,color_transfer,color_primaries \
  -of default=noprint_wrappers=1 \
  rtsp://192.168.64.2:8554/isp
```

The tested stream was MJPEG at 1920×1080 and advertised 30 fps. The current RTSP pipeline uses four-thread `videoconvert`, full-range I420 caps, `jpegenc quality=80`, and RTP/JPEG packetisation. FFprobe reported `yuvj420p`, `color_range=pc`, and `color_space=bt470bg`; transfer characteristics and colour primaries were reported as unknown.

The application supports a `SIGUSR1` snapshot trigger. In the tested implementation it writes JPEG and PNG snapshots under `/tmp` in the guest. For example:

```bash
kill -USR1 "$(pidof isp-app)"
ls -lh /tmp/isp-snapshot.jpg /tmp/isp-snapshot.png
```

The checked-in evidence includes a processed JPEG snapshot.

## 8. Capture ingestion and frame ownership

The capture callback is intentionally lightweight: it records the completion timestamp, queues the completed `Request`, updates callback/queue diagnostics, and signals the ingestion thread. It does not perform image conversion or ISP work.

A dedicated ingestion thread owns completed Requests and camera DMA-BUF access. For each completed frame it:

1. dequeues the completion event and records callback-to-ingestion queue wait;
2. acquires a slot from a preallocated application RGB frame pool;
3. begins DMA-BUF CPU read access and validates NV12 plane metadata/size;
4. converts NV12 to packed RGB24 using libyuv;
5. ends DMA-BUF CPU access;
6. promptly reuses and requeues the libcamera Request;
7. publishes the RGB frame to the bounded application queue.

The RGB pool contains four preallocated frame slots and the ready queue capacity is two. When pressure requires a slot, the queue discards the oldest not-yet-processed frame, favouring current live-view frames over stale backlog. The ISP processing loop consumes published RGB frames separately. This is a bounded-copy pipeline, not an end-to-end zero-copy claim: NV12-to-RGB conversion and subsequent ISP/output operations necessarily move or transform pixels.

Persistent DMA-BUF mappings are established for the allocated camera buffers and reused across frames; CPU access is bracketed by `DMA_BUF_IOCTL_SYNC` START/END. The Request is requeued after the application-owned RGB copy, so the camera buffer is not held throughout ISP processing or RTSP encoding.

## 9. Software ISP stages

The application implements the following software stages:

1. **Black-level correction (BLC):** subtracts a configured black offset and clamps values.
2. **Gray-world auto white balance:** estimates channel balance and applies bounded gains.
3. **Bilinear demosaic:** interpolates the synthetic RGGB Bayer mosaic into RGB.
4. **Colour correction matrix (CCM):** applies a 3×3 near-identity colour transform.
5. **Gamma:** applies a lookup-table transfer function.

The virtual source does not supply RAW Bayer. The Bayer mosaic is generated in software from the virtual image data. This limitation is central to interpreting the results.

## 10. Camera controls

The application queries the camera's `ControlInfoMap` and applies controls only when advertised by the selected virtual camera. In the tested virtual pipeline, `FrameDurationLimits` was available and configured when supported. The virtual camera exposed a limited control set; physical-sensor controls such as exposure, analogue gain, brightness, contrast and AE/AWB controls were not available in the tested control map.

Refer to the application logs and source for the exact control handling.

## 11. Validation evidence

The repository's `evidence/` directory contains the available build, boot, camera, ISP, RTSP and stability evidence, including screenshots and text outputs.

### Current ingestion-separated performance run

A 180.335-second QEMU run with the bounded ingestion queue and the final RTSP pipeline (`videoconvert n-threads=4`, I420, `jpegenc quality=80`) recorded:

| Metric | Result |
|---|---:|
| Runtime | 180.335 s |
| ISP-processed frames | 1,260 |
| ISP processing throughput | 6.987 FPS |
| Frames accepted by appsrc | 1,249 |
| appsrc accepted throughput | 6.926 FPS |
| GStreamer queue output | 1,189 frames |
| Observed queue output throughput | 6.593 FPS |
| NV12 → RGB average | 104.08 ms |
| `videoconvert` sink-to-src average | 55.05 ms |
| `jpegenc` sink-to-src average | 91.22 ms |
| JPEG p95 sink-to-src | 152.94 ms |
| Capture-completion-to-output average | 393.38 ms |
| Capture-completion-to-output p95 | 514.12 ms |
| Application stale-frame drops | 83 |
| appsrc allocation/copy/push failures | 0 / 0 / 0 |

The app queue remained bounded at depth two (four total RGB pool slots). The observed output rate is measured throughput; it is not the stream's advertised 30 fps. QEMU scheduling makes timing host/environment dependent.

The earlier pre-ingestion-separation 10-minute stability result is retained below as historical evidence and is not directly comparable to this current performance run.

### Historical pre-ingestion-separation stability result



| Metric | Recorded result |
|---|---:|
| Runtime | 600.615 seconds |
| Frames processed | 890 |
| Application average throughput | 1.48181 FPS |
| Observed VmSize | approximately 875212 kB |
| Observed VmRSS / VmHWM | approximately 51140 kB |

The application throughput is measured processing throughput. It is not the stream's advertised 30 fps. Memory was observed to remain stable during the sampling period; this is an observation, not a formal proof that no memory leak exists.

The RTSP receiver was separately observed at approximately 2.75 decoded FPS during a 30.18-second receiver test. This is a separate measurement from the application throughput above.

For the userspace V4L2 restriction, the application source was checked for V4L2 userspace headers/ioctls and `v4l2-ctl` references. Review the evidence file `evidence/07-compliance/v4l2-check.txt`.

## 12. Known limitations

- QEMU virtual-camera timings are not representative of Raspberry Pi hardware.
- The virtual source provides NV12, not sensor RAW Bayer. The application creates a synthetic Bayer mosaic for the software ISP stages.
- The virtual camera exposes a limited control set; unsupported controls cannot be exercised through this source.
- The stream advertises 30 fps, but measured application throughput under QEMU is substantially lower. The measured result is reported rather than claiming real-time 30 fps.
- FFprobe did not report transfer characteristics or colour primaries for the tested stream.
- This Track Q implementation does not validate Raspberry Pi CSI, sensor tuning/IPA, hardware ISP or hardware encoder behaviour.
- The KAS configuration uses Scarthgap branch names rather than immutable commit pins; future upstream branch movement can affect a fresh build.

## 13. Reproduction and submission notes

- **Public repository:** https://github.com/slenka123456/yocto-camera-isp-track-q
- **KAS configuration:** `kas/isp-qemu.yml`
- **Build command:** `kas build kas/isp-qemu.yml`
- **Machine:** `qemuarm64`
- **Distro:** `isp-qemu`
- **Image target:** `isp-image`
- **QEMU launcher:** `run-qemu.sh`
- **Demo recording:** shared separately with the hiring team; it is not stored in this Git repository because of its size.

For a checksum of a locally built image:

```bash
sha256sum build/tmp/deploy/images/qemuarm64/isp-image-qemuarm64.rootfs.ext4
```

## 14. Further work

- Pin external layer commits with a KAS lockfile to make future builds more deterministic.
- Profile and optimise the software ISP stages, including NEON or multithreading, and report measured before/after results.
- Improve colourimetry propagation and validate decoded colour output with test charts.
- Extend automated stress testing with per-stage timing, CPU usage, RSS/HWM and frame/request accounting.
- Build the same layer for a Raspberry Pi target as the optional Track Q bonus, if time and hardware permit.
