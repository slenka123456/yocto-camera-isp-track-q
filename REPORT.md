# Camera ISP Channel on Yocto — Track Q Technical Report

**Public source repository:** https://github.com/slenka123456/yocto-camera-isp-track-q

## 1. Track selection and objective

**Selected track:** Track Q (QEMU).

The implementation targets `qemuarm64` and uses libcamera's virtual camera pipeline. Track Q was selected because the development environment did not include a Raspberry Pi CSI camera. The QEMU virtual pipeline allows the Yocto image, libcamera application, software ISP stages, service integration and streaming path to be exercised without physical camera hardware.

The objective was to build a Yocto image that boots in QEMU, captures frames through libcamera's C++ API, processes frames through a software ISP, and exposes the processed output through an MJPEG RTSP stream.

## 2. Build configuration and repository contents

The public repository contains the project-specific implementation:

- `kas/isp-qemu.yml` — KAS build configuration.
- `meta-camera-isp/conf/` — custom distro and layer configuration.
- `meta-camera-isp/recipes-apps/isp-app/` — application recipe, C++ source, CMake configuration, systemd service and callback fix patch.
- `meta-camera-isp/recipes-core/images/isp-image.bb` — image recipe.
- `meta-camera-isp/recipes-kernel/linux/` — DMA-BUF heap kernel configuration.
- `meta-camera-isp/recipes-multimedia/libcamera/` — libcamera 0.4.0 append and virtual-pipeline metadata patch.
- `meta-camera-isp/recipes-multimedia/libyuv/` — libyuv recipe.
- `run-qemu.sh` — QEMU launcher.
- `evidence/` — captured screenshots and text evidence.

The application callback fix is tracked at:

```text
meta-camera-isp/recipes-apps/isp-app/files/callback_fix.patch
```

The libcamera virtual-pipeline metadata patch is tracked at:

```text
meta-camera-isp/recipes-multimedia/libcamera/files/libcamera-virtual-nv12-metadata.patch
```

The corresponding libcamera append is:

```text
meta-camera-isp/recipes-multimedia/libcamera/libcamera_0.4.0.bbappend
```

The kernel DMA-BUF configuration is tracked at:

```text
meta-camera-isp/recipes-kernel/linux/files/dma-buf-heaps.cfg
```

The external upstream layers `poky` and `meta-openembedded` are not vendored in the repository. They are fetched by KAS from the URLs and branches declared in `kas/isp-qemu.yml`.

### 2.1 KAS configuration

The checked-in KAS configuration selects:

- Machine: `qemuarm64`
- Distribution: `isp-qemu`
- Target: `isp-image`
- Poky: `https://git.yoctoproject.org/poky`, branch `scarthgap`
- meta-openembedded: `https://git.openembedded.org/meta-openembedded`, branch `scarthgap`
- Layers: `meta`, `meta-poky`, `meta-oe`, `meta-python`, `meta-multimedia`
- Local layer: `meta-camera-isp`

**Revision reproducibility qualification:** the current KAS configuration specifies branch names, not immutable commit hashes. It therefore fetches the current head of the Scarthgap branches when no existing checkout/lock state constrains the revisions. The repository contains the project-specific source and integration, but does not currently guarantee that a future build will use byte-for-byte identical upstream layer revisions to the original development build.

## 3. System architecture

```mermaid
flowchart TD
    A["QEMU ARM64"] --> B["Yocto Scarthgap image"]
    B --> C["systemd: isp-app.service"]
    C --> D["libcamera C++ application"]
    D --> E["libcamera virtual camera"]
    E --> F["NV12 frame buffers"]
    F --> G["DMA-BUF FD / mapping / frame access"]
    G --> H["NV12 to RGB conversion"]
    H --> I["Synthetic RGGB Bayer mosaic"]
    I --> J["Black-level correction"]
    J --> K["Gray-world AWB"]
    K --> L["Bilinear demosaic"]
    L --> M["3x3 CCM"]
    M --> N["Gamma LUT"]
    N --> O["Processed RGB frame"]
    O --> P["GStreamer appsrc"]
    P --> Q["Format conversion and JPEG encoding"]
    Q --> R["RTP/JPEG payloader"]
    R --> S["RTSP stream"]
    O --> T["PNG / JPEG snapshot"]
```

The virtual camera supplies NV12 test-pattern frames, not a physical sensor's RAW Bayer data. The application converts the virtual input to RGB and constructs a synthetic RGGB Bayer mosaic before running the Bayer-oriented software ISP stages.

This approach exercises the software processing sequence, but does not reproduce sensor readout, analogue gain, sensor noise, optical effects or physical RAW characteristics.

## 4. libcamera application design

The application uses libcamera's C++ API to:

- create a `CameraManager`;
- enumerate available cameras and select the configured virtual camera;
- acquire and configure the camera;
- configure a Viewfinder stream at 1920×1080 using NV12;
- allocate and map frame buffers;
- create capture requests and queue them;
- process completed requests and recycle requests for subsequent frames;
- stop the camera and release resources during shutdown.

The application does not use V4L2 userspace APIs. Kernel and libcamera internals may use V4L2 interfaces as part of their implementation; the userspace restriction applies to the application code.

### 4.1 Buffer handling and copies

The application accesses libcamera frame buffers through DMA-BUF-backed file descriptors and memory mapping where supported in the QEMU environment. DMA-BUF mapping is not, by itself, proof of an end-to-end zero-copy pipeline.

The processing path performs data transformations and writes into output buffers, including:

- NV12-to-RGB conversion;
- construction of the synthetic Bayer mosaic;
- ISP output generation;
- transfer of RGB frames into the GStreamer appsrc path;
- encoder-side conversion to the JPEG-compatible format.

The implementation should therefore not be described as end-to-end zero-copy. DMA-BUF is used for buffer sharing/access where supported, while image processing and format conversion require data movement.

## 5. Software ISP

The software ISP is implemented in the application and consists of the following stages.

### 5.1 Black-level correction

A configured black offset is subtracted from input samples, with values constrained to the valid sample range. This models a simplified black-level correction stage.

### 5.2 Gray-world auto white balance

The application estimates channel averages and calculates bounded gains to bring average colour channels toward a neutral balance. This is a gray-world approximation, not a sensor-specific AWB algorithm.

### 5.3 Bilinear demosaic

The application treats the generated input as an RGGB Bayer mosaic and interpolates missing colour components using bilinear neighbourhood interpolation to produce RGB pixels.

### 5.4 Colour correction matrix

A 3×3 near-identity colour correction matrix is applied to RGB values. The matrix is a demonstration transform, not a camera-calibrated CCM.

### 5.5 Gamma

A lookup table applies the configured gamma transfer function to the corrected RGB output.

### 5.6 ISP self-tests

The application contains self-tests for demosaic, AWB, CCM and gamma. The submission evidence includes the captured self-test output from the project run.

## 6. Camera controls

The application queries and reports the camera's `ControlInfoMap`. It applies a control only when the selected virtual camera advertises that control.

The tested virtual pipeline exposed a restricted set of controls. `FrameDurationLimits` was available and configured when supported. Physical-camera controls such as exposure time, analogue gain, brightness, contrast and AE/AWB modes were not exposed by the tested virtual camera control map.

This is a limitation of the virtual source, not evidence that those controls were implemented by the virtual camera.

## 7. Encoded output and snapshots

The application publishes processed RGB frames to a GStreamer pipeline. The pipeline converts frames to an encoder-compatible format, encodes them as JPEG, packetises them as RTP/JPEG and serves them through a GStreamer RTSP server.

The tested endpoint was:

```text
rtsp://192.168.64.2:8554/isp
```

The stream was received and played on the host. FFprobe reported:

- MJPEG Baseline;
- 1920×1080;
- advertised frame rate of 30 fps;
- `yuvj420p`;
- `color_range=pc` (full range);
- `color_space=bt470bg`;
- transfer characteristics and primaries reported as unknown.

The advertised stream frame rate is not the measured application processing throughput.

The application supports a snapshot trigger using `SIGUSR1` and writes PNG and JPEG snapshots. PNG creation was tested successfully; the repository includes a processed JPEG evidence image.

## 8. systemd integration

The application is packaged in the Yocto image with a systemd service unit. The service is enabled for startup and invokes the application in continuous mode.

The captured evidence includes service status and boot/runtime validation. The service can be inspected in the guest with:

```bash
systemctl is-enabled isp-app.service
systemctl status isp-app.service --no-pager
journalctl -u isp-app.service -b --no-pager
```

## 9. Validation and measured results

The repository's `evidence/` directory contains the available build, boot, camera, ISP, RTSP and stability screenshots and text outputs.

### 9.1 Ten-minute stability run

The completed finite run recorded:

| Metric | Result |
|---|---:|
| Runtime | 600.615 seconds |
| Frames processed | 890 |
| Application average throughput | 1.48181 FPS |

The measured application throughput is lower than the configured/advertised 30 fps stream rate. The QEMU result is not representative of physical Raspberry Pi performance.

### 9.2 Memory observations

The recorded memory observations were:

| Metric | Approximate observed value |
|---|---:|
| VmSize | 875212 kB |
| VmRSS | 51140 kB |
| VmHWM | 51140 kB |

Memory remained stable during the sampled observation period. This is an observed result, not a formal proof of the absence of memory leaks.

### 9.3 Separate RTSP receiver observation

A separate RTSP receiver test observed approximately 2.75 decoded FPS over 30.18 seconds. This is a receiver-side measurement and must not be conflated with the application's 1.48181 FPS result from the 600.615-second run.

### 9.4 Other validation

The available evidence includes:

- Yocto build evidence;
- QEMU boot screenshot;
- camera enumeration and frame-capture output;
- ISP self-test output and a processed snapshot;
- RTSP live playback screenshot and FFprobe output;
- 10-minute stability summary and memory observations;
- V4L2 userspace source-check output.

CPU average utilisation and per-stage ISP timings were not established in the recorded measurements and are not claimed here.

## 10. V4L2 userspace compliance

The application source was checked for V4L2 userspace headers, `VIDIOC_*` calls and `v4l2-ctl` references. The evidence is recorded in:

```text
evidence/07-compliance/v4l2-check.txt
```

The intended application design uses libcamera's C++ API rather than direct V4L2 userspace calls.

## 11. Trade-offs and limitations

1. **Virtual source rather than physical sensor:** Track Q uses libcamera's virtual pipeline. It does not validate CSI sensor bring-up or physical camera behaviour.
2. **Synthetic Bayer:** The virtual pipeline supplies NV12, so the application constructs an RGGB mosaic from converted image data before demosaic and subsequent ISP stages.
3. **Limited controls:** Available controls are constrained by the virtual camera's `ControlInfoMap`.
4. **Software processing cost:** ISP processing and MJPEG encoding execute in software under QEMU. Measured throughput is below the advertised 30 fps.
5. **Colour metadata:** FFprobe identified full-range signalling, but transfer characteristics and primaries were unknown in the observed stream.
6. **No end-to-end zero-copy claim:** Format conversions and ISP stages transform pixel data and require output buffers.
7. **Upstream revision locking:** The current KAS file uses Scarthgap branch names rather than immutable commit pins. A future fresh build can fetch different upstream commits as those branches move.

## 12. Reproduction instructions

The source repository is public:

```text
https://github.com/slenka123456/yocto-camera-isp-track-q
```

On a compatible Ubuntu build host with Yocto host dependencies and KAS installed:

```bash
git clone https://github.com/slenka123456/yocto-camera-isp-track-q.git
cd yocto-camera-isp-track-q
kas build kas/isp-qemu.yml
```

The KAS file fetches Poky and meta-openembedded from their upstream Scarthgap branches and includes the local `meta-camera-isp` layer.

After a successful build, start the QEMU environment using:

```bash
chmod +x run-qemu.sh
./run-qemu.sh
```

The launcher and KAS configuration in the repository are the authoritative source for the exact build and QEMU arguments.

## 13. Further work

- Pin external layer commits with a KAS lockfile to make future builds more deterministic.
- Profile and optimise the software ISP stages, including NEON or multithreading, and report measured before/after results.
- Improve colourimetry propagation and validate decoded colour output with test charts.
- Extend automated stress testing with per-stage timing, CPU usage, RSS/HWM and frame/request accounting.
- Build the same layer for a Raspberry Pi target as the optional Track Q bonus, if time and hardware permit.
