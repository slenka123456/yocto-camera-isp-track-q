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
    E --> F["NV12 FrameBuffers / DMA-BUF"]
    F --> G["Completion callback: timestamp + enqueue Request"]
    G --> H["Dedicated ingestion thread"]
    H --> I["DMA-BUF CPU sync + NV12 to RGB24"]
    I --> J["End CPU access + promptly requeue Request"]
    J --> K["4-slot RGB pool / bounded ready queue (capacity 2)"]
    K --> L["ISP processing loop / 4 persistent row workers"]
    L --> M["Synthetic RGGB Bayer"]
    M --> N["BLC + gray-world AWB"]
    N --> O["Bilinear demosaic"]
    O --> P["3x3 CCM + Gamma LUT"]
    P --> Q["Processed RGB frame"]
    Q --> R["GStreamer appsrc / bounded leaky queue"]
    R --> S["videoconvert (4 threads) + I420"]
    S --> T["JPEG quality 80 + RTP/JPEG"]
    T --> U["RTSP stream"]
    Q --> V["PNG / JPEG snapshot"]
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

## 5. Capture callback and ingestion separation

The current implementation separates libcamera's request-completion callback from the work that consumes completed buffers. The callback timestamps and enqueues a small completion event, updates queue diagnostics, and notifies the ingestion thread; it does not run the NV12 conversion or ISP stages.

The dedicated ingestion thread owns completed Requests and DMA-BUF access. It uses persistent per-FrameBuffer mappings, performs CPU synchronization with `DMA_BUF_IOCTL_SYNC`, validates the NV12 plane metadata, converts NV12 to RGB24 using libyuv into a preallocated application-owned frame slot, ends CPU access, and promptly requeues the Request. Only the RGB frame is handed to the ISP processing loop.

The application RGB pool is fixed at four slots with a ready-queue capacity of two. On queue pressure, the oldest waiting frame is discarded so that a live stream does not accumulate an unbounded stale backlog. Queue depth, stale drops, sequence gaps, callback-to-ingestion wait, DMA-BUF synchronization, Request requeue, application queue wait, appsrc copy/push and output latency are measured.

This is a bounded buffer-copy design, not end-to-end zero-copy. The virtual camera buffer is copied/converted into application-owned RGB, and the ISP and streaming path perform additional transforms/copies.

## 6. Software ISP

The software ISP is implemented in the application and consists of the following stages.

### 6.1 Black-level correction

A configured black offset is subtracted from input samples, with values constrained to the valid sample range. This models a simplified black-level correction stage.

### 6.2 Gray-world auto white balance

The application estimates channel averages and calculates bounded gains to bring average colour channels toward a neutral balance. This is a gray-world approximation, not a sensor-specific AWB algorithm.

### 6.3 Bilinear demosaic

The application treats the generated input as an RGGB Bayer mosaic and interpolates missing colour components using bilinear neighbourhood interpolation to produce RGB pixels.

### 6.4 Colour correction matrix

A 3×3 near-identity colour correction matrix is applied to RGB values. The matrix is a demonstration transform, not a camera-calibrated CCM.

### 6.5 Gamma

A lookup table applies the configured gamma transfer function to the corrected RGB output.

### 6.6 ISP self-tests

The application contains self-tests for demosaic, AWB, CCM and gamma. The submission evidence includes the captured self-test output from the project run.

## 7. Camera controls

The application queries and reports the camera's `ControlInfoMap`. It applies a control only when the selected virtual camera advertises that control.

The tested virtual pipeline exposed a restricted set of controls. `FrameDurationLimits` was available and configured when supported. Physical-camera controls such as exposure time, analogue gain, brightness, contrast and AE/AWB modes were not exposed by the tested virtual camera control map.

This is a limitation of the virtual source, not evidence that those controls were implemented by the virtual camera.

## 8. Encoded output and snapshots

The application publishes packed RGB24 frames to GStreamer appsrc. The current pipeline has a bounded downstream-leaky queue, `videoconvert n-threads=4`, full-range I420 caps, `jpegenc quality=80`, and `rtpjpegpay`; the RTSP server serves the resulting MJPEG/RTP stream.

The tested endpoint was:

```text
rtsp://192.168.64.2:8554/isp
```

The stream was received and played on the host. FFprobe reported (the stream metadata check predates or is independent of the current throughput benchmark):

- MJPEG Baseline;
- 1920×1080;
- advertised frame rate of 30 fps;
- `yuvj420p`;
- `color_range=pc` (full range);
- `color_space=bt470bg`;
- transfer characteristics and primaries reported as unknown.

The advertised stream frame rate is not the measured application processing throughput.

The application supports a snapshot trigger using `SIGUSR1` and writes PNG and JPEG snapshots. PNG creation was tested successfully; the repository includes a processed JPEG evidence image.

## 9. systemd integration

The application is packaged in the Yocto image with a systemd service unit. The service is enabled for startup and invokes the application in continuous mode.

The captured evidence includes service status and boot/runtime validation. The service can be inspected in the guest with:

```bash
systemctl is-enabled isp-app.service
systemctl status isp-app.service --no-pager
journalctl -u isp-app.service -b --no-pager
```

## 10. Validation and measured results

The repository's `evidence/` directory contains the available build, boot, camera, ISP, RTSP and stability screenshots and text outputs.

### 10.1 Latest 10-minute ingestion-separated stability run (Q80)

The latest stability run was performed in QEMU with the final RTSP pipeline: four-thread `videoconvert`, I420 input to `jpegenc`, and JPEG quality 80. The capture ran for 600.387 seconds (approximately ten minutes) and processed 4,100 ISP frames.

#### Throughput and pipeline accounting

| Metric | Result |
|---|---:|
| Runtime | 600.387 s |
| ISP-processed frames | 4,100 |
| Application processing FPS | 6.82893 |
| appsrc accepted frames | 4,099 |
| appsrc accepted FPS | 6.82726 |
| GStreamer queue output frames | 3,802 |
| GStreamer queue output FPS | 6.33258 |
| Request-completion interval average | 132.876 ms |
| appsrc allocation / copy / push failures | 0 / 0 / 0 |

The queue's `in=4099` and `out=3802` counters differ by 297, but this difference includes queued/in-flight buffers and is not an exact GStreamer drop count. The application reports 412 stale frames dropped and 412 observed sequence gaps. The application queue remained bounded at a maximum depth of two; four camera FrameBuffers were allocated and four Requests were initially queued.

#### ISP processing timing (average per successfully processed frame)

| Stage | Average |
|---|---:|
| NV12 → RGB conversion | 107.249 ms |
| RGB → synthetic Bayer (4 workers) | 6.098 ms |
| Fused BLC + AWB (4 workers) | 73.161 ms |
| Optimized demosaic (4 workers) | 24.369 ms |
| Fused Q22 fixed-point CCM + Gamma (4 workers) | 33.723 ms |
| Reported total ISP processing | 244.600 ms |

The reported stage total is the application's timing summary. Worker stages may execute concurrently, so the values should not be interpreted as a strict serial wall-clock sum.

#### Capture ingestion, memory and output timing

| Metric | Average | p50 | p95 |
|---|---:|---:|---:|
| Completed-request queue wait (callback → ingestion) | 17.911 ms | 3.054 ms | 93.067 ms |
| DMA-BUF CPU sync START | 0.032 ms | 0.023 ms | 0.041 ms |
| DMA-BUF CPU sync END | 0.071 ms | 0.031 ms | 0.103 ms |
| Request reuse + requeue | 0.235 ms | 0.108 ms | 0.284 ms |
| Application RGB-frame queue wait | 145.936 ms | 151.968 ms | 244.817 ms |
| RTSP source-lock wait | 0.00268 ms | 0.00162 ms | 0.00286 ms |
| GStreamer buffer allocation | 0.166 ms | 0.048 ms | 0.426 ms |
| GStreamer RGB copy | 7.845 ms | 2.382 ms | 35.545 ms |
| appsrc push call | 0.444 ms | 0.199 ms | 1.325 ms |
| Capture completion → output completion latency | 414.951 ms | 419.479 ms | 533.728 ms |
| Request-completion interval | 132.876 ms | 137.678 ms | 165.067 ms |

The capture accounting reported 4,518 completion callbacks, 4,515 ingested frames, 4,514 successful requeues, and a maximum completed-request queue depth of three. Appsrc accepted 4,099 frames. The run ended with `capture() returned` and reported no appsrc allocation, copy, or push failures.

#### GStreamer element timing

| Element | Average sink-to-src | p50 | p95 | Samples |
|---|---:|---:|---:|---:|
| `videoconvert` | 57.966 ms | 57.646 ms | 74.487 ms | 3,802 |
| `jpegenc` | 95.596 ms | 83.691 ms | 161.651 ms | 3,801 |

At the end of the run, zero `videoconvert` timing pairs remained pending and one JPEG timing pair remained pending. These pad-probe values represent sink-to-src elapsed time, not isolated CPU execution time.

#### Stability interpretation

This is the current 10-minute stability benchmark for the ingestion-separated implementation and supersedes the earlier pre-separation ten-minute figures. The application sustained approximately 6.83 ISP FPS for the measured interval, with bounded application queues, stale-frame dropping under load, and no appsrc failures in the reported counters. This supports operational stability for this run; it is not a formal leak test or proof of indefinite stability. This run's summary did not include RSS/VmHWM measurements, so no current memory-footprint conclusion is drawn from it.

The configured/advertised stream rate is 30 fps, but measured processing and queue-output rates are lower. QEMU measurements are environment-dependent and are not physical Raspberry Pi performance results.

### 10.2 Other validation evidence

The available evidence includes:

- Yocto build and QEMU boot evidence;
- camera enumeration and frame-capture output;
- ISP self-test output and processed snapshot;
- RTSP playback screenshot and FFprobe output;
- current 10-minute stability summary;
- V4L2 userspace source-check output.

CPU average utilisation and separate RSS/VmHWM measurements were not provided in the latest stability log and are not claimed as current results.

## 11. V4L2 userspace compliance

The application source was checked for V4L2 userspace headers, `VIDIOC_*` calls and `v4l2-ctl` references. The evidence is recorded in:

```text
evidence/07-compliance/v4l2-check.txt
```

The intended application design uses libcamera's C++ API rather than direct V4L2 userspace calls.

## 12. Performance decision and benchmark interpretation

Quality 80 remains the selected encoder setting following earlier Q80/Q85 comparison trials. Those short comparison runs are historical tuning evidence only; the latest ten-minute Q80 stability results are reported in Section 10.1 and should be used as the current benchmark.

The JPEG and converter pad-probe values are sink-to-src elapsed times, not isolated CPU execution times. ISP stage timing summaries may include work performed concurrently by persistent row workers; they should not be interpreted as a simple serial sum or a CPU utilization measurement.

## 13. Trade-offs and limitations

1. **Virtual source rather than physical sensor:** Track Q uses libcamera's virtual pipeline. It does not validate CSI sensor bring-up or physical camera behaviour.
2. **Synthetic Bayer:** The virtual pipeline supplies NV12, so the application constructs an RGGB mosaic from converted image data before demosaic and subsequent ISP stages.
3. **Limited controls:** Available controls are constrained by the virtual camera's `ControlInfoMap`.
4. **Software processing cost:** ISP processing and MJPEG encoding execute in software under QEMU. Measured throughput is below the advertised 30 fps.
5. **Colour metadata:** FFprobe identified full-range signalling, but transfer characteristics and primaries were unknown in the observed stream.
6. **No end-to-end zero-copy claim:** Format conversions and ISP stages transform pixel data and require output buffers.
7. **Upstream revision locking:** The current KAS file uses Scarthgap branch names rather than immutable commit pins. A future fresh build can fetch different upstream commits as those branches move.

## 14. Reproduction instructions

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

## 15. Further work

- Pin external layer commits with a KAS lockfile to make future builds more deterministic.
- Profile and optimise the software ISP stages, including NEON or multithreading, and report measured before/after results.
- Improve colourimetry propagation and validate decoded colour output with test charts.
- Extend automated stress testing with per-stage timing, CPU usage, RSS/HWM and frame/request accounting.
- Build the same layer for a Raspberry Pi target as the optional Track Q bonus, if time and hardware permit.
