#include <libcamera/camera.h>
#include <libcamera/camera_manager.h>
#include <libcamera/framebuffer.h>
#include <libcamera/framebuffer_allocator.h>
#include <libcamera/formats.h>
#include <libcamera/request.h>

#include <libyuv/convert_argb.h>

#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <queue>
#include <vector>

using namespace libcamera;

class FrameBufferMapper
{
public:
    FrameBufferMapper() = default;
    FrameBufferMapper(const FrameBufferMapper &) = delete;
    FrameBufferMapper &operator=(const FrameBufferMapper &) = delete;

    ~FrameBufferMapper() { unmap(); }

    bool mapForRead(FrameBuffer *buffer)
    {
        unmap();

        if (!buffer) {
            std::cerr << "Mapper: null FrameBuffer\n";
            return false;
        }

        const auto &planes = buffer->planes();
        const auto &metadataPlanes = buffer->metadata().planes();

        if (planes.size() < 2 || metadataPlanes.size() < 2) {
            std::cerr << "Mapper: expected at least two NV12 planes; got "
                      << planes.size() << " buffer planes and "
                      << metadataPlanes.size() << " metadata planes\n";
            return false;
        }

        const long pageSize = sysconf(_SC_PAGESIZE);
        if (pageSize <= 0) {
            std::cerr << "Mapper: unable to determine page size\n";
            return false;
        }

        const uint64_t pageMask = static_cast<uint64_t>(pageSize) - 1;

        // Map the Y and UV planes. Ignore any extra zero-length plane.
        for (unsigned int i = 0; i < 2; ++i) {
            const FrameBuffer::Plane &plane = planes[i];

            if (!plane.fd.isValid() || plane.fd.get() < 0 ||
                plane.length == 0 ||
                plane.offset == FrameBuffer::Plane::kInvalidOffset) {
                std::cerr << "Mapper: invalid FD, offset or length for plane "
                          << i << '\n';
                unmap();
                return false;
            }

            if (metadataPlanes[i].bytesused > plane.length) {
                std::cerr << "Mapper: bytesused exceeds allocation for plane "
                          << i << " (bytesused=" << metadataPlanes[i].bytesused
                          << ", length=" << plane.length << ")\n";
                unmap();
                return false;
            }

            const uint64_t planeOffset = plane.offset;
            const uint64_t alignedOffset = planeOffset & ~pageMask;
            const uint64_t delta = planeOffset - alignedOffset;
            const uint64_t mapLength = delta + plane.length;

            if (mapLength > std::numeric_limits<size_t>::max() ||
                alignedOffset >
                    static_cast<uint64_t>(std::numeric_limits<off_t>::max())) {
                std::cerr << "Mapper: mapping range is too large\n";
                unmap();
                return false;
            }

            void *address = mmap(nullptr, static_cast<size_t>(mapLength),
                                 PROT_READ, MAP_SHARED, plane.fd.get(),
                                 static_cast<off_t>(alignedOffset));
            if (address == MAP_FAILED) {
                std::cerr << "Mapper: mmap failed for plane " << i << ": "
                          << std::strerror(errno) << '\n';
                unmap();
                return false;
            }

            mappings_.push_back({
                address,
                static_cast<size_t>(mapLength),
                static_cast<const uint8_t *>(address) + delta,
                metadataPlanes[i].bytesused
            });

            // DMA_BUF_IOCTL_SYNC is per DMA-BUF object, not per plane.
            const int fd = plane.fd.get();
            bool found = false;
            for (int existing : syncFds_) {
                if (existing == fd) {
                    found = true;
                    break;
                }
            }
            if (!found)
                syncFds_.push_back(fd);
        }

        for (int fd : syncFds_) {
            if (!syncDmaBuf(fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ)) {
                std::cerr << "Mapper: DMA_BUF_SYNC_START failed: "
                          << std::strerror(errno) << '\n';
                endCpuAccess();
                unmapMappings();
                syncFds_.clear();
                return false;
            }
            syncedFds_.push_back(fd);
        }

        return true;
    }

    const uint8_t *planeData(unsigned int index) const
    {
        return index < mappings_.size() ? mappings_[index].data : nullptr;
    }

    size_t planeBytesUsed(unsigned int index) const
    {
        return index < mappings_.size() ? mappings_[index].bytesUsed : 0;
    }

    void unmap()
    {
        endCpuAccess();
        unmapMappings();
        syncFds_.clear();
    }

private:
    struct Mapping {
        void *base;
        size_t length;
        const uint8_t *data;
        size_t bytesUsed;
    };

    static bool syncDmaBuf(int fd, uint64_t flags)
    {
        dma_buf_sync syncInfo = {};
        syncInfo.flags = flags;

        int ret;
        do {
            ret = ioctl(fd, DMA_BUF_IOCTL_SYNC, &syncInfo);
        } while (ret < 0 && errno == EINTR);

        return ret == 0;
    }

    void endCpuAccess()
    {
        for (auto it = syncedFds_.rbegin(); it != syncedFds_.rend(); ++it) {
            if (!syncDmaBuf(*it, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ)) {
                std::cerr << "Mapper: DMA_BUF_SYNC_END failed: "
                          << std::strerror(errno) << '\n';
            }
        }
        syncedFds_.clear();
    }

    void unmapMappings()
    {
        for (auto it = mappings_.rbegin(); it != mappings_.rend(); ++it) {
            if (it->base != MAP_FAILED)
                munmap(it->base, it->length);
        }
        mappings_.clear();
    }

    std::vector<Mapping> mappings_;
    std::vector<int> syncFds_;
    std::vector<int> syncedFds_;
};

/*
 * Build an 8-bit RGGB Bayer mosaic from an RGB24 image.
 *
 * This is synthetic Bayer data: it samples the corresponding RGB channel
 * at each pixel location. It is not raw sensor data.
 */
static bool rgb24ToRggb8(const uint8_t *rgb,
                         unsigned int width,
                         unsigned int height,
                         size_t rgbStride,
                         std::vector<uint8_t> &bayer)
{
    if (!rgb || width == 0 || height == 0 ||
        (width & 1U) || (height & 1U) ||
        rgbStride < static_cast<size_t>(width) * 3)
        return false;

    const size_t bayerSize = static_cast<size_t>(width) * height;
    if (bayerSize / height != width)
        return false;

    bayer.resize(bayerSize);

    for (unsigned int row = 0; row < height; ++row) {
        const uint8_t *rgbRow = rgb + static_cast<size_t>(row) * rgbStride;
        uint8_t *bayerRow = bayer.data() + static_cast<size_t>(row) * width;

        for (unsigned int col = 0; col < width; ++col) {
            const uint8_t *pixel = rgbRow + static_cast<size_t>(col) * 3;
            const bool evenRow = (row & 1U) == 0;
            const bool evenCol = (col & 1U) == 0;

            if (evenRow && evenCol) {
                bayerRow[col] = pixel[0]; // R
            } else if (evenRow && !evenCol) {
                bayerRow[col] = pixel[1]; // G on R row
            } else if (!evenRow && evenCol) {
                bayerRow[col] = pixel[1]; // G on B row
            } else {
                bayerRow[col] = pixel[2]; // B
            }
        }
    }

    return true;
}

/*
 * Apply a configurable black-level offset to an 8-bit Bayer buffer.
 * Values below the offset are clamped to zero.
 *
 * The default value used by this QEMU demonstration is not a sensor
 * calibration value; real sensors require measured/calibrated offsets.
 */
static void applyBlackLevel(std::vector<uint8_t> &bayer, uint8_t blackLevel)
{
    for (uint8_t &sample : bayer) {
        sample = sample > blackLevel
                     ? static_cast<uint8_t>(sample - blackLevel)
                     : 0;
    }
}

class Capture
{
public:
    int run()
    {
        CameraManager manager;

        std::cerr << "RUN: starting camera manager\n";
        if (manager.start()) {
            std::cerr << "Failed to start CameraManager\n";
            return -1;
        }

        auto cameras = manager.cameras();
        if (cameras.empty()) {
            std::cerr << "No cameras found\n";
            manager.stop();
            return -1;
        }

        camera_ = cameras.front();
        std::cout << "Using camera: " << camera_->id() << '\n';

        if (camera_->acquire()) {
            std::cerr << "Failed to acquire camera\n";
            manager.stop();
            return -1;
        }

        std::cerr << "RUN: entering capture()\n";
        int ret = capture();
        std::cerr << "RUN: capture() returned\n";

        std::cerr << "RUN: releasing camera\n";
        camera_->release();
        std::cerr << "RUN: camera released\n";

        std::cerr << "RUN: resetting camera pointer\n";
        camera_.reset();
        std::cerr << "RUN: camera pointer reset\n";

        std::cerr << "RUN: stopping camera manager\n";
        manager.stop();
        std::cerr << "RUN: camera manager stopped\n";
        return ret;
    }

private:
    int capture()
    {
        auto config = camera_->generateConfiguration({ StreamRole::Viewfinder });
        if (!config) {
            std::cerr << "Failed to generate configuration\n";
            return -1;
        }

        StreamConfiguration &streamConfig = config->at(0);
        streamConfig.size = Size(1920, 1080);
        streamConfig.pixelFormat = formats::NV12;

        CameraConfiguration::Status status = config->validate();
        if (status == CameraConfiguration::Invalid) {
            std::cerr << "Invalid camera configuration\n";
            return -1;
        }

        std::cout << "Configured stream: " << streamConfig.toString() << '\n';
        if (camera_->configure(config.get())) {
            std::cerr << "Camera configuration failed\n";
            return -1;
        }

        const unsigned int width = streamConfig.size.width;
        const unsigned int height = streamConfig.size.height;
        const unsigned int yStride = streamConfig.stride;

        if (width == 0 || height == 0 || (width & 1U) || (height & 1U) ||
            yStride < width ||
            width > static_cast<unsigned int>(std::numeric_limits<int>::max() / 3) ||
            yStride > static_cast<unsigned int>(std::numeric_limits<int>::max())) {
            std::cerr << "Invalid NV12 dimensions or stride: "
                      << width << "x" << height
                      << ", stride=" << yStride << '\n';
            return -1;
        }

        const size_t rgbStride = static_cast<size_t>(width) * 3;
        const size_t rgbSize = rgbStride * height;
        if (rgbSize / height != rgbStride ||
            rgbStride > static_cast<size_t>(std::numeric_limits<int>::max())) {
            std::cerr << "RGB output buffer size overflow\n";
            return -1;
        }

        // Allocate once and reuse for every captured frame.
        std::vector<uint8_t> rgbBuffer(rgbSize);

        std::vector<uint8_t> bayerBuffer;
        const size_t bayerSize = static_cast<size_t>(width) * height;

        constexpr uint8_t kBlackLevel = 16;

        std::cout << "RGB output: " << width << "x" << height
                  << " RGB24, stride=" << rgbStride
                  << ", size=" << rgbSize << " bytes\n";

        Stream *stream = streamConfig.stream();
        FrameBufferAllocator allocator(camera_);
        if (allocator.allocate(stream) < 0) {
            std::cerr << "Buffer allocation failed\n";
            return -1;
        }

        const auto &buffers = allocator.buffers(stream);
        if (buffers.empty()) {
            std::cerr << "No frame buffers allocated\n";
            allocator.free(stream);
            return -1;
        }

        for (const auto &buffer : buffers) {
            std::unique_ptr<Request> request = camera_->createRequest();
            if (!request || request->addBuffer(stream, buffer.get())) {
                std::cerr << "Failed to create request\n";
                requests_.clear();
                allocator.free(stream);
                return -1;
            }
            requests_.push_back(std::move(request));
        }

        camera_->requestCompleted.connect(
            this, [this](Request *request) { requestComplete(request); });

        if (camera_->start()) {
            std::cerr << "Camera start failed\n";
            camera_->requestCompleted.disconnect(this);
            requests_.clear();
            allocator.free(stream);
            return -1;
        }

        for (auto &request : requests_) {
            if (camera_->queueRequest(request.get())) {
                std::cerr << "Failed to queue request\n";
                camera_->stop();
                camera_->requestCompleted.disconnect(this);
                requests_.clear();
                allocator.free(stream);
                return -1;
            }
        }

        std::cout << "Capturing 100 frames...\n";
        const auto startTime = std::chrono::steady_clock::now();
        unsigned int frameCount = 0;
        bool captureError = false;

        while (frameCount < 100) {
            Request *request = nullptr;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                const bool ready = condition_.wait_for(
                    lock, std::chrono::seconds(5),
                    [this] { return !completed_.empty(); });

                if (!ready) {
                    std::cerr << "Timeout waiting for completed request\n";
                    captureError = true;
                    break;
                }

                request = completed_.front();
                completed_.pop();
            }

            if (request->status() == Request::RequestCancelled) {
                std::cerr << "Request cancelled\n";
                captureError = true;
                break;
            }

            ++frameCount;
            FrameBuffer *buffer = request->buffers().begin()->second;

            FrameBufferMapper mapper;
            if (!mapper.mapForRead(buffer)) {
                captureError = true;
                break;
            }

            const uint8_t *y = mapper.planeData(0);
            const uint8_t *uv = mapper.planeData(1);
            const size_t yBytes = mapper.planeBytesUsed(0);
            const size_t uvBytes = mapper.planeBytesUsed(1);

            if (!y || !uv || yBytes == 0 || uvBytes == 0) {
                std::cerr << "Frame " << frameCount
                          << ": empty NV12 plane data\n";
                mapper.unmap();
                captureError = true;
                break;
            }

            const size_t requiredYBytes =
                static_cast<size_t>(yStride) * height;
            const size_t requiredUVBytes =
                static_cast<size_t>(yStride) * (height / 2);

            if (yBytes < requiredYBytes || uvBytes < requiredUVBytes) {
                std::cerr << "Frame " << frameCount
                          << ": NV12 data is smaller than expected "
                          << "(Y=" << yBytes << "/" << requiredYBytes
                          << ", UV=" << uvBytes << "/" << requiredUVBytes
                          << ")\\n";
                mapper.unmap();
                captureError = true;
                break;
            }

            // NV12 uses equal Y and UV row strides; UV is interleaved.
            const int conversionResult = libyuv::NV12ToRGB24(
                y,
                static_cast<int>(yStride),
                uv,
                static_cast<int>(yStride),
                rgbBuffer.data(),
                static_cast<int>(rgbStride),
                static_cast<int>(width),
                static_cast<int>(height));

            if (conversionResult != 0) {
                std::cerr << "Frame " << frameCount
                          << ": libyuv NV12ToRGB24 failed with code "
                          << conversionResult << '\n';
                mapper.unmap();
                captureError = true;
                break;
            }

            if (!rgb24ToRggb8(rgbBuffer.data(), width, height,
                              rgbStride, bayerBuffer) ||
                bayerBuffer.size() != bayerSize) {
                std::cerr << "Frame " << frameCount
                          << ": RGB24 to RGGB Bayer conversion failed\n";
                mapper.unmap();
                captureError = true;
                break;
            }

            if (frameCount == 1) {
                const char *bayerPath = "/tmp/isp-frame-rggb.pgm";
                std::ofstream bayerFile(bayerPath, std::ios::binary);

                if (!bayerFile) {
                    std::cerr << "Unable to open Bayer dump: "
                              << bayerPath << '\n';
                    mapper.unmap();
                    captureError = true;
                    break;
                }

                bayerFile << "P5\n" << width << " " << height << "\n255\n";
                bayerFile.write(
                    reinterpret_cast<const char *>(bayerBuffer.data()),
                    static_cast<std::streamsize>(bayerBuffer.size()));
                bayerFile.close();

                if (!bayerFile) {
                    std::cerr << "Failed writing Bayer dump: "
                              << bayerPath << '\n';
                    mapper.unmap();
                    captureError = true;
                    break;
                }

                std::cout << "Saved synthetic RGGB Bayer dump: "
                          << bayerPath << " (" << bayerBuffer.size()
                          << " bytes)\n";
            }

            // Apply black-level correction in place after preserving the
            // uncorrected synthetic Bayer reference dump.
            applyBlackLevel(bayerBuffer, kBlackLevel);

            if (frameCount == 1) {
                const char *correctedPath = "/tmp/isp-frame-rggb-blc.pgm";
                std::ofstream correctedFile(correctedPath, std::ios::binary);

                if (!correctedFile) {
                    std::cerr << "Unable to open corrected Bayer dump: "
                              << correctedPath << '\n';
                    mapper.unmap();
                    captureError = true;
                    break;
                }

                correctedFile << "P5\n" << width << " " << height << "\n255\n";
                correctedFile.write(
                    reinterpret_cast<const char *>(bayerBuffer.data()),
                    static_cast<std::streamsize>(bayerBuffer.size()));
                correctedFile.close();

                if (!correctedFile) {
                    std::cerr << "Failed writing corrected Bayer dump: "
                              << correctedPath << '\n';
                    mapper.unmap();
                    captureError = true;
                    break;
                }

                std::cout << "Applied black-level correction: "
                          << static_cast<unsigned int>(kBlackLevel)
                          << " DN\n";
                std::cout << "Saved BLC Bayer dump: " << correctedPath
                          << " (" << bayerBuffer.size() << " bytes)\n";
            }

            // Save the first converted frame as a binary PPM reference image.
            if (frameCount == 1) {
                const char *snapshotPath = "/tmp/isp-frame.ppm";
                std::ofstream snapshot(snapshotPath, std::ios::binary);

                if (!snapshot) {
                    std::cerr << "Unable to open snapshot file: "
                              << snapshotPath << '\n';
                    mapper.unmap();
                    captureError = true;
                    break;
                }

                snapshot << "P6\n" << width << " " << height << "\n255\n";
                snapshot.write(
                    reinterpret_cast<const char *>(rgbBuffer.data()),
                    static_cast<std::streamsize>(rgbBuffer.size()));
                snapshot.close();

                if (!snapshot) {
                    std::cerr << "Failed writing RGB snapshot: "
                              << snapshotPath << '\n';
                    mapper.unmap();
                    captureError = true;
                    break;
                }

                std::cout << "Saved RGB snapshot: " << snapshotPath
                          << " (" << rgbBuffer.size() << " bytes)\n";
            }

            if (frameCount == 1 || frameCount % 25 == 0) {
                std::cout << "Frame: " << frameCount
                          << " Sequence: " << buffer->metadata().sequence
                          << " Y-bytesused: " << yBytes
                          << " UV-bytesused: " << uvBytes
                          << " Y[0]: " << static_cast<unsigned int>(y[0])
                          << " U[0]: " << static_cast<unsigned int>(uv[0])
                          << " V[0]: " << static_cast<unsigned int>(uv[1])
                          << " RGB[0]: ("
                          << static_cast<unsigned int>(rgbBuffer[0]) << ", "
                          << static_cast<unsigned int>(rgbBuffer[1]) << ", "
                          << static_cast<unsigned int>(rgbBuffer[2]) << ")"
                          << " Bayer-BLC[0..3]: "
                          << static_cast<unsigned int>(bayerBuffer[0]) << ", "
                          << static_cast<unsigned int>(bayerBuffer[1]) << ", "
                          << static_cast<unsigned int>(bayerBuffer[width]) << ", "
                          << static_cast<unsigned int>(bayerBuffer[width + 1])
                          << " BLC(" << static_cast<unsigned int>(kBlackLevel) << "): OK\n";
            }

            // End CPU access and unmap before reusing the request.
            mapper.unmap();

            if (frameCount < 100) {
                request->reuse(Request::ReuseBuffers);
                if (camera_->queueRequest(request)) {
                    std::cerr << "Failed to requeue request\n";
                    captureError = true;
                    break;
                }
            }
        }

        std::cerr << "Shutdown: stopping camera\n";
        camera_->stop();
        std::cerr << "Shutdown: disconnecting signal\n";
        camera_->requestCompleted.disconnect(this);

        std::cerr << "Shutdown: clearing completion queue\n";
        {
            std::lock_guard<std::mutex> lock(mutex_);
            while (!completed_.empty())
                completed_.pop();
        }

        std::cerr << "Shutdown: clearing requests\n";
        requests_.clear();
        std::cerr << "Shutdown: freeing allocator\n";
        allocator.free(stream);
        std::cerr << "Shutdown: cleanup complete\n";

        const auto endTime = std::chrono::steady_clock::now();
        const double elapsed =
            std::chrono::duration<double>(endTime - startTime).count();

        std::cout << "\nCapture summary\n"
                  << "Captured frames: " << frameCount << '\n'
                  << "Elapsed time: " << elapsed << " seconds\n";

        if (elapsed > 0)
            std::cout << "Average FPS: " << frameCount / elapsed << '\n';

        return (!captureError && frameCount == 100) ? 0 : -1;
    }

    void requestComplete(Request *request)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            completed_.push(request);
        }
        condition_.notify_one();
    }

    std::shared_ptr<Camera> camera_;
    std::vector<std::unique_ptr<Request>> requests_;
    std::mutex mutex_;
    std::condition_variable condition_;
    std::queue<Request *> completed_;
};

int main()
{
    Capture capture;
    return capture.run();
}
