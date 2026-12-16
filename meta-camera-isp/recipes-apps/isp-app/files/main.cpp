#include <libcamera/camera.h>
#include <libcamera/camera_manager.h>
#include <libcamera/control_ids.h>
#include <libcamera/controls.h>
#include <libcamera/framebuffer.h>
#include <libcamera/framebuffer_allocator.h>
#include <libcamera/formats.h>
#include <libcamera/request.h>

#include <libyuv/convert_argb.h>

#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <csignal>
#include <cstdio>
#include <jpeglib.h>
#include <png.h>

#include <gst/gst.h>
#include <gst/app/gstappsrc.h>
#include <gst/rtsp-server/rtsp-server.h>
#include <setjmp.h>
#include <array>
#include <atomic>
#include <cmath>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <new>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

using namespace libcamera;

static double elapsedMilliseconds(
    const std::chrono::steady_clock::time_point &start,
    const std::chrono::steady_clock::time_point &end);

/*
 * Bounded duration statistics. All samples contribute to the running mean;
 * the first kMaxSamples are retained for percentile reporting so diagnostics
 * do not create unbounded memory growth during long-running capture.
 */
class DurationStats
{
public:
    DurationStats() { samples_.reserve(kMaxSamples); }

    void add(double milliseconds)
    {
        sumMs_ += milliseconds;
        ++count_;
        if (samples_.size() < kMaxSamples)
            samples_.push_back(milliseconds);
    }

    uint64_t count() const { return count_; }

    void print(const char *label) const
    {
        std::cout << label << ": ";
        if (count_ == 0) {
            std::cout << "no samples\n";
            return;
        }

        std::vector<double> sorted = samples_;
        std::sort(sorted.begin(), sorted.end());
        const auto percentile = [&sorted](double p) {
            if (sorted.empty())
                return 0.0;
            const size_t index = static_cast<size_t>(
                std::ceil(p * static_cast<double>(sorted.size())) - 1.0);
            return sorted[std::min(index, sorted.size() - 1)];
        };

        std::cout << "avg=" << (sumMs_ / static_cast<double>(count_))
                  << " ms, p50=" << percentile(0.50)
                  << " ms, p95=" << percentile(0.95)
                  << " ms, samples=" << count_;
        if (samples_.size() < count_)
            std::cout << " (percentiles from first " << samples_.size() << ")";
        std::cout << '\n';
    }

private:
    static constexpr size_t kMaxSamples = 8192;
    uint64_t count_ = 0;
    double sumMs_ = 0.0;
    std::vector<double> samples_;
};

struct RuntimeFrameTimings {
    double completionQueueWaitMs = 0.0;
    double appFrameQueueWaitMs = 0.0;
    double dmaBufSyncStartMs = 0.0;
    double dmaBufSyncEndMs = 0.0;
    double rtspLockWaitMs = 0.0;
    double rtspAllocateMs = 0.0;
    double rtspCopyMs = 0.0;
    double rtspPushMs = 0.0;
    double requestRequeueMs = 0.0;
    double frameServiceMs = 0.0;
    bool requeueAttempted = false;
    bool rtspActive = false;
};

class RuntimeTimingAccumulator
{
public:
    void add(const RuntimeFrameTimings &t)
    {
        appFrameQueueWait_.add(t.appFrameQueueWaitMs);
        if (t.rtspActive) {
            rtspLockWait_.add(t.rtspLockWaitMs);
            rtspAllocate_.add(t.rtspAllocateMs);
            rtspCopy_.add(t.rtspCopyMs);
            rtspPush_.add(t.rtspPushMs);
        }
        frameService_.add(t.frameServiceMs);
    }

    void print() const
    {
        std::cout << "\nCapture / memory / output timing summary\n"
                  << "----------------------------------------\n";
        appFrameQueueWait_.print("Application RGB-frame queue wait");
        rtspLockWait_.print("RTSP source-lock wait");
        rtspAllocate_.print("GStreamer buffer allocation");
        rtspCopy_.print("GStreamer RGB copy (zero-copy path; expected 0)");
        rtspPush_.print("appsrc push call");
        frameService_.print("Capture-completion-to-appsrc-acceptance latency");
    }

private:
    DurationStats appFrameQueueWait_;
    DurationStats rtspLockWait_;
    DurationStats rtspAllocate_;
    DurationStats rtspCopy_;
    DurationStats rtspPush_;
    DurationStats frameService_;
};

class CaptureIngestionTimingAccumulator
{
public:
    void add(const RuntimeFrameTimings &t)
    {
        completionQueueWait_.add(t.completionQueueWaitMs);
        dmaBufSyncStart_.add(t.dmaBufSyncStartMs);
        dmaBufSyncEnd_.add(t.dmaBufSyncEndMs);
        if (t.requeueAttempted)
            requestRequeue_.add(t.requestRequeueMs);
    }

    void print() const
    {
        std::cout << "\nCapture-ingestion timing summary\n"
                  << "---------------------------------\n";
        completionQueueWait_.print("Completed-request queue wait (callback -> ingestion)");
        dmaBufSyncStart_.print("DMA-BUF CPU sync START");
        dmaBufSyncEnd_.print("DMA-BUF CPU sync END");
        requestRequeue_.print("Request reuse + requeue");
    }

private:
    DurationStats completionQueueWait_;
    DurationStats dmaBufSyncStart_;
    DurationStats dmaBufSyncEnd_;
    DurationStats requestRequeue_;
};

class PipelineStageTimingAccumulator
{
public:
    void addStageA(double ispMs, double wallMs, double handoffBlockedMs)
    {
        stageAIsp_.add(ispMs);
        stageAWall_.add(wallMs);
        stageAHandoffBlocked_.add(handoffBlockedMs);
    }

    void addStageB(double queueWaitMs, double ispMs, double outputMs,
                   double totalMs)
    {
        stageBQueueWait_.add(queueWaitMs);
        stageBIsp_.add(ispMs);
        stageBOutput_.add(outputMs);
        stageBTotal_.add(totalMs);
    }

    void addFrameSlotAcquireWait(double milliseconds)
    {
        frameSlotAcquireWait_.add(milliseconds);
    }

    void print(uint64_t stageBQueueMaxDepth) const
    {
        std::cout << "\nISP pipeline stage timing summary\n"
                  << "---------------------------------\n";
        stageAIsp_.print("Stage A ISP execution (RGB->Bayer + BLC/AWB)");
        stageAWall_.print("Stage A wall time (includes diagnostics/bookkeeping)");
        stageAHandoffBlocked_.print("Stage A blocked time pushing to Stage B queue");
        stageBQueueWait_.print("Stage A -> Stage B queue wait");
        stageBIsp_.print("Stage B ISP execution (demosaic + CCM/gamma)");
        stageBOutput_.print("Stage B RTSP push call");
        stageBTotal_.print("Stage B wall time (dequeue -> RTSP push complete)");
        frameSlotAcquireWait_.print("Ingestion wait to acquire a free frame slot");
        std::cout << "Stage A -> Stage B queue maximum depth: "
                  << stageBQueueMaxDepth << '\n';
    }

private:
    DurationStats stageAIsp_;
    DurationStats stageAWall_;
    DurationStats stageAHandoffBlocked_;
    DurationStats stageBQueueWait_;
    DurationStats stageBIsp_;
    DurationStats stageBOutput_;
    DurationStats stageBTotal_;
    DurationStats frameSlotAcquireWait_;
};

class FrameBufferMapper
{
public:
    FrameBufferMapper() = default;
    FrameBufferMapper(const FrameBufferMapper &) = delete;
    FrameBufferMapper &operator=(const FrameBufferMapper &) = delete;

    ~FrameBufferMapper() { unmap(); }

    /* Map the FrameBuffer planes once for the lifetime of the allocator. */
    bool mapOnce(FrameBuffer *buffer, double *mappingMs = nullptr)
    {
        const auto started = std::chrono::steady_clock::now();
        if (mappingMs)
            *mappingMs = 0.0;

        if (!buffer) {
            std::cerr << "Mapper: null FrameBuffer\n";
            return false;
        }
        if (mappedBuffer_ == buffer && !mappings_.empty())
            return true;
        if (mappedBuffer_ || !mappings_.empty()) {
            std::cerr << "Mapper: refusing to remap an already initialized object\n";
            return false;
        }

        const auto &planes = buffer->planes();
        if (planes.size() < 2) {
            std::cerr << "Mapper: expected at least two NV12 planes; got "
                      << planes.size() << " buffer planes\n";
            return false;
        }

        const long pageSize = sysconf(_SC_PAGESIZE);
        if (pageSize <= 0 ||
            (static_cast<unsigned long>(pageSize) &
             (static_cast<unsigned long>(pageSize) - 1UL)) != 0) {
            std::cerr << "Mapper: invalid system page size\n";
            return false;
        }
        const uint64_t pageMask = static_cast<uint64_t>(pageSize) - 1;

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

            const uint64_t planeOffset = plane.offset;
            const uint64_t alignedOffset = planeOffset & ~pageMask;
            const uint64_t delta = planeOffset - alignedOffset;
            if (delta > std::numeric_limits<uint64_t>::max() - plane.length) {
                std::cerr << "Mapper: mapping length overflow for plane "
                          << i << '\n';
                unmap();
                return false;
            }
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
                plane.length,
                0
            });

            // DMA_BUF_IOCTL_SYNC is issued once per distinct DMA-BUF FD.
            const int fd = plane.fd.get();
            if (std::find(syncFds_.begin(), syncFds_.end(), fd) ==
                syncFds_.end())
                syncFds_.push_back(fd);
        }

        mappedBuffer_ = buffer;
        if (mappingMs)
            *mappingMs = elapsedMilliseconds(started,
                                              std::chrono::steady_clock::now());
        return true;
    }

    /* Begin a CPU read phase and refresh per-frame bytesused metadata. */
    bool beginCpuRead(FrameBuffer *buffer, double *syncMs = nullptr)
    {
        if (syncMs)
            *syncMs = 0.0;
        if (!buffer || buffer != mappedBuffer_ || mappings_.size() < 2) {
            std::cerr << "Mapper: beginCpuRead called for an unmapped buffer\n";
            return false;
        }
        if (cpuReadActive_) {
            std::cerr << "Mapper: CPU read access is already active\n";
            return false;
        }

        const auto &metadataPlanes = buffer->metadata().planes();
        if (metadataPlanes.size() < 2) {
            std::cerr << "Mapper: expected two NV12 metadata planes; got "
                      << metadataPlanes.size() << '\n';
            return false;
        }
        for (unsigned int i = 0; i < 2; ++i) {
            if (metadataPlanes[i].bytesused > mappings_[i].planeLength) {
                std::cerr << "Mapper: bytesused exceeds allocation for plane "
                          << i << " (bytesused=" << metadataPlanes[i].bytesused
                          << ", length=" << mappings_[i].planeLength << ")\n";
                return false;
            }
            mappings_[i].bytesUsed = metadataPlanes[i].bytesused;
        }

        const auto started = std::chrono::steady_clock::now();
        cpuReadActive_ = true;
        for (int fd : syncFds_) {
            if (!syncDmaBuf(fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ)) {
                std::cerr << "Mapper: DMA_BUF_SYNC_START failed: "
                          << std::strerror(errno) << '\n';
                endCpuRead(nullptr);
                if (syncMs)
                    *syncMs = elapsedMilliseconds(started,
                                                  std::chrono::steady_clock::now());
                return false;
            }
            syncedFds_.push_back(fd);
        }
        if (syncMs)
            *syncMs = elapsedMilliseconds(started,
                                          std::chrono::steady_clock::now());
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

    /* End CPU access but keep the virtual mappings for subsequent frames. */
    bool endCpuRead(double *syncMs = nullptr)
    {
        if (syncMs)
            *syncMs = 0.0;
        if (!cpuReadActive_)
            return true;

        const auto started = std::chrono::steady_clock::now();
        bool success = true;
        for (auto it = syncedFds_.rbegin(); it != syncedFds_.rend(); ++it) {
            if (!syncDmaBuf(*it, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ)) {
                std::cerr << "Mapper: DMA_BUF_SYNC_END failed: "
                          << std::strerror(errno) << '\n';
                success = false;
            }
        }
        syncedFds_.clear();
        cpuReadActive_ = false;
        if (syncMs)
            *syncMs = elapsedMilliseconds(started,
                                          std::chrono::steady_clock::now());
        return success;
    }

    /* Release mappings only after the camera has stopped and allocator is alive. */
    void unmap()
    {
        endCpuRead(nullptr);
        for (auto it = mappings_.rbegin(); it != mappings_.rend(); ++it) {
            if (it->base && it->base != MAP_FAILED)
                munmap(it->base, it->length);
        }
        mappings_.clear();
        syncFds_.clear();
        syncedFds_.clear();
        mappedBuffer_ = nullptr;
        cpuReadActive_ = false;
    }

private:
    struct Mapping {
        void *base;
        size_t length;
        const uint8_t *data;
        size_t planeLength;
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

    FrameBuffer *mappedBuffer_ = nullptr;
    bool cpuReadActive_ = false;
    std::vector<Mapping> mappings_;
    std::vector<int> syncFds_;
    std::vector<int> syncedFds_;
};

/*
 * Persistent row-oriented worker pool for ISP stages.
 *
 * Workers are created once and reused for every frame. Each invocation
 * partitions rows into disjoint ranges, then waits until every worker
 * completes before the next ISP stage can consume the output.
 */
class ISPWorkerPool
{
public:
    explicit ISPWorkerPool(unsigned int workerCount)
        : workerCount_(workerCount ? workerCount : 1)
    {
        workers_.reserve(workerCount_);
        for (unsigned int i = 0; i < workerCount_; ++i)
            workers_.emplace_back([this, i]() { workerLoop(i); });
    }

    ISPWorkerPool(const ISPWorkerPool &) = delete;
    ISPWorkerPool &operator=(const ISPWorkerPool &) = delete;

    ~ISPWorkerPool()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
            ++generation_;
        }
        workAvailable_.notify_all();

        for (std::thread &worker : workers_) {
            if (worker.joinable())
                worker.join();
        }
    }

    void parallelForRows(
        unsigned int rowCount,
        const std::function<void(unsigned int, unsigned int)> &function)
    {
        parallelForRowsIndexed(
            rowCount,
            [&function](unsigned int, unsigned int firstRow,
                        unsigned int endRow) {
                function(firstRow, endRow);
            });
    }

    // Indexed variant lets each worker write to a private scratch slot without
    // deriving an index from its row range or using atomics.
    void parallelForRowsIndexed(
        unsigned int rowCount,
        const std::function<void(unsigned int, unsigned int, unsigned int)> &function)
    {
        if (rowCount == 0)
            return;

        std::unique_lock<std::mutex> lock(mutex_);
        job_ = function;
        rowCount_ = rowCount;
        completedWorkers_ = 0;
        ++generation_;

        workAvailable_.notify_all();
        workCompleted_.wait(lock, [this]() {
            return completedWorkers_ == workerCount_;
        });
        job_ = std::function<void(unsigned int, unsigned int, unsigned int)>();
    }

    unsigned int workerCount() const { return workerCount_; }

private:
    void workerLoop(unsigned int workerIndex)
    {
        unsigned int observedGeneration = 0;

        for (;;) {
            std::function<void(unsigned int, unsigned int, unsigned int)> job;
            unsigned int rowCount = 0;

            {
                std::unique_lock<std::mutex> lock(mutex_);
                workAvailable_.wait(lock, [this, &observedGeneration]() {
                    return stopping_ || generation_ != observedGeneration;
                });

                if (stopping_)
                    return;

                observedGeneration = generation_;
                rowCount = rowCount_;
                job = job_;
            }

            const unsigned int firstRow =
                static_cast<unsigned int>(
                    (static_cast<uint64_t>(rowCount) * workerIndex) /
                    workerCount_);
            const unsigned int endRow =
                static_cast<unsigned int>(
                    (static_cast<uint64_t>(rowCount) * (workerIndex + 1)) /
                    workerCount_);

            if (firstRow < endRow && job)
                job(workerIndex, firstRow, endRow);

            {
                std::lock_guard<std::mutex> lock(mutex_);
                ++completedWorkers_;
                if (completedWorkers_ == workerCount_)
                    workCompleted_.notify_one();
            }
        }
    }

    const unsigned int workerCount_;
    std::vector<std::thread> workers_;
    std::mutex mutex_;
    std::condition_variable workAvailable_;
    std::condition_variable workCompleted_;
    std::function<void(unsigned int, unsigned int, unsigned int)> job_;
    unsigned int rowCount_ = 0;
    unsigned int completedWorkers_ = 0;
    unsigned int generation_ = 0;
    bool stopping_ = false;
};

/*
 * Build an 8-bit RGGB Bayer mosaic from an RGB24 image.
 *
 * This is synthetic Bayer data: it samples the corresponding RGB channel
 * at each pixel location. It is not raw sensor data.
 */
static bool rgb24ToRggb8Rows(const uint8_t *rgb,
                              unsigned int width,
                              size_t rgbStride,
                              std::vector<uint8_t> &bayer,
                              unsigned int firstRow,
                              unsigned int endRow)
{
    for (unsigned int row = firstRow; row < endRow; ++row) {
        const uint8_t *rgbRow = rgb + static_cast<size_t>(row) * rgbStride;
        uint8_t *bayerRow = bayer.data() + static_cast<size_t>(row) * width;

        // RGGB is periodic over two columns. Determine row parity once and
        // process two RGB pixels per iteration, avoiding per-pixel branches.
        if ((row & 1U) == 0) {
            for (unsigned int col = 0; col < width; col += 2) {
                const uint8_t *p = rgbRow + static_cast<size_t>(col) * 3;
                bayerRow[col] = p[0];       // R at (even row, even col)
                bayerRow[col + 1] = p[4];   // G at (even row, odd col)
            }
        } else {
            for (unsigned int col = 0; col < width; col += 2) {
                const uint8_t *p = rgbRow + static_cast<size_t>(col) * 3;
                bayerRow[col] = p[1];       // G at (odd row, even col)
                bayerRow[col + 1] = p[5];   // B at (odd row, odd col)
            }
        }
    }
    return true;
}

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
    return rgb24ToRggb8Rows(rgb, width, rgbStride, bayer, 0, height);
}

static bool rgb24ToRggb8Parallel(const uint8_t *rgb,
                                 unsigned int width,
                                 unsigned int height,
                                 size_t rgbStride,
                                 std::vector<uint8_t> &bayer,
                                 ISPWorkerPool &workers)
{
    if (!rgb || width == 0 || height == 0 ||
        (width & 1U) || (height & 1U) ||
        rgbStride < static_cast<size_t>(width) * 3)
        return false;

    const size_t bayerSize = static_cast<size_t>(width) * height;
    if (bayerSize / height != width)
        return false;

    bayer.resize(bayerSize);
    workers.parallelForRows(
        height,
        [&rgb, width, rgbStride, &bayer](unsigned int firstRow,
                                         unsigned int endRow) {
            rgb24ToRggb8Rows(rgb, width, rgbStride, bayer,
                             firstRow, endRow);
        });
    return true;
}

static bool runBayerMosaicSelfTest()
{
    constexpr unsigned int width = 18;
    constexpr unsigned int height = 10;
    constexpr size_t stride = width * 3 + 5;
    std::vector<uint8_t> rgb(stride * height, 0xEE);
    for (unsigned int y = 0; y < height; ++y) {
        for (unsigned int x = 0; x < width; ++x) {
            const size_t p = static_cast<size_t>(y) * stride + x * 3;
            rgb[p] = static_cast<uint8_t>((x * 17U + y * 3U) & 0xffU);
            rgb[p + 1] = static_cast<uint8_t>((x * 5U + y * 19U) & 0xffU);
            rgb[p + 2] = static_cast<uint8_t>((x * 11U + y * 7U) & 0xffU);
        }
    }

    std::vector<uint8_t> serialBayer;
    std::vector<uint8_t> parallelBayer;
    ISPWorkerPool workers(4);
    if (!rgb24ToRggb8(rgb.data(), width, height, stride, serialBayer) ||
        !rgb24ToRggb8Parallel(rgb.data(), width, height, stride,
                             parallelBayer, workers) ||
        serialBayer != parallelBayer) {
        std::cerr << "RGB-to-Bayer self-test: parallel output differs from serial\n";
        return false;
    }

    // Explicitly verify R,G / G,B sampling in the first 2x2 CFA block.
    const uint8_t expected[4] = {
        rgb[0], rgb[4],
        rgb[stride + 1], rgb[stride + 3 + 2]
    };
    const uint8_t actual[4] = {
        parallelBayer[0], parallelBayer[1],
        parallelBayer[width], parallelBayer[width + 1]
    };
    for (unsigned int i = 0; i < 4; ++i) {
        if (actual[i] != expected[i]) {
            std::cerr << "RGB-to-Bayer self-test: RGGB sample mismatch at "
                      << i << '\n';
            return false;
        }
    }
    std::cout << "RGB-to-Bayer self-test: PASS (serial and 4-worker outputs match)\n";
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

/*
 * Gray-world auto white balance for an 8-bit RGGB Bayer mosaic.
 * Separate R, G and B means are measured from their CFA locations. The
 * average of the three means is the neutral target. Both green positions
 * contribute to one green mean. Gains are bounded to avoid extreme boosts.
 */
struct AwbGains {
    double red;
    double green;
    double blue;
};

static bool applyGrayWorldAwb(std::vector<uint8_t> &bayer,
                              unsigned int width,
                              unsigned int height,
                              AwbGains &gains)
{
    if (width < 2 || height < 2 || (width & 1U) || (height & 1U) ||
        bayer.size() != static_cast<size_t>(width) * height)
        return false;

    uint64_t redSum = 0;
    uint64_t greenSum = 0;
    uint64_t blueSum = 0;
    uint64_t redCount = 0;
    uint64_t greenCount = 0;
    uint64_t blueCount = 0;

    for (unsigned int y = 0; y < height; ++y) {
        for (unsigned int x = 0; x < width; ++x) {
            const uint8_t value = bayer[static_cast<size_t>(y) * width + x];
            const bool evenRow = (y & 1U) == 0;
            const bool evenCol = (x & 1U) == 0;
            if (evenRow && evenCol) {
                redSum += value;
                ++redCount;
            } else if (!evenRow && !evenCol) {
                blueSum += value;
                ++blueCount;
            } else {
                greenSum += value;
                ++greenCount;
            }
        }
    }

    if (!redCount || !greenCount || !blueCount)
        return false;

    const double redMean = static_cast<double>(redSum) / redCount;
    const double greenMean = static_cast<double>(greenSum) / greenCount;
    const double blueMean = static_cast<double>(blueSum) / blueCount;
    if (redMean <= 0.0 || greenMean <= 0.0 || blueMean <= 0.0)
        return false;

    const double target = (redMean + greenMean + blueMean) / 3.0;
    constexpr double kMinGain = 0.25;
    constexpr double kMaxGain = 4.0;
    const auto boundedGain = [](double value) {
        return value < kMinGain ? kMinGain
             : value > kMaxGain ? kMaxGain : value;
    };

    gains.red = boundedGain(target / redMean);
    gains.green = boundedGain(target / greenMean);
    gains.blue = boundedGain(target / blueMean);

    for (unsigned int y = 0; y < height; ++y) {
        for (unsigned int x = 0; x < width; ++x) {
            uint8_t &sample = bayer[static_cast<size_t>(y) * width + x];
            const bool evenRow = (y & 1U) == 0;
            const bool evenCol = (x & 1U) == 0;
            const double gain = (evenRow && evenCol) ? gains.red
                               : (!evenRow && !evenCol) ? gains.blue
                               : gains.green;
            const double corrected = static_cast<double>(sample) * gain;
            sample = static_cast<uint8_t>(corrected >= 255.0
                       ? 255 : corrected + 0.5);
        }
    }

    return true;
}

/*
 * Worker-local AWB reductions. One entry is written by each worker.
 */
struct AwbPartialStatistics {
    uint64_t redSum = 0;
    uint64_t greenSum = 0;
    uint64_t blueSum = 0;
    uint64_t redCount = 0;
    uint64_t greenCount = 0;
    uint64_t blueCount = 0;
};

/*
 * Fused BLC + gray-world AWB:
 *  1. First pass computes AWB statistics from black-level-corrected samples
 *     without first writing a separate BLC image.
 *  2. Second pass applies BLC and the derived AWB gain in-place.
 *
 * This is mathematically equivalent to the previous BLC pass followed by
 * AWB statistics and AWB application. blcSnapshot is optional and is only
 * used for the first-frame diagnostic dump; it receives BLC-only samples.
 */
static bool applyBlackLevelAndGrayWorldAwbParallel(
    std::vector<uint8_t> &bayer,
    unsigned int width,
    unsigned int height,
    uint8_t blackLevel,
    AwbGains &gains,
    ISPWorkerPool &workers,
    std::vector<AwbPartialStatistics> &partials,
    std::vector<uint8_t> *blcSnapshot = nullptr)
{
    if (width < 2 || height < 2 || (width & 1U) || (height & 1U) ||
        bayer.size() != static_cast<size_t>(width) * height)
        return false;

    if (partials.size() != workers.workerCount())
        partials.resize(workers.workerCount());
    if (blcSnapshot)
        blcSnapshot->resize(bayer.size());

    workers.parallelForRowsIndexed(
        height,
        [&bayer, width, blackLevel, &partials, blcSnapshot](
            unsigned int workerIndex, unsigned int firstRow,
            unsigned int endRow) {
            AwbPartialStatistics local{};
            for (unsigned int y = firstRow; y < endRow; ++y) {
                const size_t rowOffset = static_cast<size_t>(y) * width;
                const bool evenRow = (y & 1U) == 0;
                const uint8_t *src = bayer.data() + rowOffset;
                if (blcSnapshot) {
                    uint8_t *snapshot = blcSnapshot->data() + rowOffset;
                    for (unsigned int x = 0; x < width; ++x) {
                        const uint8_t value = src[x] > blackLevel
                            ? static_cast<uint8_t>(src[x] - blackLevel) : 0;
                        snapshot[x] = value;
                    }
                }

                // Process RGGB samples in pairs: even rows are R,G; odd rows G,B.
                for (unsigned int x = 0; x < width; x += 2) {
                    const uint8_t first = src[x] > blackLevel
                        ? static_cast<uint8_t>(src[x] - blackLevel) : 0;
                    const uint8_t second = src[x + 1] > blackLevel
                        ? static_cast<uint8_t>(src[x + 1] - blackLevel) : 0;
                    if (evenRow) {
                        local.redSum += first;
                        ++local.redCount;
                        local.greenSum += second;
                        ++local.greenCount;
                    } else {
                        local.greenSum += first;
                        ++local.greenCount;
                        local.blueSum += second;
                        ++local.blueCount;
                    }
                }
            }
            partials[workerIndex] = local;
        });

    uint64_t redSum = 0, greenSum = 0, blueSum = 0;
    uint64_t redCount = 0, greenCount = 0, blueCount = 0;
    for (const AwbPartialStatistics &partial : partials) {
        redSum += partial.redSum;
        greenSum += partial.greenSum;
        blueSum += partial.blueSum;
        redCount += partial.redCount;
        greenCount += partial.greenCount;
        blueCount += partial.blueCount;
    }

    if (!redCount || !greenCount || !blueCount)
        return false;

    const double redMean = static_cast<double>(redSum) / redCount;
    const double greenMean = static_cast<double>(greenSum) / greenCount;
    const double blueMean = static_cast<double>(blueSum) / blueCount;
    if (redMean <= 0.0 || greenMean <= 0.0 || blueMean <= 0.0)
        return false;

    const double target = (redMean + greenMean + blueMean) / 3.0;
    constexpr double kMinGain = 0.25;
    constexpr double kMaxGain = 4.0;
    const auto boundedGain = [](double value) {
        return value < kMinGain ? kMinGain
             : value > kMaxGain ? kMaxGain : value;
    };
    gains.red = boundedGain(target / redMean);
    gains.green = boundedGain(target / greenMean);
    gains.blue = boundedGain(target / blueMean);

    workers.parallelForRows(
        height,
        [&bayer, width, blackLevel, &gains](unsigned int firstRow,
                                           unsigned int endRow) {
            for (unsigned int y = firstRow; y < endRow; ++y) {
                uint8_t *row = bayer.data() + static_cast<size_t>(y) * width;
                const bool evenRow = (y & 1U) == 0;
                for (unsigned int x = 0; x < width; x += 2) {
                    const double gain0 = evenRow ? gains.red : gains.green;
                    const double gain1 = evenRow ? gains.green : gains.blue;
                    const uint8_t corrected0 = row[x] > blackLevel
                        ? static_cast<uint8_t>(row[x] - blackLevel) : 0;
                    const uint8_t corrected1 = row[x + 1] > blackLevel
                        ? static_cast<uint8_t>(row[x + 1] - blackLevel) : 0;
                    const double value0 = static_cast<double>(corrected0) * gain0;
                    const double value1 = static_cast<double>(corrected1) * gain1;
                    row[x] = static_cast<uint8_t>(value0 >= 255.0
                        ? 255 : value0 + 0.5);
                    row[x + 1] = static_cast<uint8_t>(value1 >= 255.0
                        ? 255 : value1 + 0.5);
                }
            }
        });

    return true;
}

/*
 * Bilinear demosaicing for an 8-bit RGGB Bayer mosaic.
 * Output is packed RGB24. At image borders, only in-bounds neighbors
 * of the required CFA colour are averaged.
 */
static uint8_t averageBayerNeighbors(const std::vector<uint8_t> &bayer,
                                    unsigned int width,
                                    unsigned int height,
                                    unsigned int x,
                                    unsigned int y,
                                    const int offsets[][2],
                                    unsigned int count)
{
    unsigned int sum = 0;
    unsigned int samples = 0;

    for (unsigned int i = 0; i < count; ++i) {
        const int nx = static_cast<int>(x) + offsets[i][0];
        const int ny = static_cast<int>(y) + offsets[i][1];

        if (nx < 0 || ny < 0 ||
            nx >= static_cast<int>(width) ||
            ny >= static_cast<int>(height))
            continue;

        sum += bayer[static_cast<size_t>(ny) * width +
                     static_cast<unsigned int>(nx)];
        ++samples;
    }

    return samples
               ? static_cast<uint8_t>((sum + samples / 2) / samples)
               : 0;
}

static bool demosaicRggbBilinearRowsReference(const std::vector<uint8_t> &bayer,
                                     unsigned int width,
                                     unsigned int height,
                                     uint8_t *rgb,
                                     size_t rgbStride,
                                     unsigned int firstRow,
                                     unsigned int endRow)
{
    static const int axial[][2] = {
        { -1, 0 }, { 1, 0 }, { 0, -1 }, { 0, 1 }
    };
    static const int diagonal[][2] = {
        { -1, -1 }, { 1, -1 }, { -1, 1 }, { 1, 1 }
    };
    static const int horizontal[][2] = {
        { -1, 0 }, { 1, 0 }
    };
    static const int vertical[][2] = {
        { 0, -1 }, { 0, 1 }
    };

    for (unsigned int y = firstRow; y < endRow; ++y) {
        uint8_t *rgbRow = rgb + static_cast<size_t>(y) * rgbStride;

        for (unsigned int x = 0; x < width; ++x) {
            const uint8_t center = bayer[static_cast<size_t>(y) * width + x];
            uint8_t red = 0;
            uint8_t green = 0;
            uint8_t blue = 0;

            const bool evenRow = (y & 1U) == 0;
            const bool evenCol = (x & 1U) == 0;

            if (evenRow && evenCol) {
                red = center;
                green = averageBayerNeighbors(
                    bayer, width, height, x, y, axial, 4);
                blue = averageBayerNeighbors(
                    bayer, width, height, x, y, diagonal, 4);
            } else if (!evenRow && !evenCol) {
                blue = center;
                green = averageBayerNeighbors(
                    bayer, width, height, x, y, axial, 4);
                red = averageBayerNeighbors(
                    bayer, width, height, x, y, diagonal, 4);
            } else if (evenRow) {
                green = center;
                red = averageBayerNeighbors(
                    bayer, width, height, x, y, horizontal, 2);
                blue = averageBayerNeighbors(
                    bayer, width, height, x, y, vertical, 2);
            } else {
                green = center;
                blue = averageBayerNeighbors(
                    bayer, width, height, x, y, horizontal, 2);
                red = averageBayerNeighbors(
                    bayer, width, height, x, y, vertical, 2);
            }

            const size_t offset = static_cast<size_t>(x) * 3;
            rgbRow[offset + 0] = red;
            rgbRow[offset + 1] = green;
            rgbRow[offset + 2] = blue;
        }
    }

    return true;
}

/*
 * Fast bilinear demosaic for interior pixels. Only the first/last row and
 * first/last column use the generic bounds-checked reference calculation.
 * Arithmetic and rounding intentionally match the reference implementation.
 */
static bool demosaicRggbBilinearRowsOptimized(
    const std::vector<uint8_t> &bayer,
    unsigned int width,
    unsigned int height,
    uint8_t *rgb,
    size_t rgbStride,
    unsigned int firstRow,
    unsigned int endRow)
{
    static const int axial[][2] = {
        { -1, 0 }, { 1, 0 }, { 0, -1 }, { 0, 1 }
    };
    static const int diagonal[][2] = {
        { -1, -1 }, { 1, -1 }, { -1, 1 }, { 1, 1 }
    };
    static const int horizontal[][2] = {
        { -1, 0 }, { 1, 0 }
    };
    static const int vertical[][2] = {
        { 0, -1 }, { 0, 1 }
    };

    auto writeBorderPixel = [&](unsigned int x, unsigned int y,
                                uint8_t *rgbRow) {
        const uint8_t center = bayer[static_cast<size_t>(y) * width + x];
        uint8_t red = 0, green = 0, blue = 0;
        const bool evenRow = (y & 1U) == 0;
        const bool evenCol = (x & 1U) == 0;
        if (evenRow && evenCol) {
            red = center;
            green = averageBayerNeighbors(bayer, width, height, x, y, axial, 4);
            blue = averageBayerNeighbors(bayer, width, height, x, y, diagonal, 4);
        } else if (!evenRow && !evenCol) {
            blue = center;
            green = averageBayerNeighbors(bayer, width, height, x, y, axial, 4);
            red = averageBayerNeighbors(bayer, width, height, x, y, diagonal, 4);
        } else if (evenRow) {
            green = center;
            red = averageBayerNeighbors(bayer, width, height, x, y, horizontal, 2);
            blue = averageBayerNeighbors(bayer, width, height, x, y, vertical, 2);
        } else {
            green = center;
            blue = averageBayerNeighbors(bayer, width, height, x, y, horizontal, 2);
            red = averageBayerNeighbors(bayer, width, height, x, y, vertical, 2);
        }
        const size_t out = static_cast<size_t>(x) * 3;
        rgbRow[out] = red;
        rgbRow[out + 1] = green;
        rgbRow[out + 2] = blue;
    };

    for (unsigned int y = firstRow; y < endRow; ++y) {
        uint8_t *out = rgb + static_cast<size_t>(y) * rgbStride;
        if (y == 0 || y + 1 == height || width < 3) {
            for (unsigned int x = 0; x < width; ++x)
                writeBorderPixel(x, y, out);
            continue;
        }

        const uint8_t *above = bayer.data() + static_cast<size_t>(y - 1) * width;
        const uint8_t *current = bayer.data() + static_cast<size_t>(y) * width;
        const uint8_t *below = bayer.data() + static_cast<size_t>(y + 1) * width;
        writeBorderPixel(0, y, out);

        const bool evenRow = (y & 1U) == 0;
        for (unsigned int x = 1; x + 1 < width; ++x) {
            const unsigned int left = x - 1;
            const unsigned int right = x + 1;
            const unsigned int outOffset = x * 3;
            const uint8_t center = current[x];
            uint8_t red, green, blue;

            if (evenRow && ((x & 1U) == 0)) {
                red = center;
                const unsigned int axial = current[left] + current[right] +
                                           above[x] + below[x];
                const unsigned int diagonal = above[left] + above[right] +
                                              below[left] + below[right];
                green = static_cast<uint8_t>((axial + 2U) / 4U);
                blue = static_cast<uint8_t>((diagonal + 2U) / 4U);
            } else if (!evenRow && ((x & 1U) != 0)) {
                blue = center;
                const unsigned int axial = current[left] + current[right] +
                                           above[x] + below[x];
                const unsigned int diagonal = above[left] + above[right] +
                                              below[left] + below[right];
                green = static_cast<uint8_t>((axial + 2U) / 4U);
                red = static_cast<uint8_t>((diagonal + 2U) / 4U);
            } else if (evenRow) {
                green = center;
                red = static_cast<uint8_t>(
                    (static_cast<unsigned int>(current[left]) + current[right] + 1U) / 2U);
                blue = static_cast<uint8_t>(
                    (static_cast<unsigned int>(above[x]) + below[x] + 1U) / 2U);
            } else {
                green = center;
                blue = static_cast<uint8_t>(
                    (static_cast<unsigned int>(current[left]) + current[right] + 1U) / 2U);
                red = static_cast<uint8_t>(
                    (static_cast<unsigned int>(above[x]) + below[x] + 1U) / 2U);
            }

            out[outOffset] = red;
            out[outOffset + 1] = green;
            out[outOffset + 2] = blue;
        }
        writeBorderPixel(width - 1, y, out);
    }
    return true;
}

static bool demosaicRggbBilinear(const std::vector<uint8_t> &bayer,
                                 unsigned int width,
                                 unsigned int height,
                                 uint8_t *rgb,
                                 size_t rgbStride)
{
    if (bayer.size() != static_cast<size_t>(width) * height ||
        !rgb || width < 2 || height < 2 ||
        rgbStride < static_cast<size_t>(width) * 3)
        return false;

    return demosaicRggbBilinearRowsReference(
        bayer, width, height, rgb, rgbStride, 0, height);
}

static bool demosaicRggbBilinearParallel(const std::vector<uint8_t> &bayer,
                                         unsigned int width,
                                         unsigned int height,
                                         uint8_t *rgb,
                                         size_t rgbStride,
                                         ISPWorkerPool &workers)
{
    if (bayer.size() != static_cast<size_t>(width) * height ||
        !rgb || width < 2 || height < 2 ||
        rgbStride < static_cast<size_t>(width) * 3)
        return false;

    workers.parallelForRows(
        height,
        [&bayer, width, height, rgb, rgbStride](
            unsigned int firstRow, unsigned int endRow) {
            demosaicRggbBilinearRowsOptimized(
                bayer, width, height, rgb, rgbStride, firstRow, endRow);
        });
    return true;
}

/*
 * Small algorithm self-test using a constant RGB field. This isolates the
 * Bayer pattern and demosaicing logic from camera input and BLC.
 */
static bool runDemosaicSelfTest()
{
    constexpr unsigned int testWidth = 8;
    constexpr unsigned int testHeight = 8;
    constexpr size_t testRgbStride = testWidth * 3;
    constexpr uint8_t testRed = 200;
    constexpr uint8_t testGreen = 100;
    constexpr uint8_t testBlue = 40;

    std::vector<uint8_t> inputRgb(testRgbStride * testHeight);
    for (unsigned int y = 0; y < testHeight; ++y) {
        for (unsigned int x = 0; x < testWidth; ++x) {
            const size_t p = static_cast<size_t>(y) * testRgbStride + x * 3;
            inputRgb[p + 0] = testRed;
            inputRgb[p + 1] = testGreen;
            inputRgb[p + 2] = testBlue;
        }
    }

    std::vector<uint8_t> testBayer;
    std::vector<uint8_t> outputRgb(testRgbStride * testHeight);
    std::vector<uint8_t> parallelOutputRgb(testRgbStride * testHeight);

    if (!rgb24ToRggb8(inputRgb.data(), testWidth, testHeight,
                      testRgbStride, testBayer) ||
        !demosaicRggbBilinear(testBayer, testWidth, testHeight,
                              outputRgb.data(), testRgbStride)) {
        std::cerr << "Demosaic self-test: conversion function failed\n";
        return false;
    }

    // Compare the worker-pool implementation against the serial reference.
    ISPWorkerPool testWorkers(4);
    if (!demosaicRggbBilinearParallel(
            testBayer, testWidth, testHeight,
            parallelOutputRgb.data(), testRgbStride, testWorkers) ||
        parallelOutputRgb != outputRgb) {
        std::cerr << "Demosaic self-test: parallel output differs from serial output\n";
        return false;
    }

    // Verify the RGGB sampling pattern explicitly at the first 2x2 block.
    const uint8_t expectedBayer[4] = {
        testRed, testGreen,
        testGreen, testBlue
    };
    const uint8_t actualBayer[4] = {
        testBayer[0], testBayer[1],
        testBayer[testWidth], testBayer[testWidth + 1]
    };

    for (unsigned int i = 0; i < 4; ++i) {
        if (actualBayer[i] != expectedBayer[i]) {
            std::cerr << "Demosaic self-test: RGGB pattern mismatch at "
                      << i << ", expected "
                      << static_cast<unsigned int>(expectedBayer[i])
                      << ", got "
                      << static_cast<unsigned int>(actualBayer[i]) << '\n';
            return false;
        }
    }

    // Every output pixel, including image borders, should reconstruct the
    // original constant colour exactly.
    for (unsigned int y = 0; y < testHeight; ++y) {
        for (unsigned int x = 0; x < testWidth; ++x) {
            const size_t p = static_cast<size_t>(y) * testRgbStride + x * 3;
            if (outputRgb[p] != testRed ||
                outputRgb[p + 1] != testGreen ||
                outputRgb[p + 2] != testBlue) {
                std::cerr << "Demosaic self-test: RGB mismatch at ("
                          << x << ", " << y << "), got ("
                          << static_cast<unsigned int>(outputRgb[p]) << ", "
                          << static_cast<unsigned int>(outputRgb[p + 1]) << ", "
                          << static_cast<unsigned int>(outputRgb[p + 2])
                          << "), expected ("
                          << static_cast<unsigned int>(testRed) << ", "
                          << static_cast<unsigned int>(testGreen) << ", "
                          << static_cast<unsigned int>(testBlue) << ")\n";
                return false;
            }
        }
    }

    // Non-constant, odd-sized patterned input exercises CFA parity, image
    // edges, worker row splits and padded output stride against the reference.
    constexpr unsigned int patternWidth = 19;
    constexpr unsigned int patternHeight = 13;
    constexpr size_t patternStride = patternWidth * 3 + 7;
    std::vector<uint8_t> patternBayer(patternWidth * patternHeight);
    for (size_t i = 0; i < patternBayer.size(); ++i)
        patternBayer[i] = static_cast<uint8_t>((i * 37U + (i / patternWidth) * 11U) & 0xffU);
    std::vector<uint8_t> patternReference(patternStride * patternHeight, 0xA5);
    std::vector<uint8_t> patternOptimized = patternReference;
    if (!demosaicRggbBilinear(patternBayer, patternWidth, patternHeight,
                              patternReference.data(), patternStride) ||
        !demosaicRggbBilinearParallel(patternBayer, patternWidth, patternHeight,
                                      patternOptimized.data(), patternStride,
                                      testWorkers) ||
        patternReference != patternOptimized) {
        std::cerr << "Demosaic self-test: optimized path differs from reference\n";
        return false;
    }

    std::cout << "Demosaic self-test: PASS (8x8 RGGB, RGB="
              << static_cast<unsigned int>(testRed) << ","
              << static_cast<unsigned int>(testGreen) << ","
              << static_cast<unsigned int>(testBlue)
              << "; all pixels including borders)\n";
    return true;
}

static bool runAwbSelfTest()
{
    constexpr unsigned int testWidth = 8;
    constexpr unsigned int testHeight = 8;
    constexpr size_t testStride = testWidth * 3;
    constexpr uint8_t testRed = 160;
    constexpr uint8_t testGreen = 120;
    constexpr uint8_t testBlue = 80;
    constexpr uint8_t blackLevel = 16;

    std::vector<uint8_t> input(testStride * testHeight);
    for (unsigned int y = 0; y < testHeight; ++y) {
        for (unsigned int x = 0; x < testWidth; ++x) {
            const size_t p = static_cast<size_t>(y) * testStride + x * 3;
            input[p] = testRed;
            input[p + 1] = testGreen;
            input[p + 2] = testBlue;
        }
    }

    std::vector<uint8_t> serialBayer;
    std::vector<uint8_t> fusedBayer;
    std::vector<uint8_t> output(testStride * testHeight);
    std::vector<uint8_t> blcSnapshot;
    std::vector<AwbPartialStatistics> partials(4);
    AwbGains serialGains{};
    AwbGains fusedGains{};
    ISPWorkerPool testWorkers(4);
    if (!rgb24ToRggb8(input.data(), testWidth, testHeight, testStride,
                      serialBayer))
        return false;
    fusedBayer = serialBayer;
    applyBlackLevel(serialBayer, blackLevel);

    if (!applyGrayWorldAwb(serialBayer, testWidth, testHeight, serialGains) ||
        !applyBlackLevelAndGrayWorldAwbParallel(
            fusedBayer, testWidth, testHeight, blackLevel, fusedGains,
            testWorkers, partials, &blcSnapshot))
        return false;

    if (serialGains.red != fusedGains.red ||
        serialGains.green != fusedGains.green ||
        serialGains.blue != fusedGains.blue ||
        serialBayer != fusedBayer) {
        std::cerr << "Fused BLC/AWB self-test: output differs from separate reference\n";
        return false;
    }
    // The fused function must also preserve the BLC-only diagnostic image.
    std::vector<uint8_t> expectedBlc;
    if (!rgb24ToRggb8(input.data(), testWidth, testHeight, testStride,
                      expectedBlc))
        return false;
    applyBlackLevel(expectedBlc, blackLevel);
    if (expectedBlc != blcSnapshot) {
        std::cerr << "Fused BLC/AWB self-test: BLC diagnostic image mismatch\n";
        return false;
    }

    // A varying input catches channel reduction, clipping and rounding cases
    // that a constant-colour test alone would not exercise.
    constexpr unsigned int variedWidth = 30;
    constexpr unsigned int variedHeight = 18;
    std::vector<uint8_t> variedRaw(variedWidth * variedHeight);
    for (size_t i = 0; i < variedRaw.size(); ++i)
        variedRaw[i] = static_cast<uint8_t>((i * 73U + (i / variedWidth) * 29U + 7U) & 0xffU);
    std::vector<uint8_t> variedReference = variedRaw;
    std::vector<uint8_t> variedFused = variedRaw;
    std::vector<uint8_t> variedBlc;
    applyBlackLevel(variedReference, blackLevel);
    AwbGains variedReferenceGains{};
    AwbGains variedFusedGains{};
    if (!applyGrayWorldAwb(variedReference, variedWidth, variedHeight,
                           variedReferenceGains) ||
        !applyBlackLevelAndGrayWorldAwbParallel(
            variedFused, variedWidth, variedHeight, blackLevel,
            variedFusedGains, testWorkers, partials, &variedBlc) ||
        variedReference != variedFused ||
        variedReferenceGains.red != variedFusedGains.red ||
        variedReferenceGains.green != variedFusedGains.green ||
        variedReferenceGains.blue != variedFusedGains.blue) {
        std::cerr << "Fused BLC/AWB self-test: varied-input output differs from reference\n";
        return false;
    }

    if (!demosaicRggbBilinear(fusedBayer, testWidth, testHeight,
                              output.data(), testStride))
        return false;
    const AwbGains &gains = fusedGains;

    // After BLC the channels are 144, 104 and 64. Gray-world targets 104.
    for (unsigned int y = 0; y < testHeight; ++y) {
        for (unsigned int x = 0; x < testWidth; ++x) {
            const size_t p = static_cast<size_t>(y) * testStride + x * 3;
            for (unsigned int c = 0; c < 3; ++c) {
                if (output[p + c] < 103 || output[p + c] > 105) {
                    std::cerr << "AWB self-test: pixel (" << x << ", " << y
                              << ") channel " << c << " expected 104 +/- 1, got "
                              << static_cast<unsigned int>(output[p + c]) << '\n';
                    return false;
                }
            }
        }
    }

    std::cout << "Fused BLC/AWB self-test: PASS (matches separate reference; "
              << "BLC diagnostic preserved; 8x8 colour cast corrected; gains R="
              << gains.red << " G=" << gains.green << " B=" << gains.blue
              << ")\n";
    return true;
}


/* Demonstration CCM; near-identity and not sensor-calibrated. */
static constexpr double kColourCorrectionMatrix[3][3] = {
    { 1.05, -0.03, -0.02 },
    { -0.02, 1.04, -0.02 },
    { -0.03, -0.01, 1.04 }
};

/*
 * Double-precision CCM reference implementation used by startup self-tests.
 * The runtime pipeline uses the Q22 fixed-point fused CCM/gamma path below.
 */
static void applyColourCorrectionMatrixRows(uint8_t *rgb,
                                            unsigned int width,
                                            size_t rgbStride,
                                            unsigned int firstRow,
                                            unsigned int endRow)
{
    const auto &matrix = kColourCorrectionMatrix;

    for (unsigned int y = firstRow; y < endRow; ++y) {
        uint8_t *row = rgb + static_cast<size_t>(y) * rgbStride;
        for (unsigned int x = 0; x < width; ++x) {
            uint8_t *pixel = row + static_cast<size_t>(x) * 3;
            const double r = pixel[0];
            const double g = pixel[1];
            const double b = pixel[2];

            const double correctedR = matrix[0][0] * r +
                                      matrix[0][1] * g +
                                      matrix[0][2] * b;
            const double correctedG = matrix[1][0] * r +
                                      matrix[1][1] * g +
                                      matrix[1][2] * b;
            const double correctedB = matrix[2][0] * r +
                                      matrix[2][1] * g +
                                      matrix[2][2] * b;

            auto clampToByte = [](double value) -> uint8_t {
                if (value <= 0.0) return 0;
                if (value >= 255.0) return 255;
                return static_cast<uint8_t>(value + 0.5);
            };

            pixel[0] = clampToByte(correctedR);
            pixel[1] = clampToByte(correctedG);
            pixel[2] = clampToByte(correctedB);
        }
    }
}

static bool applyColourCorrectionMatrix(uint8_t *rgb,
                                        unsigned int width,
                                        unsigned int height,
                                        size_t rgbStride)
{
    if (!rgb || width == 0 || height == 0 ||
        rgbStride < static_cast<size_t>(width) * 3)
        return false;

    applyColourCorrectionMatrixRows(rgb, width, rgbStride, 0, height);
    return true;
}

static bool applyColourCorrectionMatrixParallel(uint8_t *rgb,
                                                unsigned int width,
                                                unsigned int height,
                                                size_t rgbStride,
                                                ISPWorkerPool &workers)
{
    if (!rgb || width == 0 || height == 0 ||
        rgbStride < static_cast<size_t>(width) * 3)
        return false;

    workers.parallelForRows(height,
        [rgb, width, rgbStride](unsigned int firstRow, unsigned int endRow) {
            applyColourCorrectionMatrixRows(
                rgb, width, rgbStride, firstRow, endRow);
        });
    return true;
}

static bool runCcmSelfTest()
{
    constexpr unsigned int width = 2;
    constexpr unsigned int height = 2;
    constexpr size_t stride = width * 3;
    // Neutral gray should remain neutral because each matrix row sums to 1.
    std::vector<uint8_t> neutral(stride * height, 128);
    if (!applyColourCorrectionMatrix(neutral.data(), width, height, stride))
        return false;

    for (size_t i = 0; i < neutral.size(); ++i) {
        if (neutral[i] != 128) {
            std::cerr << "CCM self-test: neutral gray changed at byte "
                      << i << " to " << static_cast<unsigned int>(neutral[i])
                      << '\n';
            return false;
        }
    }

    // Check a known non-neutral RGB sample against the matrix calculation.
    std::vector<uint8_t> sample(stride * height, 0);
    for (size_t i = 0; i < sample.size(); i += 3) {
        sample[i] = 100;
        sample[i + 1] = 120;
        sample[i + 2] = 140;
    }
    if (!applyColourCorrectionMatrix(sample.data(), width, height, stride))
        return false;

    // Expected rounded result: (99, 120, 141).
    for (size_t i = 0; i < sample.size(); i += 3) {
        if (sample[i] != 99 || sample[i + 1] != 120 || sample[i + 2] != 141) {
            std::cerr << "CCM self-test: expected (99,120,141), got ("
                      << static_cast<unsigned int>(sample[i]) << ","
                      << static_cast<unsigned int>(sample[i + 1]) << ","
                      << static_cast<unsigned int>(sample[i + 2]) << ")\n";
            return false;
        }
    }

    // Verify that the worker-pool implementation is byte-identical to the
    // serial reference across a multi-row image, including uneven row splits.
    constexpr unsigned int parallelWidth = 17;
    constexpr unsigned int parallelHeight = 11;
    constexpr size_t parallelStride = parallelWidth * 3 + 5;
    std::vector<uint8_t> serial(parallelStride * parallelHeight, 0xA5);
    for (unsigned int y = 0; y < parallelHeight; ++y) {
        for (unsigned int x = 0; x < parallelWidth; ++x) {
            const size_t p = static_cast<size_t>(y) * parallelStride + x * 3;
            serial[p] = static_cast<uint8_t>((x * 13 + y * 7) & 0xff);
            serial[p + 1] = static_cast<uint8_t>((x * 3 + y * 19) & 0xff);
            serial[p + 2] = static_cast<uint8_t>((x * 23 + y * 5) & 0xff);
        }
    }
    std::vector<uint8_t> parallel = serial;
    if (!applyColourCorrectionMatrix(
            serial.data(), parallelWidth, parallelHeight, parallelStride))
        return false;
    ISPWorkerPool testWorkers(4);
    if (!applyColourCorrectionMatrixParallel(
            parallel.data(), parallelWidth, parallelHeight,
            parallelStride, testWorkers) || parallel != serial) {
        std::cerr << "CCM self-test: parallel output differs from serial output\n";
        return false;
    }

    std::cout << "CCM self-test: PASS (neutral gray preserved; "
              << "known RGB sample corrected; 4-worker output matches serial)\n";
    return true;
}


/*
 * Apply a display-oriented gamma encoding using a 256-entry lookup table.
 * The input is treated as normalized linear RGB and encoded with gamma 2.2.
 * This is a demonstration transfer function, not a sensor/display calibration.
 */
static const std::array<uint8_t, 256> &gammaLut()
{
    static const std::array<uint8_t, 256> lut = [] {
        std::array<uint8_t, 256> values{};
        constexpr double kEncodingExponent = 1.0 / 2.2;
        for (unsigned int i = 0; i < values.size(); ++i) {
            const double normalized = static_cast<double>(i) / 255.0;
            const double encoded = 255.0 * std::pow(normalized, kEncodingExponent);
            values[i] = static_cast<uint8_t>(encoded + 0.5);
        }
        return values;
    }();
    return lut;
}

static bool applyGammaCorrection(uint8_t *rgb,
                                 unsigned int width,
                                 unsigned int height,
                                 size_t rgbStride)
{
    if (!rgb || width == 0 || height == 0 ||
        rgbStride < static_cast<size_t>(width) * 3)
        return false;

    const auto &lut = gammaLut();
    for (unsigned int y = 0; y < height; ++y) {
        uint8_t *row = rgb + static_cast<size_t>(y) * rgbStride;
        for (unsigned int x = 0; x < width * 3U; ++x)
            row[x] = lut[row[x]];
    }
    return true;
}

/*
 * Fixed-point representation of the demonstration CCM.
 * Coefficients are rounded to Q22 (1.0 == 1 << 22). The largest possible
 * absolute row accumulation for 8-bit RGB is below 1.18 billion, so signed
 * 32-bit accumulators are safe for this matrix. Re-check this bound if the
 * matrix or input bit depth changes.
 *
 * This is a near-identity demonstration matrix, not a sensor-calibrated CCM.
 */
static constexpr unsigned int kCcmFractionBits = 22;
static constexpr int32_t kCcmScale = 1 << kCcmFractionBits;
static constexpr int32_t kCcmHalfScale = kCcmScale / 2;
static constexpr int32_t kFixedPointColourCorrectionMatrix[3][3] = {
    { 4404019, -125829, -83886  },
    { -83886,  4362076, -83886  },
    { -125829, -41943, 4362076 }
};
constexpr int64_t kMaxAbsCcmAccumulator =
    255LL * (4404019LL + 125829LL + 83886LL);
static_assert(kMaxAbsCcmAccumulator <
              std::numeric_limits<int32_t>::max(),
              "Q22 CCM coefficients exceed signed 32-bit accumulator range");

static inline uint8_t clampFixedCcmToByte(int32_t accumulator)
{
    if (accumulator <= 0)
        return 0;
    if (accumulator >= 255 * kCcmScale)
        return 255;

    // Positive values: add half an LSB before shifting for round-to-nearest.
    return static_cast<uint8_t>(
        (accumulator + kCcmHalfScale) >> kCcmFractionBits);
}

/*
 * Fused Q22 fixed-point CCM + gamma pass. Every pixel is read once, corrected
 * with integer multiply-accumulates, optionally snapshotted after CCM, then
 * passed through the gamma LUT before being written back. The optional
 * snapshot preserves the post-CCM/pre-gamma diagnostic image.
 */
static void applyCcmGammaRows(uint8_t *rgb,
                              unsigned int width,
                              size_t rgbStride,
                              unsigned int firstRow,
                              unsigned int endRow,
                              const std::array<uint8_t, 256> &lut,
                              uint8_t *ccmSnapshot,
                              size_t snapshotStride)
{
    const auto &matrix = kFixedPointColourCorrectionMatrix;
    for (unsigned int y = firstRow; y < endRow; ++y) {
        uint8_t *row = rgb + static_cast<size_t>(y) * rgbStride;
        uint8_t *snapshotRow = ccmSnapshot
            ? ccmSnapshot + static_cast<size_t>(y) * snapshotStride : nullptr;
        for (unsigned int x = 0; x < width; ++x) {
            const size_t offset = static_cast<size_t>(x) * 3;
            uint8_t *pixel = row + offset;
            const int32_t r = pixel[0];
            const int32_t g = pixel[1];
            const int32_t b = pixel[2];

            const int32_t correctedR = matrix[0][0] * r +
                                       matrix[0][1] * g +
                                       matrix[0][2] * b;
            const int32_t correctedG = matrix[1][0] * r +
                                       matrix[1][1] * g +
                                       matrix[1][2] * b;
            const int32_t correctedB = matrix[2][0] * r +
                                       matrix[2][1] * g +
                                       matrix[2][2] * b;

            const uint8_t ccmR = clampFixedCcmToByte(correctedR);
            const uint8_t ccmG = clampFixedCcmToByte(correctedG);
            const uint8_t ccmB = clampFixedCcmToByte(correctedB);

            // Preserve post-CCM/pre-gamma values for the diagnostic snapshot.
            if (snapshotRow) {
                snapshotRow[offset] = ccmR;
                snapshotRow[offset + 1] = ccmG;
                snapshotRow[offset + 2] = ccmB;
            }

            // Apply gamma immediately, avoiding a second full RGB traversal.
            pixel[0] = lut[ccmR];
            pixel[1] = lut[ccmG];
            pixel[2] = lut[ccmB];
        }
    }
}

static bool applyCcmGammaParallel(uint8_t *rgb,
                                  unsigned int width,
                                  unsigned int height,
                                  size_t rgbStride,
                                  ISPWorkerPool &workers,
                                  std::vector<uint8_t> *ccmSnapshot = nullptr)
{
    if (!rgb || width == 0 || height == 0 ||
        rgbStride < static_cast<size_t>(width) * 3)
        return false;

    if (ccmSnapshot)
        ccmSnapshot->resize(rgbStride * height);
    const auto &lut = gammaLut();
    uint8_t *snapshotData = ccmSnapshot ? ccmSnapshot->data() : nullptr;
    workers.parallelForRows(
        height,
        [rgb, width, rgbStride, &lut, snapshotData](
            unsigned int firstRow, unsigned int endRow) {
            applyCcmGammaRows(rgb, width, rgbStride, firstRow, endRow,
                              lut, snapshotData, rgbStride);
        });
    return true;
}

static bool runCcmGammaSelfTest()
{
    constexpr unsigned int width = 257;
    constexpr unsigned int height = 193;
    constexpr size_t stride = width * 3 + 11;
    std::vector<uint8_t> input(stride * height, 0xCD);
    uint32_t randomState = 0x13579BDFU;
    for (unsigned int y = 0; y < height; ++y) {
        for (unsigned int x = 0; x < width; ++x) {
            const size_t p = static_cast<size_t>(y) * stride + x * 3;
            // Deterministic varied RGB test data, including all byte ranges.
            randomState = randomState * 1664525U + 1013904223U;
            input[p] = static_cast<uint8_t>(randomState >> 24);
            randomState = randomState * 1664525U + 1013904223U;
            input[p + 1] = static_cast<uint8_t>(randomState >> 24);
            randomState = randomState * 1664525U + 1013904223U;
            input[p + 2] = static_cast<uint8_t>(randomState >> 24);
        }
    }

    // Separate double-precision CCM + gamma reference.
    std::vector<uint8_t> ccmReference = input;
    std::vector<uint8_t> referenceOutput = input;
    if (!applyColourCorrectionMatrix(
            ccmReference.data(), width, height, stride))
        return false;
    referenceOutput = ccmReference;
    if (!applyGammaCorrection(
            referenceOutput.data(), width, height, stride))
        return false;

    // Runtime fixed-point fused implementation, including the optional
    // post-CCM/pre-gamma diagnostic snapshot.
    std::vector<uint8_t> fused = input;
    std::vector<uint8_t> ccmSnapshot;
    ISPWorkerPool testWorkers(4);
    if (!applyCcmGammaParallel(fused.data(), width, height, stride,
                               testWorkers, &ccmSnapshot)) {
        std::cerr << "Fixed-point CCM/Gamma self-test: processing failed\n";
        return false;
    }

    // Quantization is assessed at the CCM output, before gamma. Gamma is
    // nonlinear and can magnify a one-DN CCM difference near black, so the
    // final fused gamma output is checked against the LUT applied to its own
    // snapshot, while its difference from the double reference is reported.
    unsigned int differingCcmChannels = 0;
    unsigned int maximumCcmError = 0;
    unsigned int maximumGammaError = 0;
    unsigned int differingGammaChannels = 0;
    const auto &lut = gammaLut();

    if (ccmSnapshot.size() != stride * height)
        return false;

    for (unsigned int y = 0; y < height; ++y) {
        for (unsigned int x = 0; x < width * 3U; ++x) {
            const size_t p = static_cast<size_t>(y) * stride + x;
            const unsigned int fixedCcm = ccmSnapshot[p];
            const unsigned int doubleCcm = ccmReference[p];
            const unsigned int ccmError = fixedCcm > doubleCcm
                ? fixedCcm - doubleCcm : doubleCcm - fixedCcm;
            if (ccmError != 0)
                ++differingCcmChannels;
            maximumCcmError = std::max(maximumCcmError, ccmError);
            if (ccmError > 1) {
                std::cerr << "Fixed-point CCM/Gamma self-test: CCM error "
                          << "exceeds one DN at byte " << p << " (fixed="
                          << fixedCcm << ", reference=" << doubleCcm << ")\n";
                return false;
            }

            const uint8_t expectedFused = lut[ccmSnapshot[p]];
            if (fused[p] != expectedFused) {
                std::cerr << "Fixed-point CCM/Gamma self-test: fused gamma "
                          << "does not match LUT at byte " << p << '\n';
                return false;
            }

            const unsigned int referenceGamma = referenceOutput[p];
            const unsigned int gammaError = fused[p] > referenceGamma
                ? fused[p] - referenceGamma : referenceGamma - fused[p];
            if (gammaError != 0)
                ++differingGammaChannels;
            maximumGammaError = std::max(maximumGammaError, gammaError);
        }
    }

    std::cout << "Fixed-point CCM/Gamma self-test: PASS (Q22 fixed-point; "
              << "CCM max error=" << maximumCcmError << " DN, differing CCM "
              << "channels=" << differingCcmChannels
              << "; fused gamma matches LUT exactly; max final-output delta="
              << maximumGammaError << " DN, differing output channels="
              << differingGammaChannels << ")\n";
    return true;
}

static bool runGammaSelfTest()
{
    // Check representative values against gamma-2.2 reference values.
    constexpr std::array<unsigned int, 5> inputs = { 0, 32, 64, 128, 255 };
    constexpr std::array<unsigned int, 5> expected = { 0, 99, 136, 186, 255 };
    const auto &lut = gammaLut();

    for (size_t i = 0; i < inputs.size(); ++i) {
        if (lut[inputs[i]] != expected[i]) {
            std::cerr << "Gamma self-test: input " << inputs[i]
                      << " expected " << expected[i] << " got "
                      << static_cast<unsigned int>(lut[inputs[i]]) << '\n';
            return false;
        }
    }

    // The transfer function must be monotonic and preserve both endpoints.
    if (lut.front() != 0 || lut.back() != 255)
        return false;
    for (size_t i = 1; i < lut.size(); ++i) {
        if (lut[i] < lut[i - 1]) {
            std::cerr << "Gamma self-test: LUT is not monotonic at " << i << '\n';
            return false;
        }
    }

    std::cout << "Gamma self-test: PASS (gamma 2.2 LUT reference values, "
              << "monotonicity and endpoints)\n";
    return true;
}

/*
 * Report the controls advertised by the selected libcamera camera.
 * ControlInfoMap is the authoritative capability list for this camera.
 */
static void dumpCameraControls(const ControlInfoMap &controls)
{
    std::cout << "\nCamera control capabilities\n";
    std::cout << "---------------------------\n";

    if (controls.empty()) {
        std::cout << "No controls advertised by this camera.\n";
        return;
    }

    for (const auto &entry : controls) {
        const ControlId *id = entry.first;
        const ControlInfo &info = entry.second;

        if (!id)
            continue;

        std::cout << id->name() << ": " << info.toString() << '\n';
    }

    std::cout << "Total advertised controls: " << controls.size() << "\n\n";
}

/*
 * Configure only controls advertised by this camera. The QEMU virtual
 * pipeline reports FrameDurationLimits in the range 16666..33333 us.
 * Requesting {33333, 33333} selects a 30 FPS frame duration.
 * Other controls (AE/AWB/exposure/gain/brightness/contrast) are deliberately
 * not set unless a future camera advertises them and their semantics are
 * handled explicitly.
 */
static bool configureCameraControls(const std::shared_ptr<Camera> &camera,
                                    ControlList &startControls)
{
    if (!camera)
        return false;

    const ControlInfoMap &supported = camera->controls();
    const auto frameDuration = supported.find(&controls::FrameDurationLimits);
    if (frameDuration == supported.end()) {
        std::cout << "FrameDurationLimits: unsupported; keeping camera default\n";
        return true;
    }

    constexpr int64_t kFrameDurationUs = 33333;
    startControls.set(controls::FrameDurationLimits,
                      { kFrameDurationUs, kFrameDurationUs });
    std::cout << "Configured FrameDurationLimits: {"
              << kFrameDurationUs << ", " << kFrameDurationUs
              << "} us (approximately 30 FPS)\n";
    return true;
}


/*
 * A SIGUSR1 request is handled asynchronously by setting this flag only.
 * JPEG encoding and file I/O happen later in the normal capture thread.
 */
static volatile std::sig_atomic_t snapshotRequested = 0;
static volatile std::sig_atomic_t shutdownRequested = 0;

static void snapshotSignalHandler(int)
{
    snapshotRequested = 1;
}

static void shutdownSignalHandler(int)
{
    shutdownRequested = 1;
}

struct JpegErrorManager {
    jpeg_error_mgr base;
    jmp_buf jumpBuffer;
};

static void jpegErrorExit(j_common_ptr common)
{
    JpegErrorManager *error =
        reinterpret_cast<JpegErrorManager *>(common->err);
    longjmp(error->jumpBuffer, 1);
}

static bool saveJpeg(const char *path,
                     const uint8_t *rgb,
                     unsigned int width,
                     unsigned int height,
                     size_t rgbStride,
                     int quality = 90)
{
    if (!path || !rgb || width == 0 || height == 0 ||
        rgbStride < static_cast<size_t>(width) * 3)
        return false;

    FILE *output = std::fopen(path, "wb");
    if (!output) {
        std::cerr << "JPEG: cannot open " << path << ": "
                  << std::strerror(errno) << '\n';
        return false;
    }

    jpeg_compress_struct compressor{};
    JpegErrorManager error{};
    compressor.err = jpeg_std_error(&error.base);
    error.base.error_exit = jpegErrorExit;

    if (setjmp(error.jumpBuffer)) {
        jpeg_destroy_compress(&compressor);
        std::fclose(output);
        std::cerr << "JPEG: encoding failed for " << path << '\n';
        return false;
    }

    jpeg_create_compress(&compressor);
    jpeg_stdio_dest(&compressor, output);

    compressor.image_width = width;
    compressor.image_height = height;
    compressor.input_components = 3;
    compressor.in_color_space = JCS_RGB;

    jpeg_set_defaults(&compressor);
    jpeg_set_quality(&compressor, quality, TRUE);
    jpeg_start_compress(&compressor, TRUE);

    while (compressor.next_scanline < compressor.image_height) {
        const uint8_t *row =
            rgb + static_cast<size_t>(compressor.next_scanline) * rgbStride;
        JSAMPROW scanline = const_cast<JSAMPROW>(row);
        jpeg_write_scanlines(&compressor, &scanline, 1);
    }

    jpeg_finish_compress(&compressor);
    jpeg_destroy_compress(&compressor);

    const bool writeOk = std::fclose(output) == 0;
    if (!writeOk)
        std::cerr << "JPEG: failed closing " << path << '\n';

    return writeOk;
}


static bool savePng(const char *path,
                    const uint8_t *rgb,
                    unsigned int width,
                    unsigned int height,
                    size_t rgbStride)
{
    if (!path || !rgb || width == 0 || height == 0 ||
        rgbStride < static_cast<size_t>(width) * 3 ||
        rgbStride > static_cast<size_t>(std::numeric_limits<png_int_32>::max()))
        return false;

    png_image image{};
    image.version = PNG_IMAGE_VERSION;
    image.width = width;
    image.height = height;
    image.format = PNG_FORMAT_RGB;

    const bool ok = png_image_write_to_file(
        &image, path, 0, rgb, static_cast<png_int_32>(rgbStride), nullptr);

    if (!ok) {
        std::cerr << "PNG: encoding failed for " << path << ": "
                  << image.message << '\n';
        png_image_free(&image);
    }
    return ok;
}

struct RtspPushTimings {
    bool active = false;
    double lockWaitMs = 0.0;
    double allocationMs = 0.0;
    double copyMs = 0.0;
    double pushMs = 0.0;
};

/*
 * MJPEG RTSP output. RGB data is wrapped in GstMemory without copying.
 * The caller-provided release callback returns the owning frame slot only
 * when the final GStreamer reference to the wrapped buffer is released.
 */
class RtspStreamer
{
    using BufferReleaseCallback = void (*)(void *);
    struct WrappedBufferContext {
        RtspStreamer *owner;
        BufferReleaseCallback releaseCallback;
        void *releaseData;
        std::chrono::steady_clock::time_point frameCompletedAt;
        std::chrono::steady_clock::time_point wrappedAt;
    };

public:
    RtspStreamer() = default;
    RtspStreamer(const RtspStreamer &) = delete;
    RtspStreamer &operator=(const RtspStreamer &) = delete;

    ~RtspStreamer() { stop(); }

    bool start(unsigned int width, unsigned int height)
    {
        if (running_)
            return true;

        width_ = width;
        height_ = height;
        gst_init(nullptr, nullptr);

        loop_ = g_main_loop_new(nullptr, FALSE);
        if (!loop_) {
            std::cerr << "RTSP: failed to create GLib main loop\n";
            return false;
        }

        server_ = gst_rtsp_server_new();
        if (!server_) {
            std::cerr << "RTSP: failed to create server\n";
            stop();
            return false;
        }
        g_object_set(server_, "service", "8554", nullptr);

        GstRTSPMountPoints *mounts =
            gst_rtsp_server_get_mount_points(server_);
        GstRTSPMediaFactory *factory = gst_rtsp_media_factory_new();
        if (!mounts || !factory) {
            std::cerr << "RTSP: failed to create mount points or factory\n";
            if (mounts) g_object_unref(mounts);
            if (factory) g_object_unref(factory);
            stop();
            return false;
        }

        const char *launch =
            "( appsrc name=source is-live=true format=time "
            "do-timestamp=true block=false "
            "! queue name=isp_rtsp_queue max-size-buffers=2 leaky=downstream "
            "! videoconvert name=isp_videoconvert n-threads=4 "
            // GStreamer colorimetry tuple: full range, BT.601 matrix/transfer,
            // SMPTE 170M primaries (full-range JPEG-style YCbCr).
            "! video/x-raw,format=I420,colorimetry=1:4:16:4 "
            "! jpegenc name=isp_jpeg_encoder quality=80 "
            "! rtpjpegpay name=pay0 pt=26 )";

        gst_rtsp_media_factory_set_launch(factory, launch);
        gst_rtsp_media_factory_set_shared(factory, TRUE);
        g_signal_connect(factory, "media-configure",
                         G_CALLBACK(onMediaConfigure), this);
        gst_rtsp_mount_points_add_factory(mounts, "/isp", factory);
        g_object_unref(mounts);

        attachId_ = gst_rtsp_server_attach(server_, nullptr);
        if (attachId_ == 0) {
            std::cerr << "RTSP: failed to attach server on port 8554\n";
            stop();
            return false;
        }

        loopThread_ = std::thread([this]() { g_main_loop_run(loop_); });
        running_ = true;
        std::cout << "RTSP MJPEG stream: rtsp://<qemu-ip>:8554/isp\n";
        return true;
    }

    bool pushFrame(const uint8_t *rgb, size_t size,
                   BufferReleaseCallback releaseCallback, void *releaseData,
                   std::chrono::steady_clock::time_point frameCompletedAt,
                   RtspPushTimings *timings = nullptr)
    {
        if (timings)
            *timings = {};
        if (!rgb || size == 0 || !releaseCallback || !releaseData)
            return false;

        const auto lockStarted = std::chrono::steady_clock::now();
        std::unique_lock<std::mutex> lock(sourceMutex_);
        if (timings)
            timings->lockWaitMs = elapsedMilliseconds(
                lockStarted, std::chrono::steady_clock::now());
        if (!appsrc_)
            return false;
        if (timings)
            timings->active = true;

        auto *context = new (std::nothrow) WrappedBufferContext{
            this, releaseCallback, releaseData, frameCompletedAt,
            std::chrono::steady_clock::now()};
        if (!context) {
            ++allocationFailures_;
            return false;
        }

        const auto allocationStarted = std::chrono::steady_clock::now();
        GstBuffer *buffer = gst_buffer_new_wrapped_full(
            GST_MEMORY_FLAG_READONLY,
            const_cast<uint8_t *>(rgb), size, 0, size,
            context, onWrappedBufferReleased);
        if (timings)
            timings->allocationMs = elapsedMilliseconds(
                allocationStarted, std::chrono::steady_clock::now());
        if (!buffer) {
            delete context;
            ++allocationFailures_;
            std::cerr << "RTSP: failed to wrap RGB frame memory\n";
            return false;
        }

        {
            std::lock_guard<std::mutex> statsLock(pipelineStatsMutex_);
            ++wrappedBuffersCreated_;
            ++wrappedBuffersOutstanding_;
            wrappedBuffersMaxOutstanding_ = std::max<uint64_t>(
                wrappedBuffersMaxOutstanding_, wrappedBuffersOutstanding_);
        }

        // No RGB copy: appsrc/GStreamer now owns the GstBuffer reference.
        // The wrapped-memory notify returns the frame slot after the last
        // downstream reference disappears, including error/flush paths.
        const auto pushStarted = std::chrono::steady_clock::now();
        const GstFlowReturn result = gst_app_src_push_buffer(appsrc_, buffer);
        if (timings)
            timings->pushMs = elapsedMilliseconds(
                pushStarted, std::chrono::steady_clock::now());
        if (result == GST_FLOW_OK) {
            ++framesSubmitted_;
        } else if (result != GST_FLOW_FLUSHING && result != GST_FLOW_EOS) {
            ++pushFailures_;
            std::cerr << "RTSP: appsrc push failed: "
                      << gst_flow_get_name(result) << '\n';
        }
        return true; // Ownership of releaseData moved to the GstBuffer.
    }

    void printStats(double elapsedSeconds) const
    {
        {
            std::lock_guard<std::mutex> lock(sourceMutex_);
            std::cout << "\nRTSP appsrc statistics\n"
                      << "Frames accepted by appsrc: " << framesSubmitted_ << '\n'
                      << "Allocation/wrap failures: " << allocationFailures_ << '\n'
                      << "Copy failures: 0 (RGB handoff is zero-copy)\n"
                      << "Push failures: " << pushFailures_ << '\n';
            if (elapsedSeconds > 0.0)
                std::cout << "Frames accepted by appsrc FPS: "
                          << framesSubmitted_ / elapsedSeconds << '\n';
        }
        {
            std::lock_guard<std::mutex> lock(pipelineStatsMutex_);
            guint currentLevel = queueCurrentLevel_;
            if (queueElement_)
                g_object_get(queueElement_, "current-level-buffers",
                             &currentLevel, nullptr);
            std::cout << "\nGStreamer queue diagnostics\n"
                      << "Queue buffers: in=" << queueBuffersIn_
                      << ", out=" << queueBuffersOut_ << '\n'
                      << "Queue overrun signals: " << queueOverruns_ << '\n'
                      << "Queue current level: " << currentLevel << " buffers\n"
                      << "Queue maximum observed level: " << queueMaxLevel_
                      << " buffers\n";
            if (elapsedSeconds > 0.0)
                std::cout << "Queue source-pad FPS: "
                          << queueBuffersOut_ / elapsedSeconds << '\n';

            std::cout << "\nJPEG encoder diagnostics\n"
                      << "JPEG encoder input frames: " << jpegInputFrames_ << '\n'
                      << "JPEG encoder output frames: " << jpegOutputFrames_ << '\n';
            if (elapsedSeconds > 0.0)
                std::cout << "JPEG encoder output throughput: "
                          << jpegOutputFrames_ / elapsedSeconds << " FPS\n";
            jpegEncodeTime_.print("jpegenc sink-to-src latency");

            std::cout << "\nRTP payloader diagnostics\n"
                      << "RTP payloader input JPEG frames: " << rtpPayInputFrames_ << '\n'
                      << "RTP payloader output packets: " << rtpPacketsOut_ << '\n'
                      << "RTP marker packets (completed frames): "
                      << rtpMarkerFramesOut_ << '\n'
                      << "RTP source probe callbacks: " << rtpProbeCallbacks_ << '\n'
                      << "RTP buffer-list callbacks: " << rtpBufferListCallbacks_ << '\n'
                      << "RTP buffers observed: " << rtpBuffersObserved_ << '\n'
                      << "RTP invalid/unmappable buffers: " << rtpInvalidBuffers_ << '\n';

            std::cout << "\nZero-copy RGB buffer lifetime\n"
                      << "Wrapped buffers created: " << wrappedBuffersCreated_ << '\n'
                      << "Wrapped buffers released: " << wrappedBuffersReleased_ << '\n'
                      << "Wrapped buffers outstanding: " << wrappedBuffersOutstanding_ << '\n'
                      << "Maximum outstanding wrapped buffers: "
                      << wrappedBuffersMaxOutstanding_ << '\n';
            wrappedBufferLifetime_.print("GStreamer RGB buffer lifetime");
            captureToGstRelease_.print(
                "Capture-completion-to-GStreamer-buffer-release latency");
            std::cout << "videoconvert timing pairs pending: "
                      << convertStartTimes_.size() << '\n'
                      << "JPEG timing pairs still pending: "
                      << jpegStartTimes_.size() << '\n';
        }
    }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lock(sourceMutex_);
            if (appsrc_) {
                gst_object_unref(appsrc_);
                appsrc_ = nullptr;
            }
        }

        if (loop_)
            g_main_loop_quit(loop_);
        if (loopThread_.joinable())
            loopThread_.join();

        if (attachId_ != 0) {
            g_source_remove(attachId_);
            attachId_ = 0;
        }
        {
            std::lock_guard<std::mutex> lock(pipelineStatsMutex_);
            if (queueElement_)
                g_object_get(queueElement_, "current-level-buffers",
                             &queueCurrentLevel_, nullptr);
        }
        if (server_) {
            g_object_unref(server_);
            server_ = nullptr;
        }
        // The frame pool outlives RtspStreamer::stop(). Do not let its owner
        // destroy the pool until every wrapped GstMemory has returned its slot.
        {
            std::unique_lock<std::mutex> lock(pipelineStatsMutex_);
            wrappedBuffersCondition_.wait(lock, [this] {
                return wrappedBuffersOutstanding_ == 0;
            });
            if (queueElement_) {
                gst_object_unref(queueElement_);
                queueElement_ = nullptr;
            }
        }
        if (loop_) {
            g_main_loop_unref(loop_);
            loop_ = nullptr;
        }
        attachId_ = 0;
        running_ = false;
    }

private:
    static void onWrappedBufferReleased(gpointer userData)
    {
        auto *context = static_cast<WrappedBufferContext *>(userData);
        RtspStreamer *self = context->owner;
        const auto releasedAt = std::chrono::steady_clock::now();
        const double lifetimeMs = elapsedMilliseconds(
            context->wrappedAt, releasedAt);
        const double captureToReleaseMs = elapsedMilliseconds(
            context->frameCompletedAt, releasedAt);
        {
            std::lock_guard<std::mutex> lock(self->pipelineStatsMutex_);
            ++self->wrappedBuffersReleased_;
            if (self->wrappedBuffersOutstanding_ > 0)
                --self->wrappedBuffersOutstanding_;
            self->wrappedBufferLifetime_.add(lifetimeMs);
            self->captureToGstRelease_.add(captureToReleaseMs);
            self->wrappedBuffersCondition_.notify_all();
        }
        // Release the frame slot last: no GStreamer reference can still read it.
        context->releaseCallback(context->releaseData);
        delete context;
    }

    static void onQueueOverrun(GstElement *queue, gpointer userData)
    {
        auto *self = static_cast<RtspStreamer *>(userData);
        std::lock_guard<std::mutex> lock(self->pipelineStatsMutex_);
        ++self->queueOverruns_;
        guint level = 0;
        g_object_get(queue, "current-level-buffers", &level, nullptr);
        self->queueCurrentLevel_ = level;
        self->queueMaxLevel_ = std::max<uint64_t>(self->queueMaxLevel_, level);
    }

    static void onMediaUnprepared(GstRTSPMedia *, gpointer userData)
    {
        auto *self = static_cast<RtspStreamer *>(userData);
        std::lock_guard<std::mutex> lock(self->sourceMutex_);
        if (self->appsrc_) {
            gst_object_unref(self->appsrc_);
            self->appsrc_ = nullptr;
        }
        {
            std::lock_guard<std::mutex> statsLock(self->pipelineStatsMutex_);
            self->probesInstalled_ = false;
            self->convertStartTimes_.clear();
            self->jpegStartTimes_.clear();
            if (self->queueElement_) {
                gst_object_unref(self->queueElement_);
                self->queueElement_ = nullptr;
            }
        }
    }

    static GstPadProbeReturn onQueueSink(GstPad *, GstPadProbeInfo *,
                                         gpointer userData)
    {
        auto *self = static_cast<RtspStreamer *>(userData);
        std::lock_guard<std::mutex> lock(self->pipelineStatsMutex_);
        ++self->queueBuffersIn_;
        if (self->queueElement_) {
            guint level = 0;
            g_object_get(self->queueElement_, "current-level-buffers",
                         &level, nullptr);
            self->queueCurrentLevel_ = level;
            self->queueMaxLevel_ = std::max<uint64_t>(self->queueMaxLevel_, level);
        }
        return GST_PAD_PROBE_OK;
    }

    static GstPadProbeReturn onQueueSource(GstPad *, GstPadProbeInfo *,
                                           gpointer userData)
    {
        auto *self = static_cast<RtspStreamer *>(userData);
        std::lock_guard<std::mutex> lock(self->pipelineStatsMutex_);
        ++self->queueBuffersOut_;
        if (self->queueElement_) {
            guint level = 0;
            g_object_get(self->queueElement_, "current-level-buffers",
                         &level, nullptr);
            self->queueCurrentLevel_ = level;
            self->queueMaxLevel_ = std::max<uint64_t>(self->queueMaxLevel_, level);
        }
        return GST_PAD_PROBE_OK;
    }

    static GstPadProbeReturn onConvertSink(GstPad *, GstPadProbeInfo *info,
                                           gpointer userData)
    {
        auto *self = static_cast<RtspStreamer *>(userData);
        GstBuffer *buffer = GST_PAD_PROBE_INFO_BUFFER(info);
        if (!buffer)
            return GST_PAD_PROBE_OK;
        const GstClockTime pts = GST_BUFFER_PTS(buffer);
        if (!GST_CLOCK_TIME_IS_VALID(pts))
            return GST_PAD_PROBE_OK;

        std::lock_guard<std::mutex> lock(self->pipelineStatsMutex_);
        if (self->convertStartTimes_.size() >= 256)
            self->convertStartTimes_.erase(self->convertStartTimes_.begin());
        self->convertStartTimes_[pts] = std::chrono::steady_clock::now();
        return GST_PAD_PROBE_OK;
    }

    static GstPadProbeReturn onConvertSource(GstPad *, GstPadProbeInfo *info,
                                             gpointer userData)
    {
        auto *self = static_cast<RtspStreamer *>(userData);
        GstBuffer *buffer = GST_PAD_PROBE_INFO_BUFFER(info);
        if (!buffer)
            return GST_PAD_PROBE_OK;
        const GstClockTime pts = GST_BUFFER_PTS(buffer);
        if (!GST_CLOCK_TIME_IS_VALID(pts))
            return GST_PAD_PROBE_OK;

        const auto completedAt = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(self->pipelineStatsMutex_);
        const auto it = self->convertStartTimes_.find(pts);
        if (it != self->convertStartTimes_.end()) {
            self->videoConvertTime_.add(elapsedMilliseconds(it->second,
                                                            completedAt));
            self->convertStartTimes_.erase(it);
        }
        return GST_PAD_PROBE_OK;
    }

    static GstPadProbeReturn onJpegSink(GstPad *, GstPadProbeInfo *info,
                                        gpointer userData)
    {
        auto *self = static_cast<RtspStreamer *>(userData);
        GstBuffer *buffer = GST_PAD_PROBE_INFO_BUFFER(info);
        if (!buffer)
            return GST_PAD_PROBE_OK;
        const GstClockTime pts = GST_BUFFER_PTS(buffer);

        std::lock_guard<std::mutex> lock(self->pipelineStatsMutex_);
        ++self->jpegInputFrames_;
        if (!GST_CLOCK_TIME_IS_VALID(pts))
            return GST_PAD_PROBE_OK;
        if (self->jpegStartTimes_.size() >= 256)
            self->jpegStartTimes_.erase(self->jpegStartTimes_.begin());
        self->jpegStartTimes_[pts] = std::chrono::steady_clock::now();
        return GST_PAD_PROBE_OK;
    }

    static GstPadProbeReturn onJpegSource(GstPad *, GstPadProbeInfo *info,
                                          gpointer userData)
    {
        auto *self = static_cast<RtspStreamer *>(userData);
        GstBuffer *buffer = GST_PAD_PROBE_INFO_BUFFER(info);
        if (!buffer)
            return GST_PAD_PROBE_OK;
        const GstClockTime pts = GST_BUFFER_PTS(buffer);

        const auto completedAt = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(self->pipelineStatsMutex_);
        ++self->jpegOutputFrames_;
        if (!GST_CLOCK_TIME_IS_VALID(pts))
            return GST_PAD_PROBE_OK;
        const auto it = self->jpegStartTimes_.find(pts);
        if (it != self->jpegStartTimes_.end()) {
            self->jpegEncodeTime_.add(elapsedMilliseconds(it->second,
                                                          completedAt));
            self->jpegStartTimes_.erase(it);
        }
        return GST_PAD_PROBE_OK;
    }

    static GstPadProbeReturn onRtpPaySink(GstPad *, GstPadProbeInfo *,
                                          gpointer userData)
    {
        auto *self = static_cast<RtspStreamer *>(userData);
        std::lock_guard<std::mutex> lock(self->pipelineStatsMutex_);
        ++self->rtpPayInputFrames_;
        return GST_PAD_PROBE_OK;
    }

    static bool countRtpPacket(GstBuffer *buffer, uint64_t &packets,
                               uint64_t &markerPackets)
    {
        if (!buffer)
            return false;

        GstMapInfo map;
        if (!gst_buffer_map(buffer, &map, GST_MAP_READ))
            return false;

        // RTP fixed header byte 1 carries the marker bit in bit 7.
        // A valid RTP packet has at least the 12-byte fixed header.
        const bool validRtp = map.size >= 12 && (map.data[0] >> 6) == 2;
        if (validRtp) {
            ++packets;
            if ((map.data[1] & 0x80) != 0)
                ++markerPackets;
        }
        gst_buffer_unmap(buffer, &map);
        return validRtp;
    }

    static GstPadProbeReturn onRtpPaySource(GstPad *, GstPadProbeInfo *info,
                                            gpointer userData)
    {
        auto *self = static_cast<RtspStreamer *>(userData);
        uint64_t packets = 0;
        uint64_t markerPackets = 0;
        uint64_t buffersObserved = 0;
        uint64_t invalidBuffers = 0;
        bool isBufferList = false;

        const GstPadProbeType probeType = GST_PAD_PROBE_INFO_TYPE(info);
        if ((probeType & GST_PAD_PROBE_TYPE_BUFFER) != 0) {
            ++buffersObserved;
            if (!countRtpPacket(GST_PAD_PROBE_INFO_BUFFER(info), packets,
                                markerPackets))
                ++invalidBuffers;
        } else if ((probeType & GST_PAD_PROBE_TYPE_BUFFER_LIST) != 0) {
            isBufferList = true;
            GstBufferList *list = GST_PAD_PROBE_INFO_BUFFER_LIST(info);
            if (list) {
                const guint length = gst_buffer_list_length(list);
                buffersObserved = length;
                for (guint i = 0; i < length; ++i) {
                    if (!countRtpPacket(gst_buffer_list_get(list, i), packets,
                                        markerPackets))
                        ++invalidBuffers;
                }
            }
        }

        {
            std::lock_guard<std::mutex> lock(self->pipelineStatsMutex_);
            ++self->rtpProbeCallbacks_;
            if (isBufferList)
                ++self->rtpBufferListCallbacks_;
            self->rtpBuffersObserved_ += buffersObserved;
            self->rtpInvalidBuffers_ += invalidBuffers;
            self->rtpPacketsOut_ += packets;
            self->rtpMarkerFramesOut_ += markerPackets;
        }
        return GST_PAD_PROBE_OK;
    }

    void installPipelineProbes(GstElement *pipeline)
    {
        {
            std::lock_guard<std::mutex> lock(pipelineStatsMutex_);
            if (probesInstalled_)
                return;
            probesInstalled_ = true;
        }

        auto addProbe = [](GstElement *element, const char *padName,
                           GstPadProbeCallback callback, gpointer userData,
                           GstPadProbeType probeTypes) {
            if (!element)
                return false;
            GstPad *pad = gst_element_get_static_pad(element, padName);
            if (!pad)
                return false;
            const gulong id = gst_pad_add_probe(
                pad, probeTypes, callback, userData, nullptr);
            gst_object_unref(pad);
            return id != 0;
        };

        GstElement *queue = gst_bin_get_by_name_recurse_up(
            GST_BIN(pipeline), "isp_rtsp_queue");
        GstElement *convert = gst_bin_get_by_name_recurse_up(
            GST_BIN(pipeline), "isp_videoconvert");
        GstElement *jpeg = gst_bin_get_by_name_recurse_up(
            GST_BIN(pipeline), "isp_jpeg_encoder");
        GstElement *pay = gst_bin_get_by_name_recurse_up(
            GST_BIN(pipeline), "pay0");

        {
            std::lock_guard<std::mutex> lock(pipelineStatsMutex_);
            if (queueElement_)
                gst_object_unref(queueElement_);
            queueElement_ = queue ? GST_ELEMENT(gst_object_ref(queue)) : nullptr;
        }
        if (queue)
            g_signal_connect(queue, "overrun", G_CALLBACK(onQueueOverrun), this);

        const bool queueSinkOk = addProbe(queue, "sink", onQueueSink, this,
            GST_PAD_PROBE_TYPE_BUFFER);
        const bool queueSrcOk = addProbe(queue, "src", onQueueSource, this,
            GST_PAD_PROBE_TYPE_BUFFER);
        const bool convertSinkOk = addProbe(convert, "sink", onConvertSink, this,
            GST_PAD_PROBE_TYPE_BUFFER);
        const bool convertSrcOk = addProbe(convert, "src", onConvertSource, this,
            GST_PAD_PROBE_TYPE_BUFFER);
        const bool jpegSinkOk = addProbe(jpeg, "sink", onJpegSink, this,
            GST_PAD_PROBE_TYPE_BUFFER);
        const bool jpegSrcOk = addProbe(jpeg, "src", onJpegSource, this,
            GST_PAD_PROBE_TYPE_BUFFER);
        const bool paySinkOk = addProbe(pay, "sink", onRtpPaySink, this,
            GST_PAD_PROBE_TYPE_BUFFER);
        const bool paySrcOk = addProbe(pay, "src", onRtpPaySource, this,
            static_cast<GstPadProbeType>(GST_PAD_PROBE_TYPE_BUFFER |
                                         GST_PAD_PROBE_TYPE_BUFFER_LIST));

        if (queue)
            gst_object_unref(queue);
        if (convert)
            gst_object_unref(convert);
        if (jpeg)
            gst_object_unref(jpeg);
        if (pay)
            gst_object_unref(pay);

        if (!queueSinkOk || !queueSrcOk || !convertSinkOk || !convertSrcOk ||
            !jpegSinkOk || !jpegSrcOk || !paySinkOk || !paySrcOk) {
            std::cerr << "RTSP: warning: one or more GStreamer timing probes "
                         "could not be installed\n";
        }
    }

    static void onMediaConfigure(GstRTSPMediaFactory *,
                                 GstRTSPMedia *media,
                                 gpointer userData)
    {
        auto *self = static_cast<RtspStreamer *>(userData);
        GstElement *pipeline = gst_rtsp_media_get_element(media);
        if (!pipeline)
            return;

        GstElement *source =
            gst_bin_get_by_name_recurse_up(GST_BIN(pipeline), "source");
        if (!source) {
            std::cerr << "RTSP: appsrc element not found\n";
            gst_object_unref(pipeline);
            return;
        }

        self->installPipelineProbes(pipeline);

        GstCaps *caps = gst_caps_new_simple(
            "video/x-raw",
            "format", G_TYPE_STRING, "RGB",
            "colorimetry", G_TYPE_STRING, "sRGB",
            "width", G_TYPE_INT, static_cast<gint>(self->width_),
            "height", G_TYPE_INT, static_cast<gint>(self->height_),
            "framerate", GST_TYPE_FRACTION, 30, 1,
            nullptr);
        gst_app_src_set_caps(GST_APP_SRC(source), caps);
        gst_caps_unref(caps);

        const guint64 frameBytes =
            static_cast<guint64>(self->width_) * self->height_ * 3;
        g_object_set(source, "max-bytes", frameBytes * 2,
                     "block", FALSE, nullptr);

        {
            std::lock_guard<std::mutex> lock(self->sourceMutex_);
            if (self->appsrc_)
                gst_object_unref(self->appsrc_);
            self->appsrc_ = GST_APP_SRC(source); // retains get_by_name ref
            g_signal_connect(media, "unprepared",
                             G_CALLBACK(onMediaUnprepared), self);
        }
        gst_object_unref(pipeline);
    }

    unsigned int width_ = 0;
    unsigned int height_ = 0;
    GMainLoop *loop_ = nullptr;
    GstRTSPServer *server_ = nullptr;
    guint attachId_ = 0;
    std::thread loopThread_;
    mutable std::mutex sourceMutex_;
    GstAppSrc *appsrc_ = nullptr;
    uint64_t framesSubmitted_ = 0;
    uint64_t allocationFailures_ = 0;
    uint64_t copyFailures_ = 0;
    uint64_t pushFailures_ = 0;
    mutable std::mutex pipelineStatsMutex_;
    bool probesInstalled_ = false;
    uint64_t queueBuffersIn_ = 0;
    uint64_t queueBuffersOut_ = 0;
    uint64_t queueOverruns_ = 0;
    guint queueCurrentLevel_ = 0;
    uint64_t queueMaxLevel_ = 0;
    GstElement *queueElement_ = nullptr; // retained ref for level queries
    uint64_t jpegInputFrames_ = 0;
    uint64_t jpegOutputFrames_ = 0;
    uint64_t rtpPayInputFrames_ = 0;
    uint64_t rtpPacketsOut_ = 0;
    uint64_t rtpMarkerFramesOut_ = 0;
    uint64_t rtpProbeCallbacks_ = 0;
    uint64_t rtpBufferListCallbacks_ = 0;
    uint64_t rtpBuffersObserved_ = 0;
    uint64_t rtpInvalidBuffers_ = 0;
    uint64_t wrappedBuffersCreated_ = 0;
    uint64_t wrappedBuffersReleased_ = 0;
    uint64_t wrappedBuffersOutstanding_ = 0;
    uint64_t wrappedBuffersMaxOutstanding_ = 0;
    DurationStats wrappedBufferLifetime_;
    DurationStats captureToGstRelease_;
    std::condition_variable wrappedBuffersCondition_;
    std::unordered_map<GstClockTime,
        std::chrono::steady_clock::time_point> convertStartTimes_;
    std::unordered_map<GstClockTime,
        std::chrono::steady_clock::time_point> jpegStartTimes_;
    DurationStats videoConvertTime_;
    DurationStats jpegEncodeTime_;
    bool running_ = false;
};

struct FrameProcessingTimings {
    double nv12ToRgbMs = 0.0;
    double rgbToBayerMs = 0.0;
    double blcAwbMs = 0.0;
    double demosaicMs = 0.0;
    double ccmGammaMs = 0.0;

    double totalIspMs() const
    {
        return nv12ToRgbMs + rgbToBayerMs + blcAwbMs +
               demosaicMs + ccmGammaMs;
    }
};

class TimingAccumulator
{
public:
    void add(const FrameProcessingTimings &timings)
    {
        nv12ToRgbMs_ += timings.nv12ToRgbMs;
        rgbToBayerMs_ += timings.rgbToBayerMs;
        blcAwbMs_ += timings.blcAwbMs;
        demosaicMs_ += timings.demosaicMs;
        ccmGammaMs_ += timings.ccmGammaMs;
        totalIspMs_ += timings.totalIspMs();
        ++frames_;
    }

    void printSummary(double elapsedSeconds, unsigned int capturedFrames) const
    {
        if (frames_ == 0)
            return;

        const double divisor = static_cast<double>(frames_);
        std::cout << "\nProcessing timing summary (average per successfully processed frame)\n"
                  << "--------------------------------------------------------\n"
                  << "NV12 -> RGB conversion : " << nv12ToRgbMs_ / divisor << " ms\n"
                  << "RGB -> Bayer: " << rgbToBayerMs_ / divisor << " ms\n"
                  << "BLC + AWB (fused): " << blcAwbMs_ / divisor << " ms\n"
                  << "Demosaicing (optimized): " << demosaicMs_ / divisor << " ms\n"
                  << "CCM + Gamma (Q22 fixed-point fused, 4 workers): "
                  << ccmGammaMs_ / divisor << " ms\n"
                  << "Total ISP processing   : " << totalIspMs_ / divisor << " ms\n";

        if (elapsedSeconds > 0.0) {
            std::cout << "End-to-end application FPS: "
                      << capturedFrames / elapsedSeconds << '\n';
        }
        std::cout << "Timed frames: " << frames_ << '\n';
    }

private:
    uint64_t frames_ = 0;
    double nv12ToRgbMs_ = 0.0;
    double rgbToBayerMs_ = 0.0;
    double blcAwbMs_ = 0.0;
    double demosaicMs_ = 0.0;
    double ccmGammaMs_ = 0.0;
    double totalIspMs_ = 0.0;
};

static double elapsedMilliseconds(
    const std::chrono::steady_clock::time_point &start,
    const std::chrono::steady_clock::time_point &end)
{
    return std::chrono::duration<double, std::milli>(end - start).count();
}

class Capture
{
    struct CompletedRequestEvent {
        Request *request = nullptr;
        std::chrono::steady_clock::time_point completedAt;
    };

    struct ProcessFrame {
        std::vector<uint8_t> rgb;
        std::vector<uint8_t> bayer;
        std::vector<uint8_t> demosaicedRgb;
        std::vector<AwbPartialStatistics> awbPartials;
        std::vector<uint8_t> blcDiagnostic;
        std::vector<uint8_t> ccmDiagnostic;
        AwbGains awbGains{};
        FrameProcessingTimings processingTimings;
        uint64_t frameNumber = 0;
        uint32_t sequence = 0;
        size_t yBytes = 0;
        size_t uvBytes = 0;
        uint8_t ySample0 = 0;
        uint8_t uSample0 = 0;
        uint8_t vSample0 = 0;
        double nv12ToRgbMs = 0.0;
        RuntimeFrameTimings runtimeTimings;
        std::chrono::steady_clock::time_point completedAt{};
        std::chrono::steady_clock::time_point ingestedAt{};
        std::chrono::steady_clock::time_point stageAQueuedAt{};
    };

    /* Fixed RGB pool plus a bounded ready queue. When full, discard the
     * oldest not-yet-processed frame to keep live-preview latency bounded. */
    class BoundedFrameQueue {
    public:
        BoundedFrameQueue(size_t frameSize, size_t bayerSize,
                          size_t slotCount, size_t queueCapacity,
                          unsigned int awbWorkers)
            : slots_(slotCount), queueCapacity_(queueCapacity)
        {
            for (size_t i = 0; i < slotCount; ++i) {
                slots_[i].rgb.resize(frameSize);
                slots_[i].bayer.resize(bayerSize);
                slots_[i].demosaicedRgb.resize(frameSize);
                slots_[i].awbPartials.resize(awbWorkers);
                free_.push(i);
            }
        }

        size_t acquire(const std::atomic<bool> &stop)
        {
            std::unique_lock<std::mutex> lock(mutex_);
            for (;;) {
                if (stop.load(std::memory_order_relaxed) || stopped_)
                    return kInvalid;
                if (!free_.empty()) {
                    const size_t index = free_.front();
                    free_.pop();
                    return index;
                }
                if (!ready_.empty()) {
                    const size_t stale = ready_.front();
                    ready_.pop();
                    ++dropped_;
                    free_.push(stale);
                    continue;
                }
                condition_.wait_for(lock, std::chrono::milliseconds(20));
            }
        }

        void publish(size_t index)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (stopped_) {
                free_.push(index);
                condition_.notify_all();
                return;
            }
            while (ready_.size() >= queueCapacity_) {
                const size_t stale = ready_.front();
                ready_.pop();
                free_.push(stale);
                ++dropped_;
            }
            slots_[index].ingestedAt = std::chrono::steady_clock::now();
            ready_.push(index);
            maxDepth_ = std::max<uint64_t>(maxDepth_, ready_.size());
            condition_.notify_all();
        }

        bool pop(size_t *index, const std::atomic<bool> &stop)
        {
            std::unique_lock<std::mutex> lock(mutex_);
            condition_.wait_for(lock, std::chrono::milliseconds(50), [&] {
                return !ready_.empty() || stopped_ || stop.load(std::memory_order_relaxed);
            });
            if (ready_.empty())
                return false;
            *index = ready_.front();
            ready_.pop();
            return true;
        }

        void release(size_t index)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            free_.push(index);
            condition_.notify_all();
        }

        ProcessFrame &frame(size_t index) { return slots_[index]; }
        void notifyAll() { condition_.notify_all(); }
        void stop() {
            std::lock_guard<std::mutex> lock(mutex_);
            stopped_ = true;
            condition_.notify_all();
        }
        uint64_t dropped() const {
            std::lock_guard<std::mutex> lock(mutex_);
            return dropped_;
        }
        uint64_t maxDepth() const {
            std::lock_guard<std::mutex> lock(mutex_);
            return maxDepth_;
        }

        static constexpr size_t kInvalid = static_cast<size_t>(-1);

    private:
        std::vector<ProcessFrame> slots_;
        size_t queueCapacity_;
        mutable std::mutex mutex_;
        std::condition_variable condition_;
        std::queue<size_t> free_;
        std::queue<size_t> ready_;
        bool stopped_ = false;
        uint64_t dropped_ = 0;
        uint64_t maxDepth_ = 0;
    };

    struct FrameSlotReleaseContext {
        BoundedFrameQueue *queue;
        size_t slot;
    };

    static void releaseFrameSlot(void *opaque)
    {
        auto *context = static_cast<FrameSlotReleaseContext *>(opaque);
        context->queue->release(context->slot);
        delete context;
    }

    class BoundedIndexQueue {
    public:
        explicit BoundedIndexQueue(size_t capacity) : capacity_(capacity) {}
        bool push(size_t value, const std::atomic<bool> &abort,
                  std::chrono::steady_clock::time_point *queuedAt = nullptr)
        {
            std::unique_lock<std::mutex> lock(mutex_);
            condition_.wait(lock, [&] {
                return closed_ || abort.load(std::memory_order_relaxed) ||
                       queue_.size() < capacity_;
            });
            if (closed_ || abort.load(std::memory_order_relaxed)) return false;
            if (queuedAt)
                *queuedAt = std::chrono::steady_clock::now();
            queue_.push(value);
            maxDepth_ = std::max<uint64_t>(maxDepth_, queue_.size());
            condition_.notify_all();
            return true;
        }
        bool pop(size_t *value)
        {
            std::unique_lock<std::mutex> lock(mutex_);
            condition_.wait(lock, [&] { return closed_ || !queue_.empty(); });
            if (queue_.empty()) return false;
            *value = queue_.front();
            queue_.pop();
            condition_.notify_all();
            return true;
        }
        void close()
        {
            std::lock_guard<std::mutex> lock(mutex_);
            closed_ = true;
            condition_.notify_all();
        }
        uint64_t maxDepth() const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return maxDepth_;
        }
    private:
        const size_t capacity_;
        mutable std::mutex mutex_;
        std::condition_variable condition_;
        std::queue<size_t> queue_;
        bool closed_ = false;
        uint64_t maxDepth_ = 0;
    };

public:
    int run(unsigned int durationSeconds = 0, bool continuousMode = false)
    {
        durationSeconds_ = durationSeconds;
        continuousMode_ = continuousMode;
        if (!runBayerMosaicSelfTest() || !runDemosaicSelfTest() ||
            !runAwbSelfTest() || !runCcmSelfTest() || !runGammaSelfTest() ||
            !runCcmGammaSelfTest())
            return -1;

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

        // Discover capabilities before configuring or starting the stream.
        dumpCameraControls(camera_->controls());

        std::cerr << "RUN: entering capture()\n";
        int ret = capture(durationSeconds_, continuousMode_);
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
    int capture(unsigned int durationSeconds, bool continuousMode)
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

        // Four preallocated frame slots carry RGB, Bayer and demosaiced RGB.
        const size_t bayerSize = static_cast<size_t>(width) * height;
        constexpr unsigned int kStageAWorkers = 2;
        constexpr unsigned int kStageBWorkers = 2;
        BoundedFrameQueue frameQueue(rgbSize, bayerSize, 4, 2,
                                     kStageAWorkers);
        BoundedIndexQueue stageBQueue(2);
        std::atomic<bool> ingestStop{false};
        std::atomic<bool> ingestDone{false};
        std::atomic<bool> ingestError{false};
        std::atomic<bool> pipelineAbort{false};
        std::atomic<uint64_t> ingestedFrameCount{0};
        std::atomic<uint64_t> processedFrameCount{0};
        std::atomic<uint64_t> stageAFrameCount{0};
        std::atomic<uint64_t> stageBFrameCount{0};
        std::atomic<uint64_t> processedSequenceGaps{0};

        RtspStreamer rtsp;
        if (!rtsp.start(width, height)) {
            std::cerr << "Failed to start RTSP MJPEG server\n";
            return -1;
        }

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

        const size_t allocatedBufferCount = buffers.size();
        std::unordered_map<FrameBuffer *, std::unique_ptr<FrameBufferMapper>>
            bufferMappers;
        DurationStats persistentMapSetupStats;
        bufferMappers.reserve(buffers.size());
        std::cout << "Allocated FrameBuffers: " << buffers.size() << '\n';

        for (const auto &buffer : buffers) {
            auto mapper = std::make_unique<FrameBufferMapper>();
            double mappingMs = 0.0;
            if (!mapper->mapOnce(buffer.get(), &mappingMs)) {
                std::cerr << "Failed to persistently map FrameBuffer\n";
                bufferMappers.clear();
                allocator.free(stream);
                return -1;
            }
            persistentMapSetupStats.add(mappingMs);
            bufferMappers.emplace(buffer.get(), std::move(mapper));
        }
        persistentMapSetupStats.print(
            "One-time DMA-BUF mapping setup per FrameBuffer");

        for (const auto &buffer : buffers) {
            std::unique_ptr<Request> request = camera_->createRequest();
            if (!request || request->addBuffer(stream, buffer.get())) {
                std::cerr << "Failed to create request\n";
                requests_.clear();
                bufferMappers.clear();
                allocator.free(stream);
                return -1;
            }
            requests_.push_back(std::move(request));
        }

        camera_->requestCompleted.connect(
            this, [this](Request *request) { requestComplete(request); });

        ControlList startControls(camera_->controls());
        if (!configureCameraControls(camera_, startControls)) {
            std::cerr << "Camera control configuration failed\n";
            camera_->requestCompleted.disconnect(this);
            requests_.clear();
            bufferMappers.clear();
            allocator.free(stream);
            return -1;
        }

        if (camera_->start(&startControls)) {
            std::cerr << "Camera start failed\n";
            camera_->requestCompleted.disconnect(this);
            requests_.clear();
            bufferMappers.clear();
            allocator.free(stream);
            return -1;
        }

        for (auto &request : requests_) {
            if (camera_->queueRequest(request.get())) {
                std::cerr << "Failed to queue request\n";
                camera_->stop();
                camera_->requestCompleted.disconnect(this);
                requests_.clear();
                bufferMappers.clear();
                allocator.free(stream);
                return -1;
            }
        }

        const size_t initiallyQueuedRequests = requests_.size();
        uint64_t successfullyRequeuedRequests = 0;

        if (continuousMode)
            std::cout << "Capturing continuously; send SIGINT or SIGTERM to stop...\n";
        else if (durationSeconds == 0)
            std::cout << "Capturing 100 frames...\n";
        else
            std::cout << "Capturing for " << durationSeconds
                      << " seconds...\n";

        const auto startTime = std::chrono::steady_clock::now();
        const auto duration = std::chrono::seconds(durationSeconds);
        unsigned int frameCount = 0;
        bool captureError = false;

        // Independent persistent pools: Stage A and Stage B may run at once.
        ISPWorkerPool stageAWorkers(kStageAWorkers);
        ISPWorkerPool stageBWorkers(kStageBWorkers);
        TimingAccumulator timingStats;
        RuntimeTimingAccumulator runtimeTimingStats;
        CaptureIngestionTimingAccumulator ingestionTimingStats;
        PipelineStageTimingAccumulator pipelineStageTimingStats;
        std::mutex statsMutex;
        std::atomic<bool> stageAError{false};
        std::atomic<bool> stageBError{false};
        std::cout << "ISP pipeline: Stage A=" << kStageAWorkers
                  << " workers (RGB->Bayer + BLC/AWB), Stage B="
                  << kStageBWorkers
                  << " workers (demosaic + CCM/gamma), handoff capacity=2\n";

        /* Ingestion thread owns completed Requests and camera DMA-BUFs. It
         * converts/copies each frame into the bounded application RGB pool,
         * ends CPU access, and promptly requeues the Request. */
        std::thread ingestionThread([&]() {
            const auto ingestMayContinue = [&]() {
                if (ingestStop.load(std::memory_order_relaxed) || shutdownRequested)
                    return false;
                if (continuousMode)
                    return true;
                if (durationSeconds == 0)
                    return processedFrameCount.load(std::memory_order_relaxed) < 100;
                return std::chrono::steady_clock::now() - startTime < duration;
            };

            while (ingestMayContinue()) {
                CompletedRequestEvent event;
                {
                    std::unique_lock<std::mutex> lock(mutex_);
                    condition_.wait_for(lock, std::chrono::milliseconds(100), [&] {
                        return !completed_.empty() || ingestStop.load(std::memory_order_relaxed);
                    });
                    if (ingestStop.load(std::memory_order_relaxed))
                        break;
                    if (completed_.empty())
                        continue;
                    event = completed_.front();
                    completed_.pop();
                }

                const auto ingestDequeuedAt = std::chrono::steady_clock::now();
                Request *request = event.request;
                if (!request || request->status() == Request::RequestCancelled ||
                    request->buffers().empty()) {
                    ingestError.store(true, std::memory_order_relaxed);
                    break;
                }

                FrameBuffer *buffer = request->buffers().begin()->second;
                const auto mapperIt = bufferMappers.find(buffer);
                if (mapperIt == bufferMappers.end() || !mapperIt->second) {
                    std::cerr << "Ingestion: no persistent mapper for completed FrameBuffer\n";
                    ingestError.store(true, std::memory_order_relaxed);
                    break;
                }

                const auto slotAcquireStarted = std::chrono::steady_clock::now();
                const size_t slot = frameQueue.acquire(ingestStop);
                const double slotAcquireWaitMs = elapsedMilliseconds(
                    slotAcquireStarted, std::chrono::steady_clock::now());
                {
                    std::lock_guard<std::mutex> lock(statsMutex);
                    pipelineStageTimingStats.addFrameSlotAcquireWait(slotAcquireWaitMs);
                }
                if (slot == BoundedFrameQueue::kInvalid)
                    break;
                ProcessFrame &frame = frameQueue.frame(slot);
                RuntimeFrameTimings rt;
                rt.completionQueueWaitMs = elapsedMilliseconds(event.completedAt, ingestDequeuedAt);
                FrameBufferMapper &mapper = *mapperIt->second;
                if (!mapper.beginCpuRead(buffer, &rt.dmaBufSyncStartMs)) {
                    frameQueue.release(slot);
                    ingestError.store(true, std::memory_order_relaxed);
                    break;
                }

                const uint8_t *y = mapper.planeData(0);
                const uint8_t *uv = mapper.planeData(1);
                frame.yBytes = mapper.planeBytesUsed(0);
                frame.uvBytes = mapper.planeBytesUsed(1);
                if (!y || !uv || frame.yBytes == 0 || frame.uvBytes == 0) {
                    mapper.endCpuRead(&rt.dmaBufSyncEndMs);
                    frameQueue.release(slot);
                    ingestError.store(true, std::memory_order_relaxed);
                    break;
                }
                const size_t requiredY = static_cast<size_t>(yStride) * height;
                const size_t requiredUV = static_cast<size_t>(yStride) * (height / 2);
                if (frame.yBytes < requiredY || frame.uvBytes < requiredUV) {
                    std::cerr << "Ingestion: NV12 plane size mismatch\n";
                    mapper.endCpuRead(&rt.dmaBufSyncEndMs);
                    frameQueue.release(slot);
                    ingestError.store(true, std::memory_order_relaxed);
                    break;
                }
                frame.ySample0 = y[0];
                frame.uSample0 = uv[0];
                frame.vSample0 = uv[1];
                frame.sequence = buffer->metadata().sequence;
                frame.completedAt = event.completedAt;

                const auto convertStarted = std::chrono::steady_clock::now();
                const int convertResult = libyuv::NV12ToRGB24(
                    y, static_cast<int>(yStride), uv, static_cast<int>(yStride),
                    frame.rgb.data(), static_cast<int>(rgbStride),
                    static_cast<int>(width), static_cast<int>(height));
                frame.nv12ToRgbMs = elapsedMilliseconds(convertStarted, std::chrono::steady_clock::now());
                if (convertResult != 0) {
                    std::cerr << "Ingestion: NV12->RGB conversion failed: " << convertResult << '\n';
                    mapper.endCpuRead(&rt.dmaBufSyncEndMs);
                    frameQueue.release(slot);
                    ingestError.store(true, std::memory_order_relaxed);
                    break;
                }
                if (!mapper.endCpuRead(&rt.dmaBufSyncEndMs)) {
                    frameQueue.release(slot);
                    ingestError.store(true, std::memory_order_relaxed);
                    break;
                }

                if (ingestMayContinue()) {
                    const auto rqStarted = std::chrono::steady_clock::now();
                    rt.requeueAttempted = true;
                    request->reuse(Request::ReuseBuffers);
                    if (camera_->queueRequest(request)) {
                        rt.requestRequeueMs = elapsedMilliseconds(rqStarted, std::chrono::steady_clock::now());
                        frameQueue.release(slot);
                        ingestError.store(true, std::memory_order_relaxed);
                        std::cerr << "Ingestion: failed to requeue Request\n";
                        break;
                    }
                    rt.requestRequeueMs = elapsedMilliseconds(rqStarted, std::chrono::steady_clock::now());
                    ++successfullyRequeuedRequests;
                }
                frame.runtimeTimings = rt;
                ingestionTimingStats.add(rt);
                frameQueue.publish(slot);
                ++ingestedFrameCount;
            }
            ingestDone.store(true, std::memory_order_relaxed);
            frameQueue.notifyAll();
            condition_.notify_all();
        });

        // Stage B owns demosaic, CCM/gamma and appsrc submission. With zero-copy,
        // the wrapped GstBuffer release callback returns the slot after the
        // final downstream GStreamer reference has disappeared.
        std::thread stageBThread([&]() {
            size_t slot = BoundedFrameQueue::kInvalid;
            while (stageBQueue.pop(&slot)) {
                ProcessFrame &frame = frameQueue.frame(slot);
                FrameProcessingTimings &ft = frame.processingTimings;
                RuntimeFrameTimings rt = frame.runtimeTimings;
                const uint64_t frameNo = frame.frameNumber;
                const auto stageBStart = std::chrono::steady_clock::now();
                const double stageBQueueWaitMs = elapsedMilliseconds(
                    frame.stageAQueuedAt, stageBStart);

                const auto demosaicStart = std::chrono::steady_clock::now();
                const bool demosaicOk = demosaicRggbBilinearParallel(
                    frame.bayer, width, height, frame.demosaicedRgb.data(),
                    rgbStride, stageBWorkers);
                ft.demosaicMs = elapsedMilliseconds(
                    demosaicStart, std::chrono::steady_clock::now());
                if (!demosaicOk) {
                    std::cerr << "Frame " << frameNo
                              << ": bilinear demosaicing failed\n";
                    stageBError.store(true, std::memory_order_relaxed);
                    pipelineAbort.store(true, std::memory_order_relaxed);
                    stageBQueue.close();
                    frameQueue.release(slot);
                    break;
                }

                if (frameNo == 1) {
                    std::ofstream out("/tmp/isp-frame-demosaic.ppm", std::ios::binary);
                    if (!out) {
                        std::cerr << "Unable to write demosaiced RGB diagnostic\n";
                        stageBError.store(true, std::memory_order_relaxed);
                        pipelineAbort.store(true, std::memory_order_relaxed);
                        stageBQueue.close();
                        frameQueue.release(slot);
                        break;
                    }
                    out << "P6\n" << width << " " << height << "\n255\n";
                    out.write(reinterpret_cast<const char *>(frame.demosaicedRgb.data()),
                              static_cast<std::streamsize>(rgbSize));
                    if (!out) {
                        stageBError.store(true, std::memory_order_relaxed);
                        pipelineAbort.store(true, std::memory_order_relaxed);
                        stageBQueue.close();
                        frameQueue.release(slot);
                        break;
                    }
                    std::cout << "Saved bilinear demosaiced RGB image: /tmp/isp-frame-demosaic.ppm\n";
                }

                const auto ccmStart = std::chrono::steady_clock::now();
                const bool ccmOk = applyCcmGammaParallel(
                    frame.demosaicedRgb.data(), width, height, rgbStride,
                    stageBWorkers, frameNo == 1 ? &frame.ccmDiagnostic : nullptr);
                ft.ccmGammaMs = elapsedMilliseconds(
                    ccmStart, std::chrono::steady_clock::now());
                if (!ccmOk) {
                    std::cerr << "Frame " << frameNo
                              << ": fused CCM/gamma processing failed\n";
                    stageBError.store(true, std::memory_order_relaxed);
                    pipelineAbort.store(true, std::memory_order_relaxed);
                    stageBQueue.close();
                    frameQueue.release(slot);
                    break;
                }

                if (frameNo == 1) {
                    std::ofstream ccm("/tmp/isp-frame-ccm.ppm", std::ios::binary);
                    std::ofstream gamma("/tmp/isp-frame-gamma.ppm", std::ios::binary);
                    if (!ccm || !gamma) {
                        std::cerr << "Unable to write CCM/gamma diagnostics\n";
                        stageBError.store(true, std::memory_order_relaxed);
                        pipelineAbort.store(true, std::memory_order_relaxed);
                        stageBQueue.close();
                        frameQueue.release(slot);
                        break;
                    }
                    ccm << "P6\n" << width << " " << height << "\n255\n";
                    ccm.write(reinterpret_cast<const char *>(frame.ccmDiagnostic.data()),
                              static_cast<std::streamsize>(rgbSize));
                    gamma << "P6\n" << width << " " << height << "\n255\n";
                    gamma.write(reinterpret_cast<const char *>(frame.demosaicedRgb.data()),
                                static_cast<std::streamsize>(rgbSize));
                    if (!ccm || !gamma) {
                        stageBError.store(true, std::memory_order_relaxed);
                        pipelineAbort.store(true, std::memory_order_relaxed);
                        stageBQueue.close();
                        frameQueue.release(slot);
                        break;
                    }
                    std::cout << "Saved CCM and gamma diagnostic images\n";
                }

                if (frameNo == 1 || frameNo % 25 == 0) {
                    std::cout << "Stage B frame " << frameNo
                              << " [ms]: demosaic=" << ft.demosaicMs
                              << ", CCM+gamma=" << ft.ccmGammaMs << '\n';
                }

                if (snapshotRequested) {
                    snapshotRequested = 0;
                    savePng("/tmp/isp-snapshot.png", frame.demosaicedRgb.data(),
                            width, height, rgbStride);
                    saveJpeg("/tmp/isp-snapshot.jpg", frame.demosaicedRgb.data(),
                             width, height, rgbStride);
                }

                // Snapshot all frame-owned metadata before transferring the slot.
                // GStreamer may release the wrapped buffer (and return this slot)
                // on another thread before gst_app_src_push_buffer() returns.
                const FrameProcessingTimings completedFrameTimings = ft;
                const auto captureCompletedAt = frame.completedAt;
                RtspPushTimings rtspTimings;
                const auto outputPushStarted = std::chrono::steady_clock::now();
                auto *releaseContext = new (std::nothrow) FrameSlotReleaseContext{
                    &frameQueue, slot};
                const bool slotOwnershipTransferred = releaseContext &&
                    rtsp.pushFrame(frame.demosaicedRgb.data(), rgbSize,
                                   releaseFrameSlot, releaseContext,
                                   captureCompletedAt, &rtspTimings);
                const double stageBOutputMs = elapsedMilliseconds(
                    outputPushStarted, std::chrono::steady_clock::now());
                if (!slotOwnershipTransferred) {
                    delete releaseContext;
                    frameQueue.release(slot);
                }
                const double stageBTotalMs = elapsedMilliseconds(
                    stageBStart, std::chrono::steady_clock::now());
                rt.rtspActive = rtspTimings.active;
                rt.rtspLockWaitMs = rtspTimings.lockWaitMs;
                rt.rtspAllocateMs = rtspTimings.allocationMs;
                rt.rtspCopyMs = rtspTimings.copyMs;
                rt.rtspPushMs = rtspTimings.pushMs;
                rt.frameServiceMs = elapsedMilliseconds(
                    captureCompletedAt, std::chrono::steady_clock::now());

                {
                    std::lock_guard<std::mutex> lock(statsMutex);
                    timingStats.add(completedFrameTimings);
                    runtimeTimingStats.add(rt);
                    pipelineStageTimingStats.addStageB(
                        stageBQueueWaitMs,
                        completedFrameTimings.demosaicMs +
                            completedFrameTimings.ccmGammaMs,
                        stageBOutputMs, stageBTotalMs);
                }
                ++stageBFrameCount;
                // If ownership transferred, GStreamer releases the slot later.
            }
            // A downstream failure must also stop continuous capture.
            if (pipelineAbort.load(std::memory_order_relaxed)) {
                ingestStop.store(true, std::memory_order_relaxed);
                frameQueue.notifyAll();
            }
            // If a Stage B failure broke the loop, return ownership of every
            // queued slot so ingestion cannot remain blocked during shutdown.
            size_t abandoned = BoundedFrameQueue::kInvalid;
            while (stageBQueue.pop(&abandoned))
                frameQueue.release(abandoned);
        });

        // Stage A consumes ingested RGB frames, then transfers slot ownership
        // to Stage B. No frame-sized allocations occur in either hot path.
        std::thread stageAThread([&]() {
            size_t slot = BoundedFrameQueue::kInvalid;
            uint32_t previousSequence = 0;
            bool havePreviousSequence = false;
            for (;;) {
                if (!frameQueue.pop(&slot, ingestStop)) {
                    if (ingestDone.load(std::memory_order_relaxed) ||
                        ingestStop.load(std::memory_order_relaxed))
                        break;
                    continue;
                }
                if (pipelineAbort.load(std::memory_order_relaxed)) {
                    frameQueue.release(slot);
                    continue;
                }
                ProcessFrame &frame = frameQueue.frame(slot);
                if (!continuousMode && durationSeconds == 0 &&
                    stageAFrameCount.load(std::memory_order_relaxed) >= 100) {
                    frameQueue.release(slot);
                    continue;
                }
                const uint64_t frameNo = ++stageAFrameCount;
                frame.frameNumber = frameNo;
                frame.runtimeTimings.appFrameQueueWaitMs = elapsedMilliseconds(
                    frame.ingestedAt, std::chrono::steady_clock::now());
                frame.runtimeTimings.rtspActive = false;
                frame.runtimeTimings.frameServiceMs = 0.0;
                frame.processingTimings = {};
                frame.processingTimings.nv12ToRgbMs = frame.nv12ToRgbMs;
                const auto stageAStart = std::chrono::steady_clock::now();
                if (havePreviousSequence) {
                    const uint32_t delta = frame.sequence - previousSequence;
                    if (delta > 1U && delta < 0x80000000U)
                        processedSequenceGaps.fetch_add(
                            static_cast<uint64_t>(delta - 1U),
                            std::memory_order_relaxed);
                }
                previousSequence = frame.sequence;
                havePreviousSequence = true;

                const auto bayerStart = std::chrono::steady_clock::now();
                const bool bayerOk = rgb24ToRggb8Parallel(
                    frame.rgb.data(), width, height, rgbStride,
                    frame.bayer, stageAWorkers);
                frame.processingTimings.rgbToBayerMs = elapsedMilliseconds(
                    bayerStart, std::chrono::steady_clock::now());
                if (!bayerOk || frame.bayer.size() != bayerSize) {
                    std::cerr << "Frame " << frameNo
                              << ": RGB24 to RGGB Bayer conversion failed\n";
                    stageAError.store(true, std::memory_order_relaxed);
                    pipelineAbort.store(true, std::memory_order_relaxed);
                    frameQueue.release(slot);
                    break;
                }

                if (frameNo == 1) {
                    std::ofstream rgbOut("/tmp/isp-frame.ppm", std::ios::binary);
                    if (!rgbOut) {
                        std::cerr << "Unable to write RGB reference frame\n";
                        stageAError.store(true, std::memory_order_relaxed);
                        pipelineAbort.store(true, std::memory_order_relaxed);
                        frameQueue.release(slot);
                        break;
                    }
                    rgbOut << "P6\n" << width << " " << height << "\n255\n";
                    rgbOut.write(reinterpret_cast<const char *>(frame.rgb.data()),
                                 static_cast<std::streamsize>(rgbSize));
                    if (!rgbOut) {
                        stageAError.store(true, std::memory_order_relaxed);
                        pipelineAbort.store(true, std::memory_order_relaxed);
                        frameQueue.release(slot);
                        break;
                    }
                    std::cout << "Saved RGB snapshot: /tmp/isp-frame.ppm ("
                              << rgbSize << " bytes)\n";

                    std::ofstream out("/tmp/isp-frame-rggb.pgm", std::ios::binary);
                    if (!out) {
                        stageAError.store(true, std::memory_order_relaxed);
                        pipelineAbort.store(true, std::memory_order_relaxed);
                        frameQueue.release(slot);
                        break;
                    }
                    out << "P5\n" << width << " " << height << "\n255\n";
                    out.write(reinterpret_cast<const char *>(frame.bayer.data()),
                              static_cast<std::streamsize>(bayerSize));
                    if (!out) {
                        stageAError.store(true, std::memory_order_relaxed);
                        pipelineAbort.store(true, std::memory_order_relaxed);
                        frameQueue.release(slot);
                        break;
                    }
                    std::cout << "Saved synthetic RGGB Bayer dump: /tmp/isp-frame-rggb.pgm\n";
                }

                const auto awbStart = std::chrono::steady_clock::now();
                const bool awbOk = applyBlackLevelAndGrayWorldAwbParallel(
                    frame.bayer, width, height, kBlackLevel, frame.awbGains,
                    stageAWorkers, frame.awbPartials,
                    frameNo == 1 ? &frame.blcDiagnostic : nullptr);
                frame.processingTimings.blcAwbMs = elapsedMilliseconds(
                    awbStart, std::chrono::steady_clock::now());
                if (!awbOk) {
                    std::cerr << "Frame " << frameNo
                              << ": fused BLC/gray-world AWB failed\n";
                    stageAError.store(true, std::memory_order_relaxed);
                    pipelineAbort.store(true, std::memory_order_relaxed);
                    frameQueue.release(slot);
                    break;
                }
                if (frameNo == 1) {
                    std::ofstream blc("/tmp/isp-frame-rggb-blc.pgm", std::ios::binary);
                    std::ofstream awb("/tmp/isp-frame-rggb-awb.pgm", std::ios::binary);
                    if (!blc || !awb) {
                        stageAError.store(true, std::memory_order_relaxed);
                        pipelineAbort.store(true, std::memory_order_relaxed);
                        frameQueue.release(slot);
                        break;
                    }
                    blc << "P5\n" << width << " " << height << "\n255\n";
                    blc.write(reinterpret_cast<const char *>(frame.blcDiagnostic.data()),
                              static_cast<std::streamsize>(bayerSize));
                    awb << "P5\n" << width << " " << height << "\n255\n";
                    awb.write(reinterpret_cast<const char *>(frame.bayer.data()),
                              static_cast<std::streamsize>(bayerSize));
                    if (!blc || !awb) {
                        stageAError.store(true, std::memory_order_relaxed);
                        pipelineAbort.store(true, std::memory_order_relaxed);
                        frameQueue.release(slot);
                        break;
                    }
                    std::cout << "BLC level=" << static_cast<unsigned int>(kBlackLevel)
                              << " DN; AWB gains R=" << frame.awbGains.red
                              << " G=" << frame.awbGains.green
                              << " B=" << frame.awbGains.blue << '\n';
                }
                if (frameNo == 1 || frameNo % 25 == 0) {
                    std::cout << "Stage A frame " << frameNo
                              << " sequence=" << frame.sequence
                              << " [ms]: RGB->Bayer="
                              << frame.processingTimings.rgbToBayerMs
                              << ", BLC+AWB=" << frame.processingTimings.blcAwbMs
                              << ", input queue wait="
                              << frame.runtimeTimings.appFrameQueueWaitMs
                              << ", Y/UV bytes=" << frame.yBytes << "/" << frame.uvBytes
                              << ", RGB[0]=(" << static_cast<unsigned int>(frame.rgb[0])
                              << "," << static_cast<unsigned int>(frame.rgb[1])
                              << "," << static_cast<unsigned int>(frame.rgb[2])
                              << "), Bayer[0..3]="
                              << static_cast<unsigned int>(frame.bayer[0]) << ","
                              << static_cast<unsigned int>(frame.bayer[1]) << ","
                              << static_cast<unsigned int>(frame.bayer[width]) << ","
                              << static_cast<unsigned int>(frame.bayer[width + 1])
                              << ", AWB gains R/G/B=" << frame.awbGains.red << "/"
                              << frame.awbGains.green << "/" << frame.awbGains.blue
                              << '\n';
                }
                ++processedFrameCount;
                const auto stageAEnd = std::chrono::steady_clock::now();
                const double stageAIspMs =
                    frame.processingTimings.rgbToBayerMs +
                    frame.processingTimings.blcAwbMs;
                const double stageAWallMs = elapsedMilliseconds(
                    stageAStart, stageAEnd);
                const auto handoffStarted = std::chrono::steady_clock::now();
                const bool handedOff = stageBQueue.push(
                    slot, pipelineAbort, &frame.stageAQueuedAt);
                const double handoffBlockedMs = elapsedMilliseconds(
                    handoffStarted, std::chrono::steady_clock::now());
                {
                    std::lock_guard<std::mutex> lock(statsMutex);
                    pipelineStageTimingStats.addStageA(
                        stageAIspMs, stageAWallMs, handoffBlockedMs);
                }
                if (!handedOff) {
                    frameQueue.release(slot);
                    break;
                }
            }
            if (pipelineAbort.load(std::memory_order_relaxed)) {
                ingestStop.store(true, std::memory_order_relaxed);
                frameQueue.notifyAll();
            }
            stageBQueue.close();
        });

        // The ingestion thread ends at the requested duration/frame limit.
        // Closing the input queue lets Stage A drain; Stage A then closes the
        // handoff queue, allowing Stage B to drain before buffers are freed.
        if (ingestionThread.joinable())
            ingestionThread.join();

        // No thread will touch camera Requests after ingestion has joined.
        // Stop the camera before draining ISP stages so callbacks cannot pile
        // up while Stage A/Stage B finish their already-ingested frames.
        std::cerr << "Shutdown: stopping camera\n";
        camera_->stop();
        std::cerr << "Shutdown: disconnecting signal\n";
        camera_->requestCompleted.disconnect(this);
        {
            std::lock_guard<std::mutex> lock(mutex_);
            while (!completed_.empty())
                completed_.pop();
        }

        ingestStop.store(true, std::memory_order_relaxed);
        frameQueue.stop();
        frameQueue.notifyAll();
        if (stageAThread.joinable()) stageAThread.join();
        if (stageBThread.joinable()) stageBThread.join();
        frameCount = static_cast<unsigned int>(stageBFrameCount.load());
        captureError = ingestError.load(std::memory_order_relaxed) ||
                       stageAError.load(std::memory_order_relaxed) ||
                       stageBError.load(std::memory_order_relaxed);

        condition_.notify_all();
        std::cerr << "Shutdown: clearing requests\n";
        requests_.clear();
        std::cerr << "Shutdown: unmapping persistent DMA-BUF planes\n";
        bufferMappers.clear();
        std::cerr << "Shutdown: freeing allocator\n";
        allocator.free(stream);
        std::cerr << "Shutdown: cleanup complete\n";
        rtsp.stop();

        const auto endTime = std::chrono::steady_clock::now();
        const double elapsed =
            std::chrono::duration<double>(endTime - startTime).count();

        std::cout << "\nCapture summary\n"
                  << "ISP-processed frames: " << frameCount << '\n'
                  << "Elapsed time: " << elapsed << " seconds\n";

        if (elapsed > 0)
            std::cout << "Average FPS: " << frameCount / elapsed << '\n';

        timingStats.printSummary(elapsed, frameCount);
        ingestionTimingStats.print();
        runtimeTimingStats.print();
        pipelineStageTimingStats.print(stageBQueue.maxDepth());
        completionIntervalStats_.print("Request-completion interval");
        std::cout << "\nCapture queue / Request diagnostics\n"
                  << "-------------------------------------\n"
                  << "Allocated FrameBuffers: " << allocatedBufferCount << '\n'
                  << "Initially queued Requests: " << initiallyQueuedRequests << '\n'
                  << "Successfully requeued Requests: "
                  << successfullyRequeuedRequests << '\n'
                  << "Request-completed callbacks: " << requestCompletionCount_ << '\n'
                  << "Maximum completed-queue depth: " << maxCompletedQueueDepth_ << '\n'
                  << "Ingested frames: " << ingestedFrameCount.load() << '\n'
                  << "Stage A frames: " << stageAFrameCount.load() << '\n'
                  << "Stage B frames: " << stageBFrameCount.load() << '\n'
                  << "Application frame-queue max depth: " << frameQueue.maxDepth() << '\n'
                  << "Application frame-queue dropped (stale) frames: " << frameQueue.dropped() << '\n'
                  << "Observed frame-sequence gaps: "
                  << processedSequenceGaps.load(std::memory_order_relaxed) << '\n';
        rtsp.printStats(elapsed);

        const bool completed = shutdownRequested ||
            (continuousMode ? false
                            : durationSeconds == 0
                                  ? frameCount == 100
                                  : elapsed >= durationSeconds);
        return (!captureError && completed) ? 0 : -1;
    }

    void requestComplete(Request *request)
    {
        const auto completedAt = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (haveLastCompletionTime_) {
                completionIntervalStats_.add(elapsedMilliseconds(
                    lastCompletionTime_, completedAt));
            }
            lastCompletionTime_ = completedAt;
            haveLastCompletionTime_ = true;
            completed_.push({ request, completedAt });
            ++requestCompletionCount_;
            maxCompletedQueueDepth_ = std::max<uint64_t>(
                maxCompletedQueueDepth_,
                static_cast<uint64_t>(completed_.size()));
        }
        condition_.notify_one();
    }

    unsigned int durationSeconds_ = 0;
    bool continuousMode_ = false;
    std::shared_ptr<Camera> camera_;
    std::vector<std::unique_ptr<Request>> requests_;
    std::mutex mutex_;
    std::condition_variable condition_;
    std::queue<CompletedRequestEvent> completed_;
    DurationStats completionIntervalStats_;
    std::chrono::steady_clock::time_point lastCompletionTime_{};
    bool haveLastCompletionTime_ = false;
    uint64_t requestCompletionCount_ = 0;
    uint64_t maxCompletedQueueDepth_ = 0;
};

int main(int argc, char *argv[])
{
    unsigned int durationSeconds = 0;
    bool continuousMode = false;

    if (argc == 2 && std::string(argv[1]) == "--continuous") {
        continuousMode = true;
    } else if (argc == 3 && std::string(argv[1]) == "--duration") {
        char *end = nullptr;
        const unsigned long parsed = std::strtoul(argv[2], &end, 10);
        if (!end || *end != '\0' || parsed == 0 ||
            parsed > std::numeric_limits<unsigned int>::max()) {
            std::cerr << "Usage: isp-app [--duration SECONDS | --continuous]\n";
            return 2;
        }
        durationSeconds = static_cast<unsigned int>(parsed);
    } else if (argc != 1) {
        std::cerr << "Usage: isp-app [--duration SECONDS | --continuous]\n";
        return 2;
    }

    if (std::signal(SIGUSR1, snapshotSignalHandler) == SIG_ERR) {
        std::cerr << "Failed to install SIGUSR1 snapshot handler\n";
        return 1;
    }
    if (std::signal(SIGINT, shutdownSignalHandler) == SIG_ERR ||
        std::signal(SIGTERM, shutdownSignalHandler) == SIG_ERR) {
        std::cerr << "Failed to install SIGINT/SIGTERM shutdown handlers\n";
        return 1;
    }

    std::cout << "Snapshot trigger: kill -USR1 <isp-app-pid>; "
              << "outputs: /tmp/isp-snapshot.png and /tmp/isp-snapshot.jpg\n";
    if (continuousMode)
        std::cout << "Continuous mode: send SIGINT or SIGTERM for graceful shutdown\n";

    Capture capture;
    return capture.run(durationSeconds, continuousMode);
}
