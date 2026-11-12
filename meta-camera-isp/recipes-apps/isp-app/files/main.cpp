
#include <libcamera/camera.h>
#include <libcamera/camera_manager.h>
#include <libcamera/framebuffer_allocator.h>
#include <libcamera/formats.h>
#include <libcamera/request.h>

#include <chrono>
#include <condition_variable>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>

using namespace libcamera;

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
        auto config = camera_->generateConfiguration(
            { StreamRole::Viewfinder });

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

        std::cout << "Configured stream: "
                  << streamConfig.toString() << '\n';

        if (camera_->configure(config.get())) {
            std::cerr << "Camera configuration failed\n";
            return -1;
        }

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
            std::unique_ptr<Request> request =
                camera_->createRequest();

            if (!request || request->addBuffer(stream, buffer.get())) {
                std::cerr << "Failed to create request\n";
                allocator.free(stream);
                return -1;
            }

            requests_.push_back(std::move(request));
        }

        // libcamera 0.4.0: pass receiver object and callable.
        camera_->requestCompleted.connect(
            this,
            [this](Request *request) {
                requestComplete(request);
            });

        if (camera_->start()) {
            std::cerr << "Camera start failed\n";
            allocator.free(stream);
            return -1;
        }

        for (auto &request : requests_) {
            if (camera_->queueRequest(request.get())) {
                std::cerr << "Failed to queue request\n";
                camera_->stop();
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

                bool ready = condition_.wait_for(
                    lock,
                    std::chrono::seconds(5),
                    [this] {
                        return !completed_.empty();
                    });

                if (!ready) {
                    std::cerr
                        << "Timeout waiting for completed request\n";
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

            auto buffer = request->buffers().begin()->second;

            std::cout << "Frame: " << frameCount
                      << " Sequence: "
                      << buffer->metadata().sequence
                      << '\n';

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

        // Disconnect before this Capture object is destroyed.
        std::cerr << "Shutdown: disconnecting signal\n";
	camera_->requestCompleted.disconnect(this);

	std::cerr << "Shutdown: clearing completion queue\n";
	// Clear pending completed-request pointers.
	{
    		std::lock_guard<std::mutex> lock(mutex_);
	
    		while (!completed_.empty())
        	completed_.pop();
	}

	std::cerr << "Shutdown: clearing requests\n";
	// Destroy requests before freeing their frame buffers.
	requests_.clear();		
      
        std::cerr << "Shutdown: freeing allocator\n";	
       	allocator.free(stream);	
	std::cerr << "Shutdown: cleanup complete\n";

	const auto endTime = std::chrono::steady_clock::now();

        double elapsed =
            std::chrono::duration<double>(
                endTime - startTime).count();

        std::cout << "\nCapture summary\n";
        std::cout << "Captured frames: " << frameCount << '\n';
        std::cout << "Elapsed time: " << elapsed << " seconds\n";

        if (elapsed > 0) {
            std::cout << "Average FPS: "
                      << frameCount / elapsed << '\n';
        }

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

