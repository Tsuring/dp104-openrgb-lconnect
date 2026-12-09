#ifndef DP104_DEFERRED_DETECTION_H
#define DP104_DEFERRED_DETECTION_H

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

namespace dp104
{
namespace openrgb
{

/* Queue HID paths during ResourceManager enumeration, then drain them on the
 * detection thread before its post-detection callbacks run. */
class Dp104DeferredDetectionQueue final
{
public:
    void BeginDetectionPass()
    {
        paths_.clear();
    }

    bool EnqueuePath(const char* path)
    {
        if(path == nullptr || path[0] == '\0')
        {
            return false;
        }
        return EnqueuePath(std::string(path));
    }

    bool EnqueuePath(std::string path)
    {
        if(path.empty() || std::find(paths_.begin(), paths_.end(), path) != paths_.end())
        {
            return false;
        }

        paths_.push_back(std::move(path));
        return true;
    }

    template<typename DetectPath>
    std::size_t Drain(const std::atomic<bool>& detectionRequired, DetectPath&& detectPath)
    {
        std::vector<std::string> pendingPaths;
        pendingPaths.swap(paths_);
        std::size_t attemptedPaths = 0u;

        for(const std::string& path : pendingPaths)
        {
            if(!detectionRequired.load(std::memory_order_acquire))
            {
                break;
            }
            ++attemptedPaths;
            detectPath(path);
        }
        return attemptedPaths;
    }

    std::size_t PendingCount() const
    {
        return paths_.size();
    }

private:
    std::vector<std::string> paths_;
};

/* These hooks are called by the private ResourceManager overlay from the
 * thread that owns a detection pass. */
void BeginQueuedDp104DetectionPass();
void DrainQueuedDp104Detections(const std::atomic<bool>& detectionRequired);

} // namespace openrgb
} // namespace dp104

#endif
