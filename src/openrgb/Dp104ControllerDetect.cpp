#include <hidapi.h>

#include "Detector.h"
#include "Dp104DeferredDetection.h"
#include "Dp104StartupRetry.h"
#include "Dp104WindowsHidIo.h"
#include "LogManager.h"
#include "RGBController_DP104.h"
#include "ResourceManager.h"
#include "SettingsManager.h"
#include "dp104_calibration.h"

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <utility>

namespace
{
const uint16_t kDp104VendorId = 0xe560;
const uint16_t kDp104ProductId = 0xe104;
const int kDp104Interface = 1;
const int kDp104UsagePage = 0xff60;
const int kDp104Usage = 0x0061;

struct Dp104DetectionSettings
{
    bool lconnectCompatibility = false;
    bool hasConfirmedColorOrder = false;
    dp104::host::ColorOrder confirmedColorOrder{};
};

bool ReadConfirmedOrder(const json& settings, const char* path,
                        Dp104DetectionSettings& detectionSettings)
{
    if(settings.is_null() || (settings.is_object() && settings.empty())) return true;
    if(!settings.is_object() || !settings.contains("schema") || settings["schema"] != 1 ||
       !settings.contains("verifiedColorOrders") || !settings["verifiedColorOrders"].is_array())
        return false;
    for(const auto& entry : settings["verifiedColorOrders"])
    {
        if(!entry.is_object() || !entry.contains("hidPath") ||
           !entry["hidPath"].is_string() || entry["hidPath"].get<std::string>() != path)
            continue;
        if(detectionSettings.hasConfirmedColorOrder ||
           !entry.contains("confirmed") || entry["confirmed"] != true ||
           !entry.contains("rgbChannels") || !entry["rgbChannels"].is_array() ||
           entry["rgbChannels"].size() != 3) return false;
        for(unsigned i = 0; i < 3; ++i)
        {
            const auto& value = entry["rgbChannels"][i];
            if(!value.is_number_integer() || value < 0 || value > 2) return false;
            detectionSettings.confirmedColorOrder[i] = value.get<uint8_t>();
        }
        if(!dp104::host::IsColorOrder(detectionSettings.confirmedColorOrder)) return false;
        detectionSettings.hasConfirmedColorOrder = true;
    }
    return true;
}

bool ReadDetectionSettings(const char* path, Dp104DetectionSettings& detectionSettings)
{
    const json settings = ResourceManager::get()->GetSettingsManager()->GetSettings("DP104Settings");
    if(settings.is_null() || (settings.is_object() && settings.empty())) return true;
    if(!settings.is_object()) return false;
    if(settings.contains("lConnectCompatibility"))
    {
        if(!settings["lConnectCompatibility"].is_boolean()) return false;
        detectionSettings.lconnectCompatibility =
            settings["lConnectCompatibility"].get<bool>();
    }
    return ReadConfirmedOrder(settings, path, detectionSettings);
}

const char* StartupFailureName(dp104::openrgb::Dp104StartupFailure failure)
{
    switch(failure)
    {
    case dp104::openrgb::Dp104StartupFailure::HidOpen:
        return "hid_open_path";
    case dp104::openrgb::Dp104StartupFailure::ColorOrderRestore:
        return "color-order restore F1";
    case dp104::openrgb::Dp104StartupFailure::ApplicationInfo:
        return "application-info F2";
    case dp104::openrgb::Dp104StartupFailure::ApplicationNotReady:
        return "application not ready";
    case dp104::openrgb::Dp104StartupFailure::Caps:
        return "D2 CAPS";
    case dp104::openrgb::Dp104StartupFailure::None:
        break;
    }
    return "unknown";
}

dp104::openrgb::Dp104DeferredDetectionQueue& QueuedDp104Detections()
{
    static dp104::openrgb::Dp104DeferredDetectionQueue queue;
    return queue;
}

using Dp104Transport = dp104::openrgb::Dp104HidTransport;
using Dp104StartupFailure = dp104::openrgb::Dp104StartupFailure;

/* Caller holds a DP104 protocol session through the subsequent CAPS exchange. */
Dp104StartupFailure OpenReadyDP104Transport(
    const std::string& path,
    const Dp104DetectionSettings& detectionSettings,
    std::unique_ptr<Dp104Transport>& readyTransport,
    dp104::host::ApplicationVersion& applicationVersion,
    bool logFailure)
{
#if defined(_WIN32)
    std::string openError;
    auto device = dp104::openrgb::Dp104WindowsHidIo::Open(
        path, logFailure ? &openError : nullptr);
    if(!device)
    {
        if(logFailure)
        {
            LOG_WARNING("[DP104] Windows HID open failed: %s", openError.c_str());
        }
        return Dp104StartupFailure::HidOpen;
    }
    auto transport = std::make_unique<Dp104Transport>(std::move(device));
#else
    hid_device* device = hid_open_path(path.c_str());
    if(device == nullptr)
    {
        return Dp104StartupFailure::HidOpen;
    }
    auto transport = std::make_unique<Dp104Transport>(device);
#endif
    if(detectionSettings.hasConfirmedColorOrder &&
       !dp104::host::ApplyVerifiedColorOrder(
           *transport, detectionSettings.confirmedColorOrder))
    {
        if(logFailure)
        {
            LOG_WARNING("[DP104] F1 I/O detail: %s", transport->LastError().c_str());
        }
        return Dp104StartupFailure::ColorOrderRestore;
    }

    if(!dp104::host::QueryApplicationVersion(*transport, applicationVersion))
    {
        if(logFailure)
        {
            LOG_WARNING("[DP104] F2 I/O detail: %s", transport->LastError().c_str());
        }
        return Dp104StartupFailure::ApplicationInfo;
    }
    if(!applicationVersion.ready)
    {
        return Dp104StartupFailure::ApplicationNotReady;
    }

    readyTransport = std::move(transport);
    return Dp104StartupFailure::None;
}

Dp104StartupFailure TryDetectDP104Controller(
    const std::string& path,
    const Dp104DetectionSettings& detectionSettings,
    std::unique_ptr<RGBController_DP104>& readyController)
{
    readyController.reset();

    Dp104Transport::ProtocolSession protocolSession;
    std::unique_ptr<Dp104Transport> transport;
    dp104::host::ApplicationVersion applicationVersion{};
    const auto failure = OpenReadyDP104Transport(
        path, detectionSettings, transport, applicationVersion, true);
    if(failure != Dp104StartupFailure::None)
    {
        return failure;
    }

    const std::string firmwareVersion = std::to_string(applicationVersion.major) + "." +
        std::to_string(applicationVersion.minor) + "." +
        std::to_string(applicationVersion.patch);

    RGBController_DP104::ReopenTransport reopenTransport;
#if defined(_WIN32)
    /* Reuse the verified Windows interface path and its calibration. */
    reopenTransport = [path, detectionSettings]() -> std::unique_ptr<Dp104Transport>
    {
        std::unique_ptr<Dp104Transport> reopened;
        dp104::host::ApplicationVersion version{};
        OpenReadyDP104Transport(path, detectionSettings, reopened, version, false);
        return reopened;
    };
#endif
    auto controller = std::make_unique<RGBController_DP104>(
        std::move(transport), firmwareVersion,
        detectionSettings.lconnectCompatibility, std::move(reopenTransport));

    /* Registration is gated on the controller's live D2 CAPS response. */
    if(!controller->IsProtocolReady())
    {
        LOG_WARNING("[DP104] CAPS did not reach ready; no controller registered.");
        return Dp104StartupFailure::Caps;
    }

    readyController = std::move(controller);
    return Dp104StartupFailure::None;
}

void DetectQueuedDP104Path(const std::string& path)
{
    Dp104DetectionSettings detectionSettings;
    if(!ReadDetectionSettings(path.c_str(), detectionSettings))
    {
        LOG_WARNING("[DP104] Startup discovery skipped: DP104Settings became malformed before deferred detection.");
        return;
    }

    std::unique_ptr<RGBController_DP104> controller;
    long long lastAttemptDurationMs = 0;
    const bool registered = dp104::openrgb::RunDp104StartupRetries(
        true,
        [&](unsigned attemptNumber)
        {
            const auto attemptStarted = std::chrono::steady_clock::now();
            LOG_INFO("[DP104] Deferred attempt %u/%u begin for HID path %s",
                     attemptNumber,
                     dp104::openrgb::kDp104StartupAttemptLimit,
                     path.c_str());
            const auto failure = TryDetectDP104Controller(path, detectionSettings, controller);
            lastAttemptDurationMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - attemptStarted).count();
            if(failure == dp104::openrgb::Dp104StartupFailure::None)
            {
                LOG_INFO("[DP104] Deferred attempt %u/%u reached CAPS-ready in %lld ms",
                         attemptNumber,
                         dp104::openrgb::kDp104StartupAttemptLimit,
                         lastAttemptDurationMs);
            }
            return failure;
        },
        [&]()
        {
            /* Registration stays on ResourceManager's detection thread. */
            ResourceManager::get()->RegisterRGBController(controller.release());
        },
        [](unsigned delayMs)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(delayMs));
        },
        [&](unsigned attemptNumber, dp104::openrgb::Dp104StartupFailure failure)
        {
            LOG_WARNING("[DP104] Deferred attempt %u/%u failed at %s after %lld ms%s",
                        attemptNumber,
                        dp104::openrgb::kDp104StartupAttemptLimit,
                        StartupFailureName(failure),
                        lastAttemptDurationMs,
                        attemptNumber < dp104::openrgb::kDp104StartupAttemptLimit
                            ? "; retrying with a fresh handle after bounded backoff" : "; giving up");
        });

    if(!registered)
    {
        LOG_WARNING("[DP104] Deferred startup discovery exhausted; controller was not registered.");
    }
}
}

void dp104::openrgb::BeginQueuedDp104DetectionPass()
{
    QueuedDp104Detections().BeginDetectionPass();
    LOG_INFO("[DP104] Deferred detection pass began; pending HID paths cleared.");
}

void dp104::openrgb::DrainQueuedDp104Detections(const std::atomic<bool>& detectionRequired)
{
    const auto drainStarted = std::chrono::steady_clock::now();
    const std::size_t queuedPaths = QueuedDp104Detections().PendingCount();
    LOG_INFO("[DP104] Deferred detection drain began: queued=%u required=%u",
             static_cast<unsigned>(queuedPaths),
             detectionRequired.load(std::memory_order_acquire) ? 1u : 0u);
    const std::size_t attemptedPaths = QueuedDp104Detections().Drain(
        detectionRequired,
        [](const std::string& path)
        {
            DetectQueuedDP104Path(path);
        });
    const long long elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - drainStarted).count();
    LOG_INFO("[DP104] Deferred detection drain ended: queued=%u attempted=%u elapsed=%lld ms required=%u",
             static_cast<unsigned>(queuedPaths),
             static_cast<unsigned>(attemptedPaths),
             elapsedMs,
             detectionRequired.load(std::memory_order_acquire) ? 1u : 0u);
}

void DetectDP104Controller(hid_device_info* info, const std::string& /*detectorName*/)
{
    if(info == nullptr || info->path == nullptr)
    {
        return;
    }

    const std::string path(info->path);
    Dp104DetectionSettings detectionSettings;
    if(!ReadDetectionSettings(path.c_str(), detectionSettings))
    {
        LOG_WARNING("[DP104] Startup discovery skipped: DP104Settings is malformed.");
        return;
    }

    if(!QueuedDp104Detections().EnqueuePath(path))
    {
        LOG_DEBUG("[DP104] Duplicate startup path ignored for this detection pass.");
        return;
    }
    LOG_INFO("[DP104] HID path queued for post-enumeration discovery: %s", path.c_str());
}

REGISTER_HID_DETECTOR_IPU("Ticktype DP104",
                          DetectDP104Controller,
                          kDp104VendorId,
                          kDp104ProductId,
                          kDp104Interface,
                          kDp104UsagePage,
                          kDp104Usage);
