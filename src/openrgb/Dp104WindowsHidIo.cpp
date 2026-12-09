#include "Dp104WindowsHidIo.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <climits>
#include <iomanip>
#include <new>
#include <set>
#include <sstream>
#include <utility>
#include <vector>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <hidsdi.h>
#include <hidpi.h>
#endif

namespace dp104
{
namespace openrgb
{
namespace
{
constexpr std::uint16_t kDp104VendorId = 0xe560u;
constexpr std::uint16_t kDp104ProductId = 0xe104u;
constexpr std::uint16_t kDp104UsagePage = 0xff60u;
constexpr std::uint16_t kDp104Usage = 0x0061u;
constexpr std::uint16_t kDp104ReportBytes = 33u;
constexpr int kWriteTimeoutMs = 1000;
constexpr int kCancellationGraceMs = 100;
constexpr std::size_t kMaxTrackedSessions = 8u;

#if defined(_WIN32)
constexpr std::uint32_t kErrorOperationAborted = ERROR_OPERATION_ABORTED;
constexpr std::uint32_t kErrorDeviceNotConnected = ERROR_DEVICE_NOT_CONNECTED;
constexpr std::uint32_t kErrorInvalidHandle = ERROR_INVALID_HANDLE;
#else
constexpr std::uint32_t kErrorOperationAborted = 995u;
constexpr std::uint32_t kErrorDeviceNotConnected = 1167u;
constexpr std::uint32_t kErrorInvalidHandle = 6u;
#endif

bool IsTerminalDeviceError(std::uint32_t errorCode)
{
    return errorCode == kErrorDeviceNotConnected ||
        errorCode == kErrorInvalidHandle;
}

bool IsDp104(const Dp104WindowsHidIo::Capabilities& capabilities)
{
    return capabilities.vendorId == kDp104VendorId &&
        capabilities.productId == kDp104ProductId &&
        capabilities.usagePage == kDp104UsagePage &&
        capabilities.usage == kDp104Usage &&
        capabilities.inputReportBytes == kDp104ReportBytes &&
        capabilities.outputReportBytes == kDp104ReportBytes;
}

const char* WaitName(Dp104WindowsHidIo::WaitResult result)
{
    switch(result)
    {
        case Dp104WindowsHidIo::WaitResult::Signaled: return "signaled";
        case Dp104WindowsHidIo::WaitResult::Timeout: return "timeout";
        case Dp104WindowsHidIo::WaitResult::Failed: return "failed";
    }
    return "unknown";
}

const char* CancelName(Dp104WindowsHidIo::CancelResult result)
{
    switch(result)
    {
        case Dp104WindowsHidIo::CancelResult::Requested: return "requested";
        case Dp104WindowsHidIo::CancelResult::NotFound: return "not-found";
        case Dp104WindowsHidIo::CancelResult::Failed: return "failed";
    }
    return "unknown";
}

std::string FormatErrorCode(std::uint32_t errorCode)
{
    std::ostringstream stream;
    stream << errorCode << " (0x" << std::hex << std::uppercase << errorCode << ')';
    return stream.str();
}

std::string FormatCancellationTrace(
    const char* operationName,
    const Dp104WindowsHidIo::WaitOutcome& initialWait,
    const Dp104WindowsHidIo::CancelOutcome& cancel,
    const Dp104WindowsHidIo::WaitOutcome& cancelWait,
    const Dp104WindowsHidIo::Completion& completion,
    long long elapsedMs,
    bool quarantined)
{
    std::ostringstream stream;
    stream << operationName
           << " wait=" << WaitName(initialWait.result)
           << "/0x" << std::hex << std::uppercase << initialWait.nativeResult
           << " waitError=" << FormatErrorCode(initialWait.errorCode)
           << " cancel=" << CancelName(cancel.result)
           << " cancelError=" << FormatErrorCode(cancel.errorCode)
           << " cancelWait=" << WaitName(cancelWait.result)
           << "/0x" << cancelWait.nativeResult
           << " cancelWaitError=" << FormatErrorCode(cancelWait.errorCode)
           << " completion=" << (completion.complete
                ? (completion.succeeded ? "success" : "failed")
                : "pending")
           << " completionError=" << FormatErrorCode(completion.errorCode)
           << std::dec << " bytes=" << completion.bytesTransferred
           << " elapsedMs=" << elapsedMs
           << " quarantined=" << (quarantined ? "true" : "false");
    return stream.str();
}

#if defined(_WIN32)

struct WinOperation final : Dp104WindowsHidIo::Operation
{
    WinOperation()
        : event(CreateEventW(nullptr, TRUE, FALSE, nullptr))
    {
        overlapped = {};
        overlapped.hEvent = event;
    }

    ~WinOperation() override
    {
        if(event != nullptr)
            CloseHandle(event);
    }

    bool IsValid() const
    {
        return event != nullptr;
    }

    HANDLE event = nullptr;
    OVERLAPPED overlapped{};
};

using HidDGetAttributes = BOOLEAN (WINAPI*)(HANDLE, HIDD_ATTRIBUTES*);
using HidDGetPreparsedData = BOOLEAN (WINAPI*)(HANDLE, PHIDP_PREPARSED_DATA*);
using HidDFreePreparsedData = BOOLEAN (WINAPI*)(PHIDP_PREPARSED_DATA);
using HidPGetCaps = NTSTATUS (WINAPI*)(PHIDP_PREPARSED_DATA, PHIDP_CAPS);

class Win32Backend final : public Dp104WindowsHidIo::Backend
{
public:
    using DeviceHandle = Dp104WindowsHidIo::DeviceHandle;
    using Capabilities = Dp104WindowsHidIo::Capabilities;
    using Operation = Dp104WindowsHidIo::Operation;
    using StartResult = Dp104WindowsHidIo::StartResult;
    using StartState = Dp104WindowsHidIo::StartState;
    using WaitOutcome = Dp104WindowsHidIo::WaitOutcome;
    using WaitResult = Dp104WindowsHidIo::WaitResult;
    using Completion = Dp104WindowsHidIo::Completion;
    using CancelOutcome = Dp104WindowsHidIo::CancelOutcome;
    using CancelResult = Dp104WindowsHidIo::CancelResult;

    Win32Backend()
    {
        hidModule_ = LoadLibraryExW(L"hid.dll", nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
        if(hidModule_ != nullptr)
        {
            getAttributes_ = reinterpret_cast<HidDGetAttributes>(
                GetProcAddress(hidModule_, "HidD_GetAttributes"));
            getPreparsedData_ = reinterpret_cast<HidDGetPreparsedData>(
                GetProcAddress(hidModule_, "HidD_GetPreparsedData"));
            freePreparsedData_ = reinterpret_cast<HidDFreePreparsedData>(
                GetProcAddress(hidModule_, "HidD_FreePreparsedData"));
            getCaps_ = reinterpret_cast<HidPGetCaps>(
                GetProcAddress(hidModule_, "HidP_GetCaps"));
        }
    }

    ~Win32Backend() override
    {
        if(hidModule_ != nullptr)
            FreeLibrary(hidModule_);
    }

    bool ExportsAvailable(std::string* error) const
    {
        if(getAttributes_ != nullptr && getPreparsedData_ != nullptr &&
           freePreparsedData_ != nullptr && getCaps_ != nullptr)
            return true;
        if(error != nullptr)
            *error = "hid.dll is missing one or more DP104 HID inspection exports";
        return false;
    }

    bool OpenDevice(const std::string& utf8Path,
                    DeviceHandle& device,
                    Capabilities& capabilities,
                    std::string& error) override
    {
        device = 0;
        if(!ExportsAvailable(&error))
        {
            return false;
        }

        if(utf8Path.empty() || utf8Path.size() > static_cast<std::size_t>(INT_MAX))
        {
            error = "invalid HID path length";
            return false;
        }
        const int pathLength = static_cast<int>(utf8Path.size());
        const int wideLength = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS,
                                                    utf8Path.data(), pathLength,
                                                    nullptr, 0);
        if(wideLength <= 0)
        {
            error = "HID path is not valid UTF-8";
            return false;
        }
        std::wstring widePath(static_cast<std::size_t>(wideLength), L'\0');
        if(MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, utf8Path.data(),
                               pathLength, &widePath[0], wideLength) != wideLength)
        {
            error = "HID path conversion failed";
            return false;
        }

        HANDLE handle = CreateFileW(widePath.c_str(), GENERIC_READ | GENERIC_WRITE,
                                     FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr,
                                     OPEN_EXISTING, FILE_FLAG_OVERLAPPED, nullptr);
        if(handle == INVALID_HANDLE_VALUE)
        {
            error = "CreateFileW failed (" + FormatErrorCode(GetLastError()) + ')';
            return false;
        }

        HIDD_ATTRIBUTES attributes{};
        attributes.Size = sizeof(attributes);
        if(!getAttributes_(handle, &attributes))
        {
            error = "HidD_GetAttributes failed (" + FormatErrorCode(GetLastError()) + ')';
            CloseHandle(handle);
            return false;
        }

        PHIDP_PREPARSED_DATA preparsedData = nullptr;
        if(!getPreparsedData_(handle, &preparsedData))
        {
            error = "HidD_GetPreparsedData failed (" + FormatErrorCode(GetLastError()) + ')';
            CloseHandle(handle);
            return false;
        }

        HIDP_CAPS hidCaps{};
        const NTSTATUS capsStatus = getCaps_(preparsedData, &hidCaps);
        freePreparsedData_(preparsedData);
        if(capsStatus != HIDP_STATUS_SUCCESS)
        {
            error = "HidP_GetCaps failed (" + FormatErrorCode(
                static_cast<std::uint32_t>(capsStatus)) + ')';
            CloseHandle(handle);
            return false;
        }

        capabilities.vendorId = attributes.VendorID;
        capabilities.productId = attributes.ProductID;
        capabilities.usagePage = hidCaps.UsagePage;
        capabilities.usage = hidCaps.Usage;
        capabilities.inputReportBytes = hidCaps.InputReportByteLength;
        capabilities.outputReportBytes = hidCaps.OutputReportByteLength;
        device = reinterpret_cast<DeviceHandle>(handle);
        return true;
    }

    StartResult StartRead(DeviceHandle device,
                          unsigned char* buffer,
                          std::size_t length) override
    {
        return StartIo(device, buffer, length, false);
    }

    StartResult StartWrite(DeviceHandle device,
                           const unsigned char* buffer,
                           std::size_t length) override
    {
        return StartIo(device, const_cast<unsigned char*>(buffer), length, true);
    }

    WaitOutcome Wait(Operation& operation, int timeoutMs) override
    {
        auto* winOperation = dynamic_cast<WinOperation*>(&operation);
        if(winOperation == nullptr || !winOperation->IsValid() || timeoutMs < 0)
            return {WaitResult::Failed, WAIT_FAILED, ERROR_INVALID_PARAMETER};
        const DWORD result = WaitForSingleObject(winOperation->event,
                                                 static_cast<DWORD>(timeoutMs));
        if(result == WAIT_OBJECT_0)
            return {WaitResult::Signaled, result, ERROR_SUCCESS};
        if(result == WAIT_TIMEOUT)
            return {WaitResult::Timeout, result, ERROR_SUCCESS};
        return {WaitResult::Failed, result, GetLastError()};
    }

    Completion Complete(DeviceHandle device, Operation& operation) override
    {
        auto* winOperation = dynamic_cast<WinOperation*>(&operation);
        if(winOperation == nullptr)
            return {true, false, 0, ERROR_INVALID_PARAMETER};

        DWORD bytesTransferred = 0;
        if(GetOverlappedResult(reinterpret_cast<HANDLE>(device),
                               &winOperation->overlapped,
                               &bytesTransferred, FALSE))
            return {true, true, bytesTransferred, ERROR_SUCCESS};

        const DWORD error = GetLastError();
        if(!HasOverlappedIoCompleted(&winOperation->overlapped))
            return {false, false, 0, error};
        return {true, false, 0, error};
    }

    CancelOutcome Cancel(DeviceHandle device, Operation& operation) override
    {
        auto* winOperation = dynamic_cast<WinOperation*>(&operation);
        if(winOperation == nullptr)
            return {CancelResult::Failed, ERROR_INVALID_PARAMETER};
        if(CancelIoEx(reinterpret_cast<HANDLE>(device), &winOperation->overlapped))
            return {CancelResult::Requested, ERROR_SUCCESS};

        const DWORD error = GetLastError();
        if(error == ERROR_NOT_FOUND)
            return {CancelResult::NotFound, error};
        return {CancelResult::Failed, error};
    }

    void CloseDevice(DeviceHandle device) noexcept override
    {
        if(device != 0)
            CloseHandle(reinterpret_cast<HANDLE>(device));
    }

private:
    StartResult StartIo(DeviceHandle device,
                        unsigned char* buffer,
                        std::size_t length,
                        bool write)
    {
        if(buffer == nullptr || length == 0 || length > static_cast<std::size_t>(MAXDWORD))
            return {StartState::Failed, 0, ERROR_INVALID_PARAMETER, nullptr};

        std::unique_ptr<WinOperation> operation(new(std::nothrow) WinOperation());
        if(!operation || !operation->IsValid())
            return {StartState::Failed, 0, GetLastError(), nullptr};

        DWORD immediateBytes = 0;
        BOOL started = FALSE;
        if(write)
        {
            started = WriteFile(reinterpret_cast<HANDLE>(device), buffer,
                                static_cast<DWORD>(length), nullptr,
                                &operation->overlapped);
        }
        else
        {
            started = ReadFile(reinterpret_cast<HANDLE>(device), buffer,
                               static_cast<DWORD>(length), &immediateBytes,
                               &operation->overlapped);
        }

        if(started)
        {
            DWORD bytesTransferred = immediateBytes;
            if(GetOverlappedResult(reinterpret_cast<HANDLE>(device),
                                   &operation->overlapped,
                                   &bytesTransferred, FALSE))
                return {StartState::Completed, bytesTransferred, ERROR_SUCCESS, nullptr};

            const DWORD error = GetLastError();
            if(HasOverlappedIoCompleted(&operation->overlapped))
                return {StartState::Failed, 0, error, nullptr};
        }
        else
        {
            const DWORD error = GetLastError();
            if(error != ERROR_IO_PENDING)
                return {StartState::Failed, 0, error, nullptr};
        }

        std::unique_ptr<Operation> pending(operation.release());
        return {StartState::Pending, 0, ERROR_IO_PENDING, std::move(pending)};
    }

    HMODULE hidModule_ = nullptr;
    HidDGetAttributes getAttributes_ = nullptr;
    HidDGetPreparsedData getPreparsedData_ = nullptr;
    HidDFreePreparsedData freePreparsedData_ = nullptr;
    HidPGetCaps getCaps_ = nullptr;
};

std::shared_ptr<Dp104WindowsHidIo::Backend> GetWin32Backend()
{
    static std::shared_ptr<Dp104WindowsHidIo::Backend> backend =
        std::make_shared<Win32Backend>();
    return backend;
}

#endif // defined(_WIN32)

} // namespace

struct Dp104WindowsHidIo::Session
{
    std::string canonicalPath;
    std::shared_ptr<Backend> backend;
    DeviceHandle device = 0;
    Capabilities capabilities;
    std::vector<unsigned char> readBuffer;
    std::vector<unsigned char> writeBuffer;
    std::unique_ptr<Operation> pendingRead;
    std::unique_ptr<Operation> pendingWrite;
    bool readyRead = false;
    std::size_t readyReadBytes = 0;
    std::atomic<bool> quarantined{false};
    std::shared_ptr<Session> processLifetimeAnchor;
};

struct Dp104WindowsHidIo::Registry
{
    std::mutex mutex;
    std::set<std::string> activePaths;
    std::array<std::shared_ptr<Session>, kMaxTrackedSessions> quarantinedSessions{};
};

struct Dp104WindowsHidIo::CancellationResolution
{
    CancelOutcome cancel;
    WaitOutcome wait;
    Completion completion;
};

Dp104WindowsHidIo::Dp104WindowsHidIo(std::shared_ptr<Session> session)
    : session_(std::move(session))
{
}

Dp104WindowsHidIo::~Dp104WindowsHidIo()
{
    Close();
}

std::unique_ptr<Dp104WindowsHidIo> Dp104WindowsHidIo::Open(
    const std::string& utf8Path,
    std::string* error)
{
#if defined(_WIN32)
    return OpenWithBackendForTesting(utf8Path, GetWin32Backend(), error);
#else
    (void)utf8Path;
    if(error != nullptr)
        *error = "DP104 Win32 HID I/O is unavailable on this platform";
    return nullptr;
#endif
}

bool Dp104WindowsHidIo::Win32SystemExportsAvailableForTesting(std::string* error)
{
    if(error != nullptr)
        error->clear();
#if defined(_WIN32)
    const std::shared_ptr<Backend> backend = GetWin32Backend();
    const auto* nativeBackend = dynamic_cast<const Win32Backend*>(backend.get());
    if(nativeBackend == nullptr)
    {
        if(error != nullptr)
            *error = "Win32 HID backend factory returned an unexpected implementation";
        return false;
    }
    return nativeBackend->ExportsAvailable(error);
#else
    if(error != nullptr)
        *error = "Win32 HID system exports are unavailable on this platform";
    return false;
#endif
}

std::unique_ptr<Dp104WindowsHidIo> Dp104WindowsHidIo::OpenWithBackendForTesting(
    const std::string& utf8Path,
    std::shared_ptr<Backend> backend,
    std::string* error)
{
    if(error != nullptr)
        error->clear();
    if(!backend)
    {
        if(error != nullptr)
            *error = "HID backend is null";
        return nullptr;
    }

    const std::string canonicalPath = CanonicalPath(utf8Path);
    if(canonicalPath.empty())
    {
        if(error != nullptr)
            *error = "HID path is empty";
        return nullptr;
    }

    Registry& registry = GetRegistry();
    {
        std::lock_guard<std::mutex> lock(registry.mutex);
        ReapPathLocked(registry, canonicalPath);
        if(registry.activePaths.find(canonicalPath) != registry.activePaths.end())
        {
            if(error != nullptr)
                *error = "DP104 HID path is already open";
            return nullptr;
        }
        std::size_t quarantinedCount = 0;
        for(const auto& quarantined : registry.quarantinedSessions)
        {
            if(!quarantined)
                continue;
            ++quarantinedCount;
            if(quarantined->canonicalPath == canonicalPath)
            {
                if(error != nullptr)
                    *error = "DP104 HID path is quarantined until pending I/O completes";
                return nullptr;
            }
        }
        if(registry.activePaths.size() + quarantinedCount >= kMaxTrackedSessions)
        {
            if(error != nullptr)
                *error = "DP104 HID session limit reached while I/O remains quarantined";
            return nullptr;
        }
        registry.activePaths.insert(canonicalPath);
    }

    DeviceHandle device = 0;
    Capabilities capabilities;
    std::string openError;
    if(!backend->OpenDevice(utf8Path, device, capabilities, openError) || device == 0)
    {
        if(device != 0)
            backend->CloseDevice(device);
        std::lock_guard<std::mutex> lock(registry.mutex);
        registry.activePaths.erase(canonicalPath);
        if(error != nullptr)
            *error = openError.empty() ? "HID device open failed" : openError;
        return nullptr;
    }

    if(!IsDp104(capabilities))
    {
        backend->CloseDevice(device);
        std::lock_guard<std::mutex> lock(registry.mutex);
        registry.activePaths.erase(canonicalPath);
        if(error != nullptr)
            *error = "HID interface capabilities do not match DP104 E560:E104 FF60:61 reports";
        return nullptr;
    }

    std::shared_ptr<Session> session;
    try
    {
        session = std::make_shared<Session>();
        session->canonicalPath = canonicalPath;
        session->backend = std::move(backend);
        session->device = device;
        session->capabilities = capabilities;
        session->readBuffer.resize(capabilities.inputReportBytes);
        session->writeBuffer.resize(capabilities.outputReportBytes);
        return std::unique_ptr<Dp104WindowsHidIo>(
            new Dp104WindowsHidIo(std::move(session)));
    }
    catch(const std::bad_alloc&)
    {
        if(session && session->device != 0)
        {
            session->backend->CloseDevice(session->device);
            session->device = 0;
        }
        else
        {
            backend->CloseDevice(device);
        }
        std::lock_guard<std::mutex> lock(registry.mutex);
        registry.activePaths.erase(canonicalPath);
        if(error != nullptr)
            *error = "HID session allocation failed";
        return nullptr;
    }
}

int Dp104WindowsHidIo::Write(const unsigned char* data, std::size_t length)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto startedAt = std::chrono::steady_clock::now();
    const std::shared_ptr<Session> session = session_;
    if(!session || session->quarantined.load(std::memory_order_acquire) ||
       session->device == 0)
    {
        lastError_ = "write rejected: device closed or quarantined";
        return -1;
    }
    if(data == nullptr || length != session->capabilities.outputReportBytes ||
       session->pendingWrite)
    {
        lastError_ = "write rejected: invalid report length, buffer, or pending write";
        return -1;
    }

    std::copy(data, data + length, session->writeBuffer.begin());

    if(!session->pendingRead && !session->readyRead)
    {
        std::fill(session->readBuffer.begin(), session->readBuffer.end(),
                  static_cast<unsigned char>(0u));
        StartResult readStart = session->backend->StartRead(
            session->device, session->readBuffer.data(), session->readBuffer.size());
        if(readStart.state == StartState::Failed)
        {
            lastError_ = "read pre-arm failed error=" + FormatErrorCode(readStart.errorCode);
            if(IsTerminalDeviceError(readStart.errorCode))
            {
                std::string closeTrace;
                CloseTerminalSession(session, closeTrace);
                if(!closeTrace.empty())
                    lastError_ += "; " + closeTrace;
            }
            return -1;
        }
        if(readStart.state == StartState::Completed)
        {
            session->readyRead = true;
            session->readyReadBytes = readStart.bytesTransferred;
        }
        else if(readStart.operation)
        {
            session->pendingRead = std::move(readStart.operation);
        }
        else
        {
            lastError_ = "read pre-arm returned pending without operation";
            return -1;
        }
    }

    auto cancelPrimedRead = [&]()
    {
        if(!session->pendingRead)
            return false;
        CancellationResolution cancellation = CancelAndObserve(
            session, *session->pendingRead);
        const bool stillPending = !cancellation.completion.complete;
        const WaitOutcome noInitialWait{WaitResult::Failed, 0u, 0u};
        const std::string trace = FormatCancellationTrace(
            "write-failure-read", noInitialWait, cancellation.cancel,
            cancellation.wait, cancellation.completion,
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - startedAt).count(), stillPending);
        if(stillPending)
            QuarantineSession(session);
        else
            session->pendingRead.reset();
        if(lastError_.empty())
            lastError_ = trace;
        else
            lastError_ += "; " + trace;
        return stillPending;
    };

    StartResult start = session->backend->StartWrite(
        session->device, session->writeBuffer.data(), session->writeBuffer.size());
    if(start.state == StartState::Failed)
    {
        lastError_ = "write start failed error=" + FormatErrorCode(start.errorCode);
        const bool stillPending = cancelPrimedRead();
        if(IsTerminalDeviceError(start.errorCode) && !stillPending)
        {
            std::string closeTrace;
            CloseTerminalSession(session, closeTrace);
            if(!closeTrace.empty())
                lastError_ += "; " + closeTrace;
        }
        return -1;
    }
    if(start.state == StartState::Completed)
    {
        lastError_.clear();
        if(start.bytesTransferred == length)
            return static_cast<int>(length);
        lastError_ = "write completed with unexpected length bytes=" +
            std::to_string(start.bytesTransferred);
        cancelPrimedRead();
        return -1;
    }
    if(!start.operation)
    {
        lastError_ = "write start returned pending without operation";
        cancelPrimedRead();
        return -1;
    }
    session->pendingWrite = std::move(start.operation);

    const WaitOutcome firstWait = session->backend->Wait(
        *session->pendingWrite, kWriteTimeoutMs);
    Completion completion = session->backend->Complete(
        session->device, *session->pendingWrite);
    if(completion.complete)
    {
        session->pendingWrite.reset();
        if(firstWait.result == WaitResult::Signaled && completion.succeeded &&
           completion.bytesTransferred == length)
        {
            lastError_.clear();
            return static_cast<int>(length);
        }

        const bool lateWriteSuccess = completion.succeeded &&
            completion.bytesTransferred == length;
        lastError_ = "write wait=" + std::string(WaitName(firstWait.result)) +
            "/0x" + FormatErrorCode(firstWait.nativeResult) +
            " waitError=" + FormatErrorCode(firstWait.errorCode) +
            " writeCompletion=" + (lateWriteSuccess ? "success-after-unsignaled-wait" :
                (completion.succeeded ? "success-short" : "failure")) +
            " bytes=" + std::to_string(completion.bytesTransferred) +
            " completionError=" + FormatErrorCode(completion.errorCode) +
            " elapsedMs=" + std::to_string(std::chrono::duration_cast<
                std::chrono::milliseconds>(std::chrono::steady_clock::now() - startedAt).count());
        if(IsTerminalDeviceError(completion.errorCode))
        {
            std::string closeTrace;
            CloseTerminalSession(session, closeTrace);
            if(!closeTrace.empty())
                lastError_ += "; " + closeTrace;
        }
        cancelPrimedRead();
        return -1;
    }

    CancellationResolution cancellation = CancelAndObserve(session, *session->pendingWrite);
    const bool writeStillPending = !cancellation.completion.complete;
    lastError_ = FormatCancellationTrace(
        "write", firstWait, cancellation.cancel, cancellation.wait,
        cancellation.completion,
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - startedAt).count(), writeStillPending);

    if(writeStillPending)
    {
        QuarantineSession(session);
        cancelPrimedRead();
        return -1;
    }

    session->pendingWrite.reset();
    if(cancellation.completion.succeeded &&
       cancellation.completion.bytesTransferred == length &&
       firstWait.result == WaitResult::Signaled)
    {
        lastError_ += " writeCompletion=success-after-signaled-wait";
        return static_cast<int>(length);
    }

    if(cancellation.completion.succeeded &&
       cancellation.completion.bytesTransferred == length &&
       firstWait.result != WaitResult::Signaled)
        lastError_ += " writeCompletion=success-after-unsignaled-wait";

    const bool readStillPending = cancelPrimedRead();
    if(IsTerminalDeviceError(cancellation.completion.errorCode) && !readStillPending)
    {
        std::string closeTrace;
        CloseTerminalSession(session, closeTrace);
        if(!closeTrace.empty())
            lastError_ += "; " + closeTrace;
    }
    return -1;
}

int Dp104WindowsHidIo::Read(unsigned char* data, std::size_t length, int timeoutMs)
{
    std::lock_guard<std::mutex> lock(mutex_);
    const auto startedAt = std::chrono::steady_clock::now();
    const std::shared_ptr<Session> session = session_;
    if(!session || session->quarantined.load(std::memory_order_acquire) ||
       session->device == 0)
    {
        lastError_ = "read rejected: device closed or quarantined";
        return -1;
    }
    if(data == nullptr || length != session->capabilities.inputReportBytes - 1u ||
       timeoutMs < 0)
    {
        lastError_ = "read rejected: invalid payload length, timeout, or buffer";
        return -1;
    }

    auto copyPayload = [&](std::size_t bytesTransferred) -> int
    {
        if(bytesTransferred != session->capabilities.inputReportBytes ||
           session->readBuffer[0] != 0u)
        {
            lastError_ = "read completed with invalid report id or length bytes=" +
                std::to_string(bytesTransferred);
            return -1;
        }
        std::copy(session->readBuffer.begin() + 1,
                  session->readBuffer.begin() + 1 + length, data);
        return static_cast<int>(length);
    };

    if(session->readyRead)
    {
        const std::size_t bytesTransferred = session->readyReadBytes;
        session->readyRead = false;
        session->readyReadBytes = 0;
        lastError_.clear();
        return copyPayload(bytesTransferred);
    }

    if(!session->pendingRead)
    {
        std::fill(session->readBuffer.begin(), session->readBuffer.end(),
                  static_cast<unsigned char>(0u));
        StartResult start = session->backend->StartRead(
            session->device, session->readBuffer.data(), session->readBuffer.size());
        if(start.state == StartState::Failed)
        {
            lastError_ = "read start failed error=" + FormatErrorCode(start.errorCode);
            if(IsTerminalDeviceError(start.errorCode))
            {
                std::string closeTrace;
                CloseTerminalSession(session, closeTrace);
                if(!closeTrace.empty())
                    lastError_ += "; " + closeTrace;
            }
            return -1;
        }
        if(start.state == StartState::Completed)
        {
            lastError_.clear();
            return copyPayload(start.bytesTransferred);
        }
        if(!start.operation)
        {
            lastError_ = "read start returned pending without operation";
            return -1;
        }
        session->pendingRead = std::move(start.operation);
    }

    const WaitOutcome firstWait = session->backend->Wait(
        *session->pendingRead, timeoutMs);
    Completion completion = session->backend->Complete(
        session->device, *session->pendingRead);
    if(completion.complete)
    {
        session->pendingRead.reset();
        if(firstWait.result == WaitResult::Signaled)
            lastError_.clear();
        else
            lastError_ = "read completed after wait " + std::string(WaitName(firstWait.result)) +
                " waitError=" + FormatErrorCode(firstWait.errorCode) +
                " completionError=" + FormatErrorCode(completion.errorCode) +
                " elapsedMs=" + std::to_string(std::chrono::duration_cast<
                    std::chrono::milliseconds>(std::chrono::steady_clock::now() - startedAt).count());
        if(!completion.succeeded)
        {
            if(IsTerminalDeviceError(completion.errorCode))
            {
                std::string closeTrace;
                CloseTerminalSession(session, closeTrace);
                if(!closeTrace.empty())
                    lastError_ += "; " + closeTrace;
            }
            return -1;
        }
        return copyPayload(completion.bytesTransferred);
    }

    CancellationResolution cancellation = CancelAndObserve(session, *session->pendingRead);
    const bool stillPending = !cancellation.completion.complete;
    lastError_ = FormatCancellationTrace(
        "read", firstWait, cancellation.cancel, cancellation.wait,
        cancellation.completion,
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - startedAt).count(), stillPending);

    if(stillPending)
    {
        QuarantineSession(session);
        return firstWait.result == WaitResult::Timeout ? 0 : -1;
    }

    session->pendingRead.reset();
    if(cancellation.completion.succeeded)
        return copyPayload(cancellation.completion.bytesTransferred);
    if(IsTerminalDeviceError(cancellation.completion.errorCode))
    {
        std::string closeTrace;
        CloseTerminalSession(session, closeTrace);
        if(!closeTrace.empty())
            lastError_ += "; " + closeTrace;
        return -1;
    }
    if(cancellation.completion.errorCode == kErrorOperationAborted &&
       firstWait.result == WaitResult::Timeout)
        return 0;
    return firstWait.result == WaitResult::Timeout ? 0 : -1;
}

void Dp104WindowsHidIo::Close()
{
    std::lock_guard<std::mutex> lock(mutex_);
    const std::shared_ptr<Session> session = session_;
    if(!session)
        return;
    if(session->quarantined.load(std::memory_order_acquire))
    {
        session_.reset();
        return;
    }
    std::string trace;
    CloseTerminalSession(session, trace);
    if(!trace.empty())
        lastError_ = trace;
    session_.reset();
}

bool Dp104WindowsHidIo::IsOpen() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return session_ != nullptr &&
        !session_->quarantined.load(std::memory_order_acquire) &&
        session_->device != 0;
}

std::string Dp104WindowsHidIo::LastError() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return lastError_;
}

std::string Dp104WindowsHidIo::CanonicalPath(const std::string& utf8Path)
{
    std::string canonical = utf8Path;
    std::transform(canonical.begin(), canonical.end(), canonical.begin(),
        [](unsigned char character)
        {
            if(character >= 'A' && character <= 'Z')
                return static_cast<char>(character - 'A' + 'a');
            return static_cast<char>(character);
        });
    return canonical;
}

Dp104WindowsHidIo::Registry& Dp104WindowsHidIo::GetRegistry()
{
    /* Intentionally process-lifetime: quarantined OVERLAPPED state must not
     * be destroyed during static shutdown while an IRP is unsettled. */
    static Registry* registry = new Registry();
    return *registry;
}

bool Dp104WindowsHidIo::ReapPathLocked(
    Registry& registry,
    const std::string& canonicalPath)
{
    bool unsettled = false;
    for(std::shared_ptr<Session>& session : registry.quarantinedSessions)
    {
        if(!session || session->canonicalPath != canonicalPath)
            continue;

        auto observe = [&](std::unique_ptr<Operation>& operation)
        {
            if(!operation)
                return true;
            const Completion completion = session->backend->Complete(
                session->device, *operation);
            if(!completion.complete)
                return false;
            operation.reset();
            return true;
        };

        const bool readDone = observe(session->pendingRead);
        const bool writeDone = observe(session->pendingWrite);
        if(!readDone || !writeDone)
        {
            unsettled = true;
            continue;
        }

        if(session->device != 0)
        {
            session->backend->CloseDevice(session->device);
            session->device = 0;
        }
        session.reset();
    }
    return unsettled;
}

void Dp104WindowsHidIo::QuarantineSession(const std::shared_ptr<Session>& session)
{
    if(!session)
        return;
    Registry& registry = GetRegistry();
    std::lock_guard<std::mutex> lock(registry.mutex);
    if(session->quarantined.load(std::memory_order_acquire))
        return;
    for(std::shared_ptr<Session>& quarantined : registry.quarantinedSessions)
    {
        if(quarantined)
            continue;
        session->quarantined.store(true, std::memory_order_release);
        registry.activePaths.erase(session->canonicalPath);
        quarantined = session;
        return;
    }

    /* The tracked-session admission limit should make this unreachable. Retain
     * ownership and keep the active-path reservation if that invariant fails. */
    session->quarantined.store(true, std::memory_order_release);
    session->processLifetimeAnchor = session;
}

Dp104WindowsHidIo::CancellationResolution Dp104WindowsHidIo::CancelAndObserve(
    const std::shared_ptr<Session>& session,
    Operation& operation)
{
    CancellationResolution result;
    result.cancel = session->backend->Cancel(session->device, operation);
    result.wait = session->backend->Wait(operation, kCancellationGraceMs);
    result.completion = session->backend->Complete(session->device, operation);
    return result;
}

bool Dp104WindowsHidIo::CloseTerminalSession(
    const std::shared_ptr<Session>& session,
    std::string& trace)
{
    if(!session)
        return true;

    bool unsettled = false;
    auto cancel = [&](std::unique_ptr<Operation>& operation, const char* name)
    {
        if(!operation)
            return;
        CancellationResolution cancellation = CancelAndObserve(session, *operation);
        const bool operationUnsettled = !cancellation.completion.complete;
        if(operationUnsettled)
            unsettled = true;
        else
            operation.reset();

        const WaitOutcome noInitialWait{WaitResult::Failed, 0u, 0u};
        const std::string item = FormatCancellationTrace(
            name, noInitialWait, cancellation.cancel, cancellation.wait,
            cancellation.completion, 0, operationUnsettled);
        if(!trace.empty())
            trace += "; ";
        trace += item;
    };

    cancel(session->pendingRead, "close-read");
    cancel(session->pendingWrite, "close-write");
    if(unsettled)
    {
        QuarantineSession(session);
        return false;
    }

    if(session->device != 0)
    {
        session->backend->CloseDevice(session->device);
        session->device = 0;
    }
    Registry& registry = GetRegistry();
    std::lock_guard<std::mutex> lock(registry.mutex);
    registry.activePaths.erase(session->canonicalPath);
    return true;
}

} // namespace openrgb
} // namespace dp104
