#ifndef DP104_WINDOWS_HID_IO_H
#define DP104_WINDOWS_HID_IO_H

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

namespace dp104
{
namespace openrgb
{

/* DP104-only Win32 HID I/O. This deliberately does not replace HIDAPI for
 * other OpenRGB devices. A timed-out overlapped operation is either observed
 * complete before its storage is released or retained in a path quarantine. */
class Dp104WindowsHidIo final
{
public:
    using DeviceHandle = std::uintptr_t;

    struct Capabilities
    {
        std::uint16_t vendorId = 0;
        std::uint16_t productId = 0;
        std::uint16_t usagePage = 0;
        std::uint16_t usage = 0;
        std::uint16_t inputReportBytes = 0;
        std::uint16_t outputReportBytes = 0;
    };

    class Operation
    {
    public:
        virtual ~Operation() = default;
    };

    enum class StartState
    {
        Completed,
        Pending,
        Failed
    };

    struct StartResult
    {
        StartState state = StartState::Failed;
        std::size_t bytesTransferred = 0;
        std::uint32_t errorCode = 0;
        std::unique_ptr<Operation> operation;
    };

    enum class WaitResult
    {
        Signaled,
        Timeout,
        Failed
    };

    struct WaitOutcome
    {
        WaitResult result = WaitResult::Failed;
        std::uint32_t nativeResult = 0;
        std::uint32_t errorCode = 0;
    };

    struct Completion
    {
        bool complete = false;
        bool succeeded = false;
        std::size_t bytesTransferred = 0;
        std::uint32_t errorCode = 0;
    };

    enum class CancelResult
    {
        Requested,
        NotFound,
        Failed
    };

    struct CancelOutcome
    {
        CancelResult result = CancelResult::Failed;
        std::uint32_t errorCode = 0;
    };

    /* Injectable seam for portable lifecycle tests. Pending operations own
     * their native OVERLAPPED/event state; the session owns the stable buffer
     * passed to StartRead/StartWrite until Complete reports a terminal result. */
    class Backend
    {
    public:
        virtual ~Backend() = default;

        virtual bool OpenDevice(const std::string& utf8Path,
                                DeviceHandle& device,
                                Capabilities& capabilities,
                                std::string& error) = 0;
        virtual StartResult StartRead(DeviceHandle device,
                                      unsigned char* buffer,
                                      std::size_t length) = 0;
        virtual StartResult StartWrite(DeviceHandle device,
                                       const unsigned char* buffer,
                                       std::size_t length) = 0;
        virtual WaitOutcome Wait(Operation& operation, int timeoutMs) = 0;
        virtual Completion Complete(DeviceHandle device,
                                    Operation& operation) = 0;
        virtual CancelOutcome Cancel(DeviceHandle device,
                                     Operation& operation) = 0;
        virtual void CloseDevice(DeviceHandle device) noexcept = 0;
    };

    static std::unique_ptr<Dp104WindowsHidIo> Open(
        const std::string& utf8Path,
        std::string* error = nullptr);

    /* Loads the system HID exports only; it never opens or queries a device. */
    static bool Win32SystemExportsAvailableForTesting(std::string* error = nullptr);

    /* Available on every platform so lifecycle tests do not require HID hardware. */
    static std::unique_ptr<Dp104WindowsHidIo> OpenWithBackendForTesting(
        const std::string& utf8Path,
        std::shared_ptr<Backend> backend,
        std::string* error = nullptr);

    ~Dp104WindowsHidIo();

    Dp104WindowsHidIo(const Dp104WindowsHidIo&) = delete;
    Dp104WindowsHidIo& operator=(const Dp104WindowsHidIo&) = delete;

    /* Write accepts one full Windows output report (report ID plus payload). */
    int Write(const unsigned char* data, std::size_t length);

    /* Read returns the protocol payload with report ID zero removed. */
    int Read(unsigned char* data, std::size_t length, int timeoutMs);

    void Close();
    bool IsOpen() const;
    std::string LastError() const;

private:
    struct Session;
    struct Registry;
    struct CancellationResolution;

    explicit Dp104WindowsHidIo(std::shared_ptr<Session> session);

    static std::string CanonicalPath(const std::string& utf8Path);
    static Registry& GetRegistry();
    static bool ReapPathLocked(Registry& registry, const std::string& canonicalPath);
    static void QuarantineSession(const std::shared_ptr<Session>& session);
    static CancellationResolution CancelAndObserve(
        const std::shared_ptr<Session>& session,
        Operation& operation);
    static bool CloseTerminalSession(const std::shared_ptr<Session>& session,
                                     std::string& trace);

    mutable std::mutex mutex_;
    std::shared_ptr<Session> session_;
    std::string lastError_;
};

} // namespace openrgb
} // namespace dp104

#endif
