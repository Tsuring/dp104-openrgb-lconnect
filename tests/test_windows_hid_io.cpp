#include "Dp104WindowsHidIo.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace
{
using Io = dp104::openrgb::Dp104WindowsHidIo;

constexpr std::uint32_t kErrorOperationAborted = 995u;
constexpr std::uint32_t kErrorIoIncomplete = 996u;
constexpr std::uint32_t kErrorInvalidHandle = 6u;
constexpr std::uint32_t kErrorDeviceNotConnected = 1167u;
constexpr std::uint32_t kWaitObject = 0u;
constexpr std::uint32_t kWaitTimeout = 258u;

int g_failures = 0;

void Check(bool condition, const char* expression, int line)
{
    if(!condition)
    {
        std::cerr << "FAIL line " << line << ": " << expression << '\n';
        ++g_failures;
    }
}

#define CHECK(expression) Check((expression), #expression, __LINE__)

Io::Capabilities ValidCapabilities()
{
    Io::Capabilities capabilities;
    capabilities.vendorId = 0xe560u;
    capabilities.productId = 0xe104u;
    capabilities.usagePage = 0xff60u;
    capabilities.usage = 0x0061u;
    capabilities.inputReportBytes = 33u;
    capabilities.outputReportBytes = 33u;
    return capabilities;
}

std::array<unsigned char, 33> Report(unsigned char seed = 0x20u)
{
    std::array<unsigned char, 33> report{};
    report[0] = 0u;
    for(std::size_t index = 1; index < report.size(); ++index)
        report[index] = static_cast<unsigned char>(seed + index - 1u);
    return report;
}

enum class PlanStart
{
    Immediate,
    Pending,
    Failed
};

struct Plan
{
    PlanStart start = PlanStart::Immediate;
    std::size_t bytes = 33u;
    bool initialWaitTimeout = false;
    bool completeBeforeInitialTimeout = false;
    bool completeOnWait = true;
    bool completeOnCancel = false;
    bool cancelNotFound = false;
    bool cancelFails = false;
    bool completionSuccess = true;
    std::uint32_t completionError = kErrorOperationAborted;
    std::uint32_t incompleteError = kErrorIoIncomplete;
    std::uint32_t startError = 1u;
    std::array<unsigned char, 33> report = Report();
};

struct FakeIoState
{
    bool read = false;
    bool terminal = false;
    bool succeeded = false;
    bool cancelRequested = false;
    std::size_t bytes = 0;
    std::uint32_t errorCode = 0;
    unsigned char* mutableBuffer = nullptr;
    const unsigned char* constBuffer = nullptr;
    std::size_t length = 0;
    std::vector<unsigned char> writeSnapshot;
    Plan plan;
    std::vector<std::string>* events = nullptr;
    int destroyCount = 0;
    int waitCount = 0;
};

class FakeOperation final : public Io::Operation
{
public:
    explicit FakeOperation(std::shared_ptr<FakeIoState> state)
        : state_(std::move(state))
    {
    }

    ~FakeOperation() override
    {
        ++state_->destroyCount;
        if(state_->events != nullptr)
            state_->events->push_back(state_->read
                ? "read-operation-destroy" : "write-operation-destroy");
    }

    const std::shared_ptr<FakeIoState>& State() const
    {
        return state_;
    }

private:
    std::shared_ptr<FakeIoState> state_;
};

class FakeBackend final : public Io::Backend
{
public:
    bool OpenDevice(const std::string& path,
                    Io::DeviceHandle& device,
                    Io::Capabilities& capabilities,
                    std::string& error) override
    {
        ++openCalls;
        openedPaths.push_back(path);
        if(openFails)
        {
            error = "fake open failure";
            device = 0;
            return false;
        }
        device = nextHandle++;
        capabilities = caps;
        return true;
    }

    Io::StartResult StartRead(Io::DeviceHandle,
                              unsigned char* buffer,
                              std::size_t length) override
    {
        ++readStarts;
        events.push_back("read-start");
        if(readPlans.empty())
            return Start(Plan{}, true, buffer, nullptr, length);
        Plan plan = std::move(readPlans.front());
        readPlans.pop_front();
        return Start(std::move(plan), true, buffer, nullptr, length);
    }

    Io::StartResult StartWrite(Io::DeviceHandle,
                               const unsigned char* buffer,
                               std::size_t length) override
    {
        ++writeStarts;
        events.push_back("write-start");
        if(writePlans.empty())
            return Start(Plan{}, false, nullptr, buffer, length);
        Plan plan = std::move(writePlans.front());
        writePlans.pop_front();
        return Start(std::move(plan), false, nullptr, buffer, length);
    }

    Io::WaitOutcome Wait(Io::Operation& operation, int timeoutMs) override
    {
        CHECK(timeoutMs >= 0);
        CHECK(timeoutMs <= 1000);
        waitTimeouts.push_back(timeoutMs);
        const auto state = OperationState(operation);
        ++state->waitCount;
        if(state->waitCount == 1 && state->plan.initialWaitTimeout)
        {
            if(state->plan.completeBeforeInitialTimeout)
                CompleteState(state, state->plan.completionSuccess,
                              state->plan.bytes, state->plan.completionError);
            return {Io::WaitResult::Timeout, kWaitTimeout, 0u};
        }
        if(state->terminal)
            return {Io::WaitResult::Signaled, kWaitObject, 0u};
        if(state->plan.completeOnWait)
            CompleteState(state, state->plan.completionSuccess,
                          state->plan.bytes, state->plan.completionError);
        if(state->terminal)
            return {Io::WaitResult::Signaled, kWaitObject, 0u};
        return {Io::WaitResult::Timeout, kWaitTimeout, 0u};
    }

    Io::Completion Complete(Io::DeviceHandle, Io::Operation& operation) override
    {
        const auto state = OperationState(operation);
        if(!state->terminal)
            return {false, false, 0u, state->plan.incompleteError};
        events.push_back(state->read ? "read-complete-terminal" : "write-complete-terminal");
        return {true, state->succeeded, state->bytes, state->errorCode};
    }

    Io::CancelOutcome Cancel(Io::DeviceHandle, Io::Operation& operation) override
    {
        const auto state = OperationState(operation);
        ++cancelCalls;
        state->cancelRequested = true;
        events.push_back(state->read ? "read-cancel" : "write-cancel");
        if(state->plan.completeOnCancel)
            CompleteState(state, state->plan.completionSuccess,
                          state->plan.bytes, state->plan.completionError);
        if(state->plan.cancelNotFound)
            return {Io::CancelResult::NotFound, 1168u};
        if(state->plan.cancelFails)
            return {Io::CancelResult::Failed, 5u};
        return {Io::CancelResult::Requested, 0u};
    }

    void CloseDevice(Io::DeviceHandle) noexcept override
    {
        ++closeCalls;
        events.push_back("device-close");
    }

    std::shared_ptr<FakeIoState> LastRead() const
    {
        for(auto iterator = operations.rbegin(); iterator != operations.rend(); ++iterator)
        {
            if((*iterator)->read)
                return *iterator;
        }
        return nullptr;
    }

    std::shared_ptr<FakeIoState> LastWrite() const
    {
        for(auto iterator = operations.rbegin(); iterator != operations.rend(); ++iterator)
        {
            if(!(*iterator)->read)
                return *iterator;
        }
        return nullptr;
    }

    Io::Capabilities caps = ValidCapabilities();
    bool openFails = false;
    int openCalls = 0;
    int readStarts = 0;
    int writeStarts = 0;
    int cancelCalls = 0;
    int closeCalls = 0;
    Io::DeviceHandle nextHandle = 1u;
    std::deque<Plan> readPlans;
    std::deque<Plan> writePlans;
    std::vector<std::shared_ptr<FakeIoState>> operations;
    std::vector<std::string> events;
    std::vector<std::string> openedPaths;
    std::vector<int> waitTimeouts;

private:
    std::shared_ptr<FakeIoState> OperationState(Io::Operation& operation)
    {
        auto* fakeOperation = dynamic_cast<FakeOperation*>(&operation);
        CHECK(fakeOperation != nullptr);
        return fakeOperation == nullptr ? nullptr : fakeOperation->State();
    }

    static void CompleteState(const std::shared_ptr<FakeIoState>& state,
                              bool succeeded,
                              std::size_t bytes,
                              std::uint32_t errorCode)
    {
        state->terminal = true;
        state->succeeded = succeeded;
        state->bytes = bytes;
        state->errorCode = succeeded ? 0u : errorCode;
        if(state->read && state->mutableBuffer != nullptr && bytes > 0)
        {
            const std::size_t copied = std::min(bytes, state->plan.report.size());
            std::copy_n(state->plan.report.begin(), copied, state->mutableBuffer);
        }
    }

    Io::StartResult Start(Plan plan,
                          bool read,
                          unsigned char* mutableBuffer,
                          const unsigned char* constBuffer,
                          std::size_t length)
    {
        if(plan.start == PlanStart::Failed)
            return {Io::StartState::Failed, 0u, plan.startError, nullptr};

        if(plan.start == PlanStart::Immediate)
        {
            if(read && mutableBuffer != nullptr)
            {
                const std::size_t copied = std::min(plan.bytes, plan.report.size());
                std::copy_n(plan.report.begin(), copied, mutableBuffer);
            }
            return {Io::StartState::Completed, plan.bytes, 0u, nullptr};
        }

        auto state = std::make_shared<FakeIoState>();
        state->read = read;
        state->mutableBuffer = mutableBuffer;
        state->constBuffer = constBuffer;
        state->length = length;
        state->plan = std::move(plan);
        state->events = &events;
        if(constBuffer != nullptr)
            state->writeSnapshot.assign(constBuffer, constBuffer + length);
        operations.push_back(state);
        std::unique_ptr<Io::Operation> operation(new FakeOperation(state));
        return {Io::StartState::Pending, 0u, 997u, std::move(operation)};
    }
};

std::unique_ptr<Io> OpenFake(const std::shared_ptr<FakeBackend>& backend,
                             const std::string& path,
                             std::string* error = nullptr)
{
    return Io::OpenWithBackendForTesting(path, backend, error);
}

void TestImmediateReadPrearmAndReportId()
{
    auto backend = std::make_shared<FakeBackend>();
    Plan read;
    read.start = PlanStart::Immediate;
    read.report = Report(0x40u);
    backend->readPlans.push_back(read);
    Plan write;
    write.start = PlanStart::Immediate;
    backend->writePlans.push_back(write);

    std::unique_ptr<Io> io = OpenFake(backend, "dp104://immediate-read");
    CHECK(io != nullptr);
    if(!io)
        return;

    auto request = Report(0x70u);
    const unsigned char* callerBuffer = request.data();
    CHECK(io->Write(request.data(), request.size()) == 33);
    CHECK(backend->events.size() >= 2u);
    CHECK(backend->events[0] == "read-start");
    CHECK(backend->events[1] == "write-start");

    std::array<unsigned char, 32> response{};
    CHECK(io->Read(response.data(), response.size(), 100) == 32);
    CHECK(response[0] == 0x40u);
    CHECK(response[31] == static_cast<unsigned char>(0x40u + 31u));
    CHECK(backend->readStarts == 1);
    CHECK(backend->writeStarts == 1);
    CHECK(backend->LastWrite() == nullptr);
    CHECK(io->IsOpen());
    CHECK(callerBuffer == request.data());
    io->Close();
    CHECK(backend->closeCalls == 1);
}

void TestPendingReadIsPrimedBeforeWriteAndReused()
{
    auto backend = std::make_shared<FakeBackend>();
    Plan read;
    read.start = PlanStart::Pending;
    read.completeOnWait = true;
    read.report = Report(0x50u);
    backend->readPlans.push_back(read);
    Plan write;
    write.start = PlanStart::Pending;
    write.completeOnWait = true;
    write.bytes = 33u;
    backend->writePlans.push_back(write);

    std::unique_ptr<Io> io = OpenFake(backend, "dp104://primed-pending");
    CHECK(io != nullptr);
    if(!io)
        return;

    auto request = Report(0x71u);
    CHECK(io->Write(request.data(), request.size()) == 33);
    CHECK(backend->events[0] == "read-start");
    CHECK(backend->events[1] == "write-start");
    CHECK(backend->readStarts == 1);

    std::array<unsigned char, 32> response{};
    CHECK(io->Read(response.data(), response.size(), 100) == 32);
    CHECK(response[0] == 0x50u);
    CHECK(backend->readStarts == 1);
    CHECK(backend->LastRead()->destroyCount == 1);
    CHECK(io->IsOpen());
    io->Close();
    CHECK(backend->closeCalls == 1);
}

void TestCleanReadTimeoutCanRetryOnSameSession()
{
    auto backend = std::make_shared<FakeBackend>();
    Plan firstRead;
    firstRead.start = PlanStart::Pending;
    firstRead.initialWaitTimeout = true;
    firstRead.completeOnWait = false;
    firstRead.completeOnCancel = true;
    firstRead.completionSuccess = false;
    firstRead.completionError = kErrorOperationAborted;
    backend->readPlans.push_back(firstRead);

    Plan firstWrite;
    firstWrite.start = PlanStart::Immediate;
    backend->writePlans.push_back(firstWrite);

    Plan secondRead;
    secondRead.start = PlanStart::Pending;
    secondRead.completeOnWait = true;
    secondRead.report = Report(0x60u);
    backend->readPlans.push_back(secondRead);
    Plan secondWrite;
    secondWrite.start = PlanStart::Immediate;
    backend->writePlans.push_back(secondWrite);

    std::unique_ptr<Io> io = OpenFake(backend, "dp104://clean-timeout-retry");
    CHECK(io != nullptr);
    if(!io)
        return;

    auto request = Report(0x72u);
    CHECK(io->Write(request.data(), request.size()) == 33);
    std::array<unsigned char, 32> response{};
    CHECK(io->Read(response.data(), response.size(), 100) == 0);
    CHECK(io->IsOpen());
    CHECK(backend->LastRead()->destroyCount == 1);
    CHECK(io->LastError().find("cancel=requested") != std::string::npos);

    CHECK(io->Write(request.data(), request.size()) == 33);
    CHECK(backend->readStarts == 2);
    CHECK(io->Read(response.data(), response.size(), 100) == 32);
    CHECK(response[0] == 0x60u);
    CHECK(io->IsOpen());
    io->Close();
}

void TestWriteFailureCancelsBothOperations()
{
    auto backend = std::make_shared<FakeBackend>();
    Plan read;
    read.start = PlanStart::Pending;
    read.completeOnWait = false;
    read.completeOnCancel = true;
    read.completionSuccess = false;
    read.completionError = kErrorOperationAborted;
    backend->readPlans.push_back(read);

    Plan write;
    write.start = PlanStart::Pending;
    write.initialWaitTimeout = true;
    write.completeOnWait = false;
    write.completeOnCancel = true;
    write.completionSuccess = false;
    write.completionError = kErrorOperationAborted;
    backend->writePlans.push_back(write);

    std::unique_ptr<Io> io = OpenFake(backend, "dp104://write-failure-cancel");
    CHECK(io != nullptr);
    if(!io)
        return;

    auto request = Report(0x73u);
    CHECK(io->Write(request.data(), request.size()) == -1);
    CHECK(backend->cancelCalls == 2);
    CHECK(backend->LastRead()->cancelRequested);
    CHECK(backend->LastWrite()->cancelRequested);
    CHECK(backend->LastRead()->destroyCount == 1);
    CHECK(backend->LastWrite()->destroyCount == 1);
    CHECK(io->IsOpen());
    CHECK(io->LastError().find("write wait=timeout") != std::string::npos);

    Plan retryRead;
    retryRead.start = PlanStart::Immediate;
    backend->readPlans.push_back(retryRead);
    Plan retryWrite;
    retryWrite.start = PlanStart::Immediate;
    backend->writePlans.push_back(retryWrite);
    CHECK(io->Write(request.data(), request.size()) == 33);
    io->Close();
}

void TestUnsignaledWriteCompletionIsNeverReportedAsSuccess()
{
    auto backend = std::make_shared<FakeBackend>();

    Plan firstRead;
    firstRead.start = PlanStart::Pending;
    firstRead.completeOnWait = false;
    firstRead.completeOnCancel = true;
    firstRead.completionSuccess = false;
    firstRead.completionError = kErrorOperationAborted;
    backend->readPlans.push_back(firstRead);
    Plan firstWrite;
    firstWrite.start = PlanStart::Pending;
    firstWrite.initialWaitTimeout = true;
    firstWrite.completeBeforeInitialTimeout = true;
    firstWrite.completeOnWait = false;
    firstWrite.completionSuccess = true;
    firstWrite.bytes = 33u;
    backend->writePlans.push_back(firstWrite);

    Plan secondRead;
    secondRead.start = PlanStart::Pending;
    secondRead.completeOnWait = false;
    secondRead.completeOnCancel = true;
    secondRead.completionSuccess = false;
    secondRead.completionError = kErrorOperationAborted;
    backend->readPlans.push_back(secondRead);
    Plan secondWrite;
    secondWrite.start = PlanStart::Pending;
    secondWrite.initialWaitTimeout = true;
    secondWrite.completeOnWait = false;
    secondWrite.completeOnCancel = true;
    secondWrite.cancelNotFound = true;
    secondWrite.completionSuccess = true;
    secondWrite.bytes = 33u;
    backend->writePlans.push_back(secondWrite);

    std::unique_ptr<Io> io = OpenFake(backend, "dp104://late-write-success");
    CHECK(io != nullptr);
    if(!io)
        return;

    auto request = Report(0x78u);
    CHECK(io->Write(request.data(), request.size()) == -1);
    CHECK(backend->LastWrite()->terminal);
    CHECK(backend->LastWrite()->succeeded);
    CHECK(backend->LastWrite()->destroyCount == 1);
    CHECK(backend->LastRead()->terminal);
    CHECK(backend->LastRead()->destroyCount == 1);
    CHECK(backend->cancelCalls == 1);
    CHECK(io->IsOpen());
    CHECK(io->LastError().find("writeCompletion=success-after-unsignaled-wait") !=
          std::string::npos);

    CHECK(io->Write(request.data(), request.size()) == -1);
    CHECK(backend->LastWrite()->terminal);
    CHECK(backend->LastWrite()->succeeded);
    CHECK(backend->LastWrite()->destroyCount == 1);
    CHECK(backend->LastRead()->terminal);
    CHECK(backend->LastRead()->destroyCount == 1);
    CHECK(backend->cancelCalls == 3);
    CHECK(io->IsOpen());
    CHECK(io->LastError().find("cancel=not-found") != std::string::npos);
    CHECK(io->LastError().find("writeCompletion=success-after-unsignaled-wait") !=
          std::string::npos);

    Plan retryRead;
    retryRead.start = PlanStart::Immediate;
    backend->readPlans.push_back(retryRead);
    Plan retryWrite;
    retryWrite.start = PlanStart::Immediate;
    backend->writePlans.push_back(retryWrite);
    CHECK(io->Write(request.data(), request.size()) == 33);
    io->Close();
}

void TestQuarantineRetainsBuffersAndBlocksCaseVariants()
{
    auto backend = std::make_shared<FakeBackend>();
    Plan read;
    read.start = PlanStart::Pending;
    read.initialWaitTimeout = true;
    read.completeOnWait = false;
    read.completeOnCancel = false;
    backend->readPlans.push_back(read);

    Plan write;
    write.start = PlanStart::Pending;
    write.initialWaitTimeout = true;
    write.completeOnWait = false;
    write.completeOnCancel = false;
    backend->writePlans.push_back(write);

    const std::string path = "\\\\?\\HID#VID_E560&PID_E104&MI_01#QUARANTINE";
    std::unique_ptr<Io> io = OpenFake(backend, path);
    CHECK(io != nullptr);
    if(!io)
        return;

    auto request = Report(0x74u);
    const auto originalRequest = request;
    CHECK(io->Write(request.data(), request.size()) == -1);
    CHECK(!io->IsOpen());
    CHECK(backend->LastRead()->destroyCount == 0);
    CHECK(backend->LastWrite()->destroyCount == 0);
    CHECK(backend->cancelCalls == 2);
    CHECK(io->LastError().find("completion=pending") != std::string::npos);

    const auto savedWritePointer = backend->LastWrite()->constBuffer;
    CHECK(savedWritePointer != request.data());
    std::fill(request.begin(), request.end(), static_cast<unsigned char>(0xeeu));
    CHECK(std::equal(originalRequest.begin(), originalRequest.end(), savedWritePointer));

    unsigned char* savedReadPointer = backend->LastRead()->mutableBuffer;
    CHECK(savedReadPointer != nullptr);
    savedReadPointer[0] = 0u;
    savedReadPointer[1] = 0x9au;
    CHECK(savedReadPointer[1] == 0x9au);

    io->Close();
    CHECK(backend->closeCalls == 0);

    auto caseVariantBackend = std::make_shared<FakeBackend>();
    std::string openError;
    std::unique_ptr<Io> blocked = OpenFake(
        caseVariantBackend,
        "\\\\?\\hid#vid_e560&pid_e104&mi_01#quarantine",
        &openError);
    CHECK(blocked == nullptr);
    CHECK(caseVariantBackend->openCalls == 0);
    CHECK(openError.find("quarantined") != std::string::npos);

    backend->LastRead()->terminal = true;
    backend->LastRead()->succeeded = false;
    backend->LastRead()->errorCode = kErrorOperationAborted;
    backend->LastWrite()->terminal = true;
    backend->LastWrite()->succeeded = false;
    backend->LastWrite()->errorCode = kErrorOperationAborted;

    std::unique_ptr<Io> reopened = OpenFake(caseVariantBackend,
        "\\\\?\\hid#vid_e560&pid_e104&mi_01#quarantine");
    CHECK(reopened != nullptr);
    CHECK(backend->closeCalls == 1);
    CHECK(backend->LastRead()->destroyCount == 1);
    CHECK(backend->LastWrite()->destroyCount == 1);
    CHECK(caseVariantBackend->openCalls == 1);
    if(reopened)
        reopened->Close();
}

void TestUncertainCompletionIsNotTreatedAsTerminal()
{
    auto backend = std::make_shared<FakeBackend>();
    Plan read;
    read.start = PlanStart::Pending;
    read.initialWaitTimeout = true;
    read.completeOnWait = false;
    read.completeOnCancel = false;
    read.cancelNotFound = true;
    read.incompleteError = kErrorInvalidHandle;
    backend->readPlans.push_back(read);
    Plan write;
    write.start = PlanStart::Immediate;
    backend->writePlans.push_back(write);

    std::unique_ptr<Io> io = OpenFake(backend, "dp104://uncertain-completion");
    CHECK(io != nullptr);
    if(!io)
        return;

    auto request = Report(0x75u);
    CHECK(io->Write(request.data(), request.size()) == 33);
    std::array<unsigned char, 32> response{};
    CHECK(io->Read(response.data(), response.size(), 5) == 0);
    CHECK(!io->IsOpen());
    CHECK(backend->LastRead()->destroyCount == 0);
    CHECK(io->LastError().find("cancel=not-found") != std::string::npos);
    CHECK(io->LastError().find("completionError=6") != std::string::npos);
    io->Close();

    backend->LastRead()->terminal = true;
    backend->LastRead()->succeeded = false;
    backend->LastRead()->errorCode = kErrorOperationAborted;
    auto retryBackend = std::make_shared<FakeBackend>();
    std::unique_ptr<Io> reopened = OpenFake(retryBackend,
        "dp104://uncertain-completion");
    CHECK(reopened != nullptr);
    CHECK(backend->closeCalls == 1);
    if(reopened)
        reopened->Close();
}

void TestInvalidCapabilitiesAndTerminalDeviceError()
{
    auto badBackend = std::make_shared<FakeBackend>();
    badBackend->caps.usage = 0x0001u;
    std::string error;
    std::unique_ptr<Io> bad = OpenFake(badBackend, "dp104://bad-caps", &error);
    CHECK(bad == nullptr);
    CHECK(error.find("capabilities") != std::string::npos);
    CHECK(badBackend->closeCalls == 1);

    auto terminalBackend = std::make_shared<FakeBackend>();
    Plan failedRead;
    failedRead.start = PlanStart::Failed;
    failedRead.startError = kErrorDeviceNotConnected;
    terminalBackend->readPlans.push_back(failedRead);
    std::unique_ptr<Io> terminal = OpenFake(
        terminalBackend, "dp104://device-disconnected");
    CHECK(terminal != nullptr);
    if(terminal)
    {
        auto request = Report(0x76u);
        CHECK(terminal->Write(request.data(), request.size()) == -1);
        CHECK(!terminal->IsOpen());
        CHECK(terminalBackend->writeStarts == 0);
        CHECK(terminalBackend->closeCalls == 1);
    }
}

void TestCloseCancelsAndDrainsPrearmedReadBeforeClosingDevice()
{
    auto backend = std::make_shared<FakeBackend>();
    Plan read;
    read.start = PlanStart::Pending;
    read.completeOnWait = false;
    read.completeOnCancel = true;
    read.completionSuccess = false;
    read.completionError = kErrorOperationAborted;
    backend->readPlans.push_back(read);
    Plan write;
    write.start = PlanStart::Immediate;
    backend->writePlans.push_back(write);

    std::unique_ptr<Io> io = OpenFake(backend, "dp104://close-pending-read");
    CHECK(io != nullptr);
    if(!io)
        return;

    auto request = Report(0x77u);
    CHECK(io->Write(request.data(), request.size()) == 33);
    const auto readState = backend->LastRead();
    CHECK(readState != nullptr);
    CHECK(readState != nullptr && readState->destroyCount == 0);
    CHECK(io->IsOpen());

    io->Close();
    CHECK(!io->IsOpen());
    CHECK(readState != nullptr && readState->destroyCount == 1);
    CHECK(backend->closeCalls == 1);

    auto position = [&](const char* eventName)
    {
        const auto found = std::find(backend->events.begin(), backend->events.end(), eventName);
        CHECK(found != backend->events.end());
        return found == backend->events.end()
            ? backend->events.size()
            : static_cast<std::size_t>(found - backend->events.begin());
    };
    const std::size_t cancelPosition = position("read-cancel");
    const std::size_t completePosition = position("read-complete-terminal");
    const std::size_t destroyPosition = position("read-operation-destroy");
    const std::size_t closePosition = position("device-close");
    CHECK(cancelPosition < completePosition);
    CHECK(completePosition < destroyPosition);
    CHECK(destroyPosition < closePosition);
}

void TestCloseWithoutPendingIoAndPathRelease()
{
    auto firstBackend = std::make_shared<FakeBackend>();
    std::unique_ptr<Io> first = OpenFake(firstBackend, "dp104://close-clean");
    CHECK(first != nullptr);
    if(!first)
        return;
    first->Close();
    CHECK(firstBackend->closeCalls == 1);
    CHECK(!first->IsOpen());

    auto secondBackend = std::make_shared<FakeBackend>();
    std::unique_ptr<Io> second = OpenFake(secondBackend, "DP104://CLOSE-CLEAN");
    CHECK(second != nullptr);
    if(second)
        second->Close();
}

void TestWin32FactoryExportSmoke()
{
    std::string error;
    const bool available = Io::Win32SystemExportsAvailableForTesting(&error);
#if defined(_WIN32)
    CHECK(available);
    CHECK(error.empty());
#else
    CHECK(!available);
    CHECK(!error.empty());
#endif
}

} // namespace

int main()
{
    TestImmediateReadPrearmAndReportId();
    TestPendingReadIsPrimedBeforeWriteAndReused();
    TestCleanReadTimeoutCanRetryOnSameSession();
    TestWriteFailureCancelsBothOperations();
    TestUnsignaledWriteCompletionIsNeverReportedAsSuccess();
    TestQuarantineRetainsBuffersAndBlocksCaseVariants();
    TestUncertainCompletionIsNotTreatedAsTerminal();
    TestInvalidCapabilitiesAndTerminalDeviceError();
    TestCloseCancelsAndDrainsPrearmedReadBeforeClosingDevice();
    TestCloseWithoutPendingIoAndPathRelease();
    TestWin32FactoryExportSmoke();
    if(g_failures != 0)
    {
        std::cerr << g_failures << " test(s) failed\n";
        return 1;
    }
    std::cout << "All DP104 Windows HID I/O lifecycle tests passed\n";
    return 0;
}
