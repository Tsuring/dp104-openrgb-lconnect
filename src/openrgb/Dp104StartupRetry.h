#ifndef DP104_STARTUP_RETRY_H
#define DP104_STARTUP_RETRY_H

namespace dp104
{
namespace openrgb
{

enum class Dp104StartupFailure
{
    None,
    HidOpen,
    ColorOrderRestore,
    ApplicationInfo,
    ApplicationNotReady,
    Caps
};

constexpr unsigned kDp104StartupAttemptLimit = 3u;
constexpr unsigned kDp104StartupRetryDelayMs = 250u;

template<typename Attempt, typename RegisterReady, typename Wait,
         typename LogFailure>
bool RunDp104StartupRetries(bool configurationValid,
                            Attempt attempt,
                            RegisterReady registerReady,
                            Wait wait,
                            LogFailure logFailure)
{
    if(!configurationValid)
    {
        return false;
    }

    for(unsigned attemptNumber = 1u;
        attemptNumber <= kDp104StartupAttemptLimit;
        ++attemptNumber)
    {
        const Dp104StartupFailure failure = attempt(attemptNumber);
        if(failure == Dp104StartupFailure::None)
        {
            registerReady();
            return true;
        }

        logFailure(attemptNumber, failure);
        if(attemptNumber < kDp104StartupAttemptLimit)
        {
            wait(kDp104StartupRetryDelayMs);
        }
    }

    return false;
}

} // namespace openrgb
} // namespace dp104

#endif
