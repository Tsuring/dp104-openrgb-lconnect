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

/* Five fresh-handle attempts bound the observed 1 s F1 timeout to about
 * 8.5 s including the retry waits, while giving a late USB path time to settle. */
constexpr unsigned kDp104StartupAttemptLimit = 5u;
constexpr unsigned kDp104StartupRetryDelayMs = 250u;

constexpr unsigned Dp104StartupRetryDelayMs(unsigned completedAttempt)
{
    switch(completedAttempt)
    {
    case 1u:
    case 2u:
        return 250u;
    case 3u:
        return 1000u;
    case 4u:
        return 2000u;
    default:
        return 0u;
    }
}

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
            wait(Dp104StartupRetryDelayMs(attemptNumber));
        }
    }

    return false;
}

} // namespace openrgb
} // namespace dp104

#endif
