// Common utilities: monotonic clock, logging, thread naming, CLOCK_MONOTONIC condvar.
#pragma once

#include <pthread.h>

#include <cstdint>
#include <ctime>
#include <mutex>
#include <string>

namespace nxis {

// Monotonic timestamp in nanoseconds, immune to system clock jumps (e.g. NTP).
inline int64_t nowNs() {
    timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

enum class LogLevel { Info, Warn, Error };

// Thread-safe timestamped logging to stderr.
void logMessage(LogLevel level, const char* fmt, ...) __attribute__((format(printf, 2, 3)));

#define NXIS_LOGI(...) ::nxis::logMessage(::nxis::LogLevel::Info, __VA_ARGS__)
#define NXIS_LOGW(...) ::nxis::logMessage(::nxis::LogLevel::Warn, __VA_ARGS__)
#define NXIS_LOGE(...) ::nxis::logMessage(::nxis::LogLevel::Error, __VA_ARGS__)

// Sets current thread name (truncated to 15 chars by Linux).
void setCurrentThreadName(const std::string& name);

// Thread-safe strerror wrapper.
std::string errnoString(int err);

// Mutex + condition variable bound to CLOCK_MONOTONIC.
// Avoids std::condition_variable timed waits, which on older libstdc++ (e.g. GCC 9)
// map steady_clock waits onto the system clock and stretch if time steps backward.
class MonoCondMutex {
public:
    MonoCondMutex();
    ~MonoCondMutex();
    MonoCondMutex(const MonoCondMutex&) = delete;
    MonoCondMutex& operator=(const MonoCondMutex&) = delete;

    void lock() { pthread_mutex_lock(&mutex_); }
    void unlock() { pthread_mutex_unlock(&mutex_); }

    void notifyAll() { pthread_cond_broadcast(&cond_); }

    // Caller must hold the lock; subject to spurious wakeups.
    void wait() { pthread_cond_wait(&cond_, &mutex_); }
    // Waits until notified or deadlineNs (nowNs() clock); returns false on timeout.
    bool waitUntil(int64_t deadlineNs);

private:
    pthread_mutex_t mutex_;
    pthread_cond_t cond_;
};

// Frame arrival event for publisher/waiter synchronization.
class FrameEvent {
public:
    // Increments the counter and wakes all waiters.
    void publish() {
        std::lock_guard<MonoCondMutex> lk(cm_);
        ++count_;
        cm_.notifyAll();
    }

    uint64_t count() const {
        std::lock_guard<MonoCondMutex> lk(cm_);
        return count_;
    }

    // Waits until count() - base >= need or deadlineNs (nowNs() clock) expires.
    // Returns the current count. base must come from count(); need == 0 returns immediately.
    uint64_t waitFor(uint64_t base, uint64_t need, int64_t deadlineNs) const {
        std::lock_guard<MonoCondMutex> lk(cm_);
        while (count_ - base < need && nowNs() < deadlineNs) cm_.waitUntil(deadlineNs);
        return count_;
    }

private:
    mutable MonoCondMutex cm_;
    uint64_t count_ = 0;
};

}  // namespace nxis
