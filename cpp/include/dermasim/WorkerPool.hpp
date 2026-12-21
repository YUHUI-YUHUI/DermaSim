#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <thread>
#include <vector>

namespace dermasim {

// Persistent worker pool with atomic generation dispatch and short spin-wait
// to avoid OS thread creation/condvar latency across fine-grained XPBD color groups.
class WorkerPool {
public:
    explicit WorkerPool(uint32_t numThreads) {
        if (numThreads <= 1) return;
        m_workerCount = numThreads - 1;
        m_threads.reserve(m_workerCount);
        for (uint32_t tid = 0; tid < m_workerCount; ++tid) {
            m_threads.emplace_back([this, tid]() { workerLoop(tid); });
        }
    }

    ~WorkerPool() {
        m_stop.store(true, std::memory_order_release);
        m_generation.fetch_add(1, std::memory_order_release);
        for (auto& t : m_threads) {
            if (t.joinable()) t.join();
        }
    }

    WorkerPool(const WorkerPool&) = delete;
    WorkerPool& operator=(const WorkerPool&) = delete;

    uint32_t totalThreads() const { return m_workerCount + 1; }

    void parallelFor(uint32_t begin, uint32_t end, const std::function<void(uint32_t, uint32_t)>& fn) {
        const uint32_t total = end - begin;
        if (m_workerCount == 0 || total < 2048) {
            fn(begin, end);
            return;
        }
        const uint32_t workers = m_workerCount + 1;
        const uint32_t chunk = (total + workers - 1) / workers;

        m_currentBegin = begin;
        m_currentEnd = end;
        m_currentChunk = chunk;
        m_currentFn = &fn;
        m_completed.store(0, std::memory_order_relaxed);
        m_generation.fetch_add(1, std::memory_order_release);

        // Main thread executes chunk 0
        uint32_t mainEnd = begin + chunk < end ? begin + chunk : end;
        fn(begin, mainEnd);

        // Short user-space spin before OS yield to avoid syscall latency on Apple Silicon
        uint32_t spins = 0;
        while (m_completed.load(std::memory_order_acquire) < m_workerCount) {
            if (++spins < 512) {
#if defined(__aarch64__)
                asm volatile("yield" ::: "memory");
#endif
            } else {
                std::this_thread::yield();
            }
        }
    }

private:
    void workerLoop(uint32_t tid) {
        uint64_t seenGen = 0;
        uint32_t idleSpins = 0;
        while (true) {
            uint64_t gen = m_generation.load(std::memory_order_acquire);
            if (gen == seenGen) {
                if (++idleSpins < 256) {
#if defined(__aarch64__)
                    asm volatile("yield" ::: "memory");
#endif
                } else {
                    std::this_thread::yield();
                }
                continue;
            }
            idleSpins = 0;
            if (m_stop.load(std::memory_order_acquire)) {
                return;
            }
            seenGen = gen;

            uint32_t b = m_currentBegin + (tid + 1) * m_currentChunk;
            if (b < m_currentEnd) {
                uint32_t e = b + m_currentChunk < m_currentEnd ? b + m_currentChunk : m_currentEnd;
                (*m_currentFn)(b, e);
            }
            m_completed.fetch_add(1, std::memory_order_release);
        }
    }

    uint32_t m_workerCount = 0;
    std::vector<std::thread> m_threads;
    std::atomic<uint64_t> m_generation{0};
    std::atomic<uint32_t> m_completed{0};
    std::atomic<bool> m_stop{false};

    uint32_t m_currentBegin = 0;
    uint32_t m_currentEnd = 0;
    uint32_t m_currentChunk = 0;
    const std::function<void(uint32_t, uint32_t)>* m_currentFn = nullptr;
};

} // namespace dermasim
