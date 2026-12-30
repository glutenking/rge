#pragma once

#include "vg/vg_types.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <type_traits>
#include <vector>

namespace vg {

// Job System ligero (thread pool persistente) para paralelizar rangos sin asignaciones por frame.
class VG_JobSystem {
public:
    explicit VG_JobSystem(VG_Size thread_count = 0) {
        if (thread_count == 0) {
            const uint32_t hw = static_cast<uint32_t>(std::thread::hardware_concurrency());
            thread_count = (hw > 1u) ? static_cast<VG_Size>(hw - 1u) : 0;
        }
        m_workers.reserve(thread_count);
        for (VG_Size i = 0; i < thread_count; ++i) {
            m_workers.emplace_back([this]() { workerLoop(); });
        }
    }

    ~VG_JobSystem() {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_stop = true;
        }
        m_cv.notify_all();
        for (std::thread& t : m_workers) {
            if (t.joinable()) {
                t.join();
            }
        }
    }

    VG_JobSystem(const VG_JobSystem&) = delete;
    VG_JobSystem& operator=(const VG_JobSystem&) = delete;

    VG_Size workerCount() const {
        return m_workers.size();
    }

    // Ejecuta fn(begin, end) dividiendo [0, count) entre el hilo principal y los workers.
    // Zero heap allocations (no std::function) y seguro ante reentrancia / llamadas concurrentes.
    template <typename Fn>
    void parallelFor(VG_Size count, VG_Size min_batch_size, Fn&& fn) {
        if (count == 0) {
            return;
        }
        if (m_workers.empty() || count <= min_batch_size || s_in_parallel_region) {
            fn(0, count);
            return;
        }

        using FnDecay = std::remove_reference_t<Fn>;
        auto trampoline = [](const void* ctx, VG_Size b, VG_Size e) {
            (*static_cast<const FnDecay*>(ctx))(b, e);
        };

        std::lock_guard<std::mutex> dispatch_lock(m_dispatch_mutex);
        const VG_Size total_threads = m_workers.size() + 1;
        const VG_Size chunk = (count + total_threads - 1) / total_threads;

        {
            std::lock_guard<std::mutex> lock(m_mutex);
            m_current_fn = trampoline;
            m_current_ctx = &fn;
            m_count = count;
            m_chunk = chunk;
            m_next_index.store(0, std::memory_order_relaxed);
            m_active_workers = m_workers.size();
            ++m_generation;
        }

        m_cv.notify_all();

        // El hilo principal también procesa lotes (con marca anti-reentrancia)
        s_in_parallel_region = true;
        drainWork(trampoline, &fn, count, chunk);
        s_in_parallel_region = false;

        // Esperar de forma segura a que todos los workers terminen este lote
        std::unique_lock<std::mutex> lock(m_mutex);
        m_done_cv.wait(lock, [&]() { return m_active_workers == 0; });
        m_current_fn = nullptr;
        m_current_ctx = nullptr;
    }

private:
    using TaskThunk = void (*)(const void*, VG_Size, VG_Size);
    static inline thread_local bool s_in_parallel_region = false;

    void drainWork(TaskThunk fn, const void* ctx, VG_Size count, VG_Size chunk) {
        while (true) {
            const VG_Size begin = m_next_index.fetch_add(chunk, std::memory_order_relaxed);
            if (begin >= count) {
                break;
            }
            const VG_Size end = (begin + chunk < count) ? (begin + chunk) : count;
            fn(ctx, begin, end);
        }
    }

    void workerLoop() {
        uint64_t seen_generation = 0;
        while (true) {
            TaskThunk fn = nullptr;
            const void* ctx = nullptr;
            VG_Size count = 0;
            VG_Size chunk = 1;
            {
                std::unique_lock<std::mutex> lock(m_mutex);
                m_cv.wait(lock, [&]() { return m_stop || m_generation != seen_generation; });
                if (m_stop) {
                    return;
                }
                seen_generation = m_generation;
                fn = m_current_fn;
                ctx = m_current_ctx;
                count = m_count;
                chunk = m_chunk;
            }

            if (fn != nullptr) {
                s_in_parallel_region = true;
                drainWork(fn, ctx, count, chunk);
                s_in_parallel_region = false;
            }

            {
                std::lock_guard<std::mutex> lock(m_mutex);
                if (m_active_workers > 0) {
                    --m_active_workers;
                    if (m_active_workers == 0) {
                        m_done_cv.notify_one();
                    }
                }
            }
        }
    }

    std::vector<std::thread> m_workers;
    std::mutex m_dispatch_mutex;
    std::mutex m_mutex;
    std::condition_variable m_cv;
    std::condition_variable m_done_cv;
    bool m_stop = false;
    uint64_t m_generation = 0;

    TaskThunk m_current_fn = nullptr;
    const void* m_current_ctx = nullptr;
    VG_Size m_count = 0;
    VG_Size m_chunk = 1;
    std::atomic<VG_Size> m_next_index{0};
    VG_Size m_active_workers = 0;
};

} // namespace vg
