// Diagnostic only (wip branch): tally host allocations to find what takes gigabytes on Android.
#include <android/log.h>
#include <dlfcn.h>
#include <malloc.h>
#include <unwind.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <new>
#include <thread>
#include <vector>

extern "C" {
void *__real_malloc(size_t size);
void *__real_calloc(size_t n, size_t size);
void *__real_realloc(void *p, size_t size);
}

namespace {
    constexpr std::size_t BIG_THRESHOLD = 64 * 1024;
    constexpr int MAX_FRAMES = 10;

    struct signature {
        void *frames[MAX_FRAMES];
        int count = 0;
        std::uint64_t bytes = 0;
        std::uint64_t calls = 0;
        std::size_t biggest = 0;
    };

    // A global flag, not thread_local: emulated TLS allocates, which would recurse into the probe.
    std::atomic_flag probe_busy = ATOMIC_FLAG_INIT;

    bool try_enter() {
        return !probe_busy.test_and_set(std::memory_order_acquire);
    }

    void leave() {
        probe_busy.clear(std::memory_order_release);
    }

    std::atomic<std::uint64_t> total_bytes{ 0 };
    std::atomic<std::uint64_t> bucket_bytes[40];
    std::atomic<std::uint64_t> bucket_calls[40];
    std::mutex sig_lock;
    std::map<std::uint64_t, signature> *sigs = nullptr;

    struct unwind_state {
        void **frames;
        int count;
    };

    _Unwind_Reason_Code unwind_cb(struct _Unwind_Context *ctx, void *arg) {
        auto *st = static_cast<unwind_state *>(arg);
        const std::uintptr_t pc = _Unwind_GetIP(ctx);

        if (pc) {
            if (st->count < MAX_FRAMES) {
                st->frames[st->count++] = reinterpret_cast<void *>(pc);
            } else {
                return _URC_END_OF_STACK;
            }
        }

        return _URC_NO_REASON;
    }

    void record(std::size_t size) {
        total_bytes.fetch_add(size, std::memory_order_relaxed);

        int bucket = 0;
        for (std::size_t s = size; s > 1 && bucket < 39; s >>= 1) {
            bucket++;
        }
        bucket_bytes[bucket].fetch_add(size, std::memory_order_relaxed);
        bucket_calls[bucket].fetch_add(1, std::memory_order_relaxed);

        if (size < BIG_THRESHOLD) {
            return;
        }

        // Only one thread records a stack at a time; anyone else (or a nested call) just keeps the totals.
        if (!try_enter()) {
            return;
        }

        void *frames[MAX_FRAMES];
        unwind_state st{ frames, 0 };
        _Unwind_Backtrace(unwind_cb, &st);

        std::uint64_t hash = 1469598103934665603ULL;
        for (int i = 0; i < st.count; i++) {
            hash = (hash ^ reinterpret_cast<std::uintptr_t>(st.frames[i])) * 1099511628211ULL;
        }

        {
            std::lock_guard<std::mutex> guard(sig_lock);

            if (!sigs) {
                sigs = new std::map<std::uint64_t, signature>();
            }

            signature &sig = (*sigs)[hash];
            if (sig.count == 0) {
                sig.count = st.count;
                std::memcpy(sig.frames, st.frames, sizeof(void *) * st.count);
            }

            sig.bytes += size;
            sig.calls++;
            if (size > sig.biggest) {
                sig.biggest = size;
            }
        }

        leave();
    }

    long rss_mb() {
        long pages = 0;
        if (FILE *f = std::fopen("/proc/self/statm", "r")) {
            long size = 0;
            if (std::fscanf(f, "%ld %ld", &size, &pages) != 2) {
                pages = 0;
            }
            std::fclose(f);
        }
        return pages * 4096 / (1024 * 1024);
    }

    void print_frame(int idx, void *pc) {
        Dl_info info;
        if (dladdr(pc, &info) && info.dli_fname) {
            const char *base = std::strrchr(info.dli_fname, '/');
            __android_log_print(ANDROID_LOG_INFO, "AllocProbe", "    #%d %s+0x%lx %s", idx, base ? base + 1 : info.dli_fname,
                static_cast<unsigned long>(reinterpret_cast<std::uintptr_t>(pc) - reinterpret_cast<std::uintptr_t>(info.dli_fbase)),
                info.dli_sname ? info.dli_sname : "");
        } else {
            __android_log_print(ANDROID_LOG_INFO, "AllocProbe", "    #%d %p", idx, pc);
        }
    }

    void reporter() {
        std::uint64_t last = 0;

        while (true) {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));

            const std::uint64_t now = total_bytes.load();
            if (now - last < 100ull * 1024 * 1024) {
                continue;
            }

            last = now;

            // Hold the flag for the whole report so allocations made while reporting do not record themselves.
            while (!try_enter()) {
                std::this_thread::yield();
            }

            __android_log_print(ANDROID_LOG_INFO, "AllocProbe", "==== requested %llu MB so far, RSS %ld MB",
                static_cast<unsigned long long>(now / (1024 * 1024)), rss_mb());

            for (int b = 0; b < 40; b++) {
                const std::uint64_t bytes = bucket_bytes[b].load();
                if (bytes >= 20ull * 1024 * 1024) {
                    __android_log_print(ANDROID_LOG_INFO, "AllocProbe", "  size ~2^%d: %llu MB in %llu calls", b,
                        static_cast<unsigned long long>(bytes / (1024 * 1024)), static_cast<unsigned long long>(bucket_calls[b].load()));
                }
            }

            std::vector<std::pair<std::uint64_t, signature>> top;
            {
                std::lock_guard<std::mutex> guard(sig_lock);
                if (sigs) {
                    for (auto &kv : *sigs) {
                        top.push_back({ kv.first, kv.second });
                    }
                }
            }

            std::sort(top.begin(), top.end(), [](const auto &a, const auto &b) { return a.second.bytes > b.second.bytes; });

            for (std::size_t i = 0; i < top.size() && i < 4; i++) {
                const signature &s = top[i].second;
                __android_log_print(ANDROID_LOG_INFO, "AllocProbe", "  top %zu: %llu MB, %llu calls, biggest %zu KB", i,
                    static_cast<unsigned long long>(s.bytes / (1024 * 1024)), static_cast<unsigned long long>(s.calls), s.biggest / 1024);

                for (int f = 0; f < s.count; f++) {
                    print_frame(f, s.frames[f]);
                }
            }

            leave();
        }
    }

    __attribute__((constructor)) void start_probe() {
        std::thread(reporter).detach();
    }
}

extern "C" {
void *__wrap_malloc(size_t size) {
    record(size);
    return __real_malloc(size);
}

void *__wrap_calloc(size_t n, size_t size) {
    record(n * size);
    return __real_calloc(n, size);
}

void *__wrap_realloc(void *p, size_t size) {
    record(size);
    return __real_realloc(p, size);
}
}

void *operator new(std::size_t size) {
    void *p = std::malloc(size);
    if (!p) {
        throw std::bad_alloc();
    }
    return p;
}

void *operator new[](std::size_t size) {
    void *p = std::malloc(size);
    if (!p) {
        throw std::bad_alloc();
    }
    return p;
}

void operator delete(void *p) noexcept { std::free(p); }
void operator delete[](void *p) noexcept { std::free(p); }
void operator delete(void *p, std::size_t) noexcept { std::free(p); }
void operator delete[](void *p, std::size_t) noexcept { std::free(p); }
