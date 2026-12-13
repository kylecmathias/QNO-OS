#include "rail_router.hpp"

#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
    std::atomic<bool> g_running{true};

    void onSignal(int) {
        g_running.store(false, std::memory_order_relaxed);
    }
}

int main(int argc, char** argv) {
    qno::rail::DaemonConfig cfg{};

    for (int i = 1; i < argc; ++i) {
        const char* arg = argv[i];
        if (std::strcmp(arg, "--dev") == 0 && i + 1 < argc) {
            cfg.spi_dev = argv[++i];
        } else if (std::strcmp(arg, "--speed") == 0 && i + 1 < argc) {
            cfg.spi_speed_hz = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (std::strcmp(arg, "--sock") == 0 && i + 1 < argc) {
            cfg.sock_path = argv[++i];
        } else if (std::strcmp(arg, "--slot-size") == 0 && i + 1 < argc) {
            cfg.slot_size = static_cast<size_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (std::strcmp(arg, "--gap-us") == 0 && i + 1 < argc) {
            cfg.burst_gap_us = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (std::strcmp(arg, "--idle-us") == 0 && i + 1 < argc) {
            cfg.idle_poll_us = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (std::strcmp(arg, "--shared-channels") == 0) {
            cfg.allow_shared_channels = true;
        }
    }

    if (cfg.slot_size < 32U || cfg.slot_size > 512U || (cfg.slot_size & (cfg.slot_size - 1U)) != 0U) {
        std::fprintf(stderr, "[qno-raild] --slot-size must be power of 2 in [32..512]\n");
        return 1;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::signal(SIGPIPE, SIG_IGN);

    qno::rail::RailRouter router(cfg);
    if (!router.start()) return 1;

    router.run(g_running);
    router.stop();
    std::printf("[qno-raild] stopped cleanly\n");
    return 0;
}
