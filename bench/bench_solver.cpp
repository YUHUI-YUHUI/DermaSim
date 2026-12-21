#include "dermasim/CAPI.h"

#include <chrono>
#include <cstdio>
#include <vector>

static void runBench(uint32_t n, uint32_t threads, int frames) {
    uint32_t numVerts = n * n;
    std::vector<float> pos(numVerts * 3);
    std::vector<float> pins(numVerts, 0.0f);
    for (uint32_t j = 0; j < n; ++j) {
        for (uint32_t i = 0; i < n; ++i) {
            uint32_t idx = j * n + i;
            pos[idx * 3 + 0] = (static_cast<float>(i) / (n - 1) - 0.5f);
            pos[idx * 3 + 1] = (static_cast<float>(j) / (n - 1) - 0.5f);
            pos[idx * 3 + 2] = 0.0f;
            if (i == 0 || i == n - 1 || j == 0 || j == n - 1) pins[idx] = 1.0f;
        }
    }
    std::vector<uint32_t> tris;
    tris.reserve((n - 1) * (n - 1) * 6);
    for (uint32_t j = 0; j < n - 1; ++j) {
        for (uint32_t i = 0; i < n - 1; ++i) {
            uint32_t v00 = j * n + i;
            tris.push_back(v00); tris.push_back(v00 + 1); tris.push_back(v00 + n + 1);
            tris.push_back(v00); tris.push_back(v00 + n + 1); tris.push_back(v00 + n);
        }
    }

    auto cfg = derma_default_config();
    cfg.threadCount = threads;
    auto* s = derma_create(numVerts, pos.data(), static_cast<uint32_t>(tris.size() / 3), tris.data(), pins.data(), &cfg);

    DermaPinchHandle h{};
    h.restPos[0] = 0.0f; h.restPos[1] = 0.0f; h.restPos[2] = 0.0f;
    h.pos[0] = 0.14f;    h.pos[1] = 0.04f;    h.pos[2] = 0.05f;
    h.radius = 0.25f; h.stiffness = 0.85f; h.active = 1;
    derma_set_pinch_handles(s, &h, 1);

    // Warmup
    for (int i = 0; i < 3; ++i) derma_step(s, 1.0f / 60.0f);

    double totalMs = 0.0;
    for (int i = 0; i < frames; ++i) {
        derma_step(s, 1.0f / 60.0f);
        totalMs += derma_get_stats(s).lastStepMs;
    }
    auto st = derma_get_stats(s);
    double avgMs = totalMs / frames;
    std::printf("Mesh %3ux%-3u (%6u verts, %6u tris) | threads=%u | colors=%u/%u | avg=%.3f ms (%.1f FPS)\n",
                n, n, st.vertexCount, st.triangleCount, threads,
                st.edgeColorGroups, st.triColorGroups, avgMs, 1000.0 / avgMs);
    derma_destroy(s);
}

int main() {
    std::printf("=== DermaSim C++17 XPBD Skin Solver Benchmark ===\n");
    for (uint32_t n : {50u, 100u, 200u}) {
        runBench(n, 1, 20);
        runBench(n, 4, 20);
        runBench(n, 8, 20);
    }
    return 0;
}
