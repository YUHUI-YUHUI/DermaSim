#include "dermasim/CAPI.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#define REQUIRE(cond)                                                               \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::fprintf(stderr, "[FAIL] %s at %s:%d\n", #cond, __FILE__, __LINE__);\
            std::exit(1);                                                           \
        }                                                                           \
    } while (0)

struct GridMesh {
    std::vector<float> pos;
    std::vector<uint32_t> tris;
    std::vector<float> pins;
    uint32_t numVerts = 0;
    uint32_t numTris = 0;
};

static GridMesh makeSkinPatch(uint32_t nx, uint32_t ny, float size) {
    GridMesh m;
    m.numVerts = nx * ny;
    m.pos.resize(m.numVerts * 3);
    m.pins.resize(m.numVerts, 0.0f);
    for (uint32_t j = 0; j < ny; ++j) {
        for (uint32_t i = 0; i < nx; ++i) {
            uint32_t idx = j * nx + i;
            float u = static_cast<float>(i) / static_cast<float>(nx - 1);
            float v = static_cast<float>(j) / static_cast<float>(ny - 1);
            m.pos[idx * 3 + 0] = (u - 0.5f) * size;
            m.pos[idx * 3 + 1] = (v - 0.5f) * size;
            m.pos[idx * 3 + 2] = 0.0f;
            if (i == 0 || i == nx - 1 || j == 0 || j == ny - 1) {
                m.pins[idx] = 1.0f;
            }
        }
    }
    for (uint32_t j = 0; j < ny - 1; ++j) {
        for (uint32_t i = 0; i < nx - 1; ++i) {
            uint32_t v00 = j * nx + i;
            uint32_t v10 = v00 + 1;
            uint32_t v01 = v00 + nx;
            uint32_t v11 = v01 + 1;
            m.tris.push_back(v00); m.tris.push_back(v10); m.tris.push_back(v11);
            m.tris.push_back(v00); m.tris.push_back(v11); m.tris.push_back(v01);
        }
    }
    m.numTris = static_cast<uint32_t>(m.tris.size() / 3);
    return m;
}

static void testRestEquilibrium() {
    auto mesh = makeSkinPatch(16, 16, 1.0f);
    auto cfg = derma_default_config();
    cfg.threadCount = 1;
    auto* s = derma_create(mesh.numVerts, mesh.pos.data(), mesh.numTris, mesh.tris.data(), mesh.pins.data(), &cfg);
    REQUIRE(s != nullptr);

    for (int f = 0; f < 10; ++f) derma_step(s, 1.0f / 60.0f);
    auto st = derma_get_stats(s);
    REQUIRE(st.maxStretch < 1e-4f);
    REQUIRE(st.maxCompression < 1e-4f);
    REQUIRE(st.maxSlide < 1e-4f);
    std::printf("[PASS] testRestEquilibrium (verts=%u, edges=%u, colors=%u/%u)\n",
                st.vertexCount, st.edgeCount, st.edgeColorGroups, st.triColorGroups);
    derma_destroy(s);
}

static void testPinchPullStrainField() {
    auto mesh = makeSkinPatch(24, 24, 1.0f);
    auto cfg = derma_default_config();
    cfg.threadCount = 4;
    auto* s = derma_create(mesh.numVerts, mesh.pos.data(), mesh.numTris, mesh.tris.data(), mesh.pins.data(), &cfg);

    // Pull center of patch to the right (+X) and slightly up (+Z):
    // Left of center should experience STRETCH, right of center should experience COMPRESSION!
    DermaPinchHandle h{};
    h.restPos[0] = 0.0f; h.restPos[1] = 0.0f; h.restPos[2] = 0.0f;
    h.pos[0] = 0.16f;    h.pos[1] = 0.0f;     h.pos[2] = 0.04f;
    h.radius = 0.22f;
    h.stiffness = 0.85f;
    h.active = 1;
    derma_set_pinch_handles(s, &h, 1);

    for (int f = 0; f < 15; ++f) derma_step(s, 1.0f / 60.0f);
    auto st = derma_get_stats(s);
    REQUIRE(st.maxStretch > 0.08f);
    REQUIRE(st.maxCompression > 0.08f);
    REQUIRE(st.maxSlide > 0.05f);

    const float* rgba = derma_get_strain_rgba(s);
    // Check peak stretch in left half (i < 12) vs peak compression in right half (i > 12)
    float leftMaxStretch = 0.0f;
    float rightMaxCompress = 0.0f;
    for (uint32_t i = 2; i < 12; ++i) {
        leftMaxStretch = std::fmax(leftMaxStretch, rgba[(12 * 24 + i) * 4 + 0]);
    }
    for (uint32_t i = 13; i < 22; ++i) {
        rightMaxCompress = std::fmax(rightMaxCompress, rgba[(12 * 24 + i) * 4 + 1]);
    }
    REQUIRE(leftMaxStretch > 0.25f);
    REQUIRE(rightMaxCompress > 0.25f);

    std::printf("[PASS] testPinchPullStrainField (maxStretch=%.3f, maxCompress=%.3f, maxSlide=%.3f)\n",
                st.maxStretch, st.maxCompression, st.maxSlide);
    derma_destroy(s);
}

static void testCapsuleCollision() {
    auto mesh = makeSkinPatch(20, 20, 1.0f);
    auto cfg = derma_default_config();
    cfg.normalAttachCompliance = 1e-1f; // allow lift over collider
    auto* s = derma_create(mesh.numVerts, mesh.pos.data(), mesh.numTris, mesh.tris.data(), mesh.pins.data(), &cfg);

    DermaCapsule cap{};
    cap.p0[0] = -0.2f; cap.p0[1] = 0.0f; cap.p0[2] = -0.02f;
    cap.p1[0] =  0.2f; cap.p1[1] = 0.0f; cap.p1[2] = -0.02f;
    cap.radius = 0.14f;
    derma_set_capsules(s, &cap, 1);

    for (int f = 0; f < 10; ++f) derma_step(s, 1.0f / 60.0f);
    const float* pos = derma_get_positions_xyz(s);
    uint32_t centerIdx = 10 * 20 + 10;
    float z = pos[centerIdx * 3 + 2];
    REQUIRE(z >= 0.115f);
    std::printf("[PASS] testCapsuleCollision (center z=%.4f >= 0.115)\n", z);
    derma_destroy(s);
}

static void testDihedralBendingAndCompressionDir() {
    auto mesh = makeSkinPatch(20, 20, 1.0f);
    auto cfg = derma_default_config();
    cfg.threadCount = 4;
    auto* s = derma_create(mesh.numVerts, mesh.pos.data(), mesh.numTris, mesh.tris.data(), mesh.pins.data(), &cfg);

    auto st0 = derma_get_stats(s);
    REQUIRE(st0.bendingCount > 0);
    REQUIRE(st0.bendColorGroups > 0);

    // Compress patch along X by pulling right handle toward center
    DermaPinchHandle h{};
    h.restPos[0] = 0.15f; h.restPos[1] = 0.0f; h.restPos[2] = 0.0f;
    h.pos[0] = 0.03f;     h.pos[1] = 0.0f;     h.pos[2] = 0.01f;
    h.radius = 0.25f;     h.stiffness = 0.65f; h.active = 1;
    derma_set_pinch_handles(s, &h, 1);

    for (int f = 0; f < 15; ++f) derma_step(s, 1.0f / 60.0f);
    const float* cdir = derma_get_comp_dir_rgba(s);
    // In compressed zone near center (10, 10), compression axis should align strongly with X (|dx| > 0.7)
    uint32_t idx = 10 * 20 + 10;
    float dx = cdir[idx * 4 + 0] * 2.0f - 1.0f;
    float dy = cdir[idx * 4 + 1] * 2.0f - 1.0f;
    float dz = cdir[idx * 4 + 2] * 2.0f - 1.0f;
    float norm = std::sqrt(dx * dx + dy * dy + dz * dz);
    REQUIRE(std::fabs(norm - 1.0f) < 0.05f);
    REQUIRE(std::fabs(dx) > 0.75f);

    std::printf("[PASS] testDihedralBendingAndCompressionDir (bends=%u, colors=%u, compDir=(%.2f,%.2f,%.2f))\n",
                st0.bendingCount, st0.bendColorGroups, dx, dy, dz);
    derma_destroy(s);
}

int main() {
    testRestEquilibrium();
    testPinchPullStrainField();
    testCapsuleCollision();
    testDihedralBendingAndCompressionDir();
    std::printf("All DermaSim C++17 solver tests passed!\n");
    return 0;
}
