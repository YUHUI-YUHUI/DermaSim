#pragma once

#include "dermasim/CAPI.h"
#include "dermasim/WorkerPool.hpp"

#include <cstdint>
#include <memory>
#include <vector>

namespace dermasim {

struct EdgeConstraint {
    uint32_t v0 = 0;
    uint32_t v1 = 0;
    float restLen = 0.0f;
    float lambda = 0.0f;
};

struct TriConstraint {
    uint32_t v0 = 0;
    uint32_t v1 = 0;
    uint32_t v2 = 0;
    float restArea = 0.0f;
    float lambda = 0.0f;
    // Reference 2D local frame basis inverse Dm^{-1} (2x2 row-major)
    float dmInv00 = 1.0f, dmInv01 = 0.0f;
    float dmInv10 = 0.0f, dmInv11 = 1.0f;
};

// Opposite-vertex XPBD bending constraint across interior shared edge (v0, v1):
// preserves rest distance between opposite vertices (v2, v3) without acos/sin singularities.
struct BendingConstraint {
    uint32_t v2 = 0;
    uint32_t v3 = 0;
    float restLen = 0.0f;
    float lambda = 0.0f;
};

struct ColorGroup {
    uint32_t offset = 0;
    uint32_t count = 0;
};

class SkinSolver {
public:
    SkinSolver(uint32_t numVerts,
               const float* restPositions,
               uint32_t numTris,
               const uint32_t* triangles,
               const float* pinnedWeights,
               const DermaConfig& config);

    void setConfig(const DermaConfig& config);
    void reset();
    void updateBasePositions(const float* basePositions, uint32_t numVerts);
    void setPinchHandles(const DermaPinchHandle* handles, uint32_t count);
    void setCapsules(const DermaCapsule* capsules, uint32_t count);

    void step(float dt);

    const float* positionsXyz() const { return m_outPosXyz.data(); }
    const float* strainRgba() const { return m_outStrainRgba.data(); }
    const float* compDirRgba() const { return m_outCompDirRgba.data(); }
    DermaStats stats() const { return m_stats; }
    uint32_t vertexCount() const { return m_numVerts; }

private:
    void buildTopologyAndColoring(uint32_t numTris, const uint32_t* triangles);
    void computeBaseNormals();
    void solveEdgeRange(uint32_t begin, uint32_t end, float alphaTilde);
    void solveAreaRange(uint32_t begin, uint32_t end, float alphaTilde);
    void solveBendingRange(uint32_t begin, uint32_t end, float alphaTilde);
    void solveSubcutaneousAndHandles(float dt);
    void solveCapsules();
    void computeStrainField();
    void syncOutputBuffers();

    DermaConfig m_cfg{};
    uint32_t m_numVerts = 0;

    // SoA layout for cache-friendly hot-loop access
    std::vector<float> m_px, m_py, m_pz;
    std::vector<float> m_prevX, m_prevY, m_prevZ;
    std::vector<float> m_vx, m_vy, m_vz;
    std::vector<float> m_restX, m_restY, m_restZ;
    std::vector<float> m_baseX, m_baseY, m_baseZ;
    std::vector<float> m_baseNx, m_baseNy, m_baseNz;
    std::vector<float> m_invMass;

    // Graph-colored constraint arrays (lock-free parallel Gauss-Seidel)
    std::vector<EdgeConstraint> m_edges;
    std::vector<ColorGroup> m_edgeColors;

    std::vector<TriConstraint> m_tris;
    std::vector<ColorGroup> m_triColors;

    std::vector<BendingConstraint> m_bends;
    std::vector<ColorGroup> m_bendColors;

    // Preallocated scratch buffers (zero heap allocation per step)
    std::vector<float> m_accumStretch;
    std::vector<float> m_accumCompress;
    std::vector<float> m_accumWeight;
    std::vector<float> m_accumDirX, m_accumDirY, m_accumDirZ;

    std::vector<DermaPinchHandle> m_handles;
    std::vector<DermaCapsule> m_capsules;

    // Interleaved zero-copy output buffers
    std::vector<float> m_outPosXyz;
    std::vector<float> m_outStrainRgba;
    std::vector<float> m_outCompDirRgba;

    std::unique_ptr<WorkerPool> m_pool;
    DermaStats m_stats{};
};

} // namespace dermasim
