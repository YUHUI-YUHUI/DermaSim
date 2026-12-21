#pragma once

#include "dermasim/CAPI.h"
#include "dermasim/WorkerPool.hpp"

#include <cstdint>
#include <memory>
#include <vector>

namespace dermasim {

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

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
    // Reference 2D local frame basis inverse Dm^{-1} (2x2 matrix stored row-major)
    // Used for exact 2D continuum deformation gradient F = Ds * Dm^{-1} -> principal stretches (sigma1, sigma2)
    float dmInv00 = 1.0f, dmInv01 = 0.0f;
    float dmInv10 = 0.0f, dmInv11 = 1.0f;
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
    DermaStats stats() const { return m_stats; }
    uint32_t vertexCount() const { return m_numVerts; }

private:
    void buildTopologyAndColoring(uint32_t numTris, const uint32_t* triangles);
    void computeBaseNormals();
    void solveEdgeRange(uint32_t begin, uint32_t end, float alphaTilde);
    void solveAreaRange(uint32_t begin, uint32_t end, float alphaTilde);
    void solveSubcutaneousAndHandles(float dt);
    void solveCapsules();
    void computeStrainField();
    void syncOutputBuffers();

    DermaConfig m_cfg{};
    uint32_t m_numVerts = 0;

    // SoA (Structure of Arrays) layout for cache-friendly hot-loop access
    std::vector<float> m_px, m_py, m_pz;         // current positions
    std::vector<float> m_prevX, m_prevY, m_prevZ;// previous substep positions
    std::vector<float> m_vx, m_vy, m_vz;         // velocities
    std::vector<float> m_restX, m_restY, m_restZ;// original rest positions
    std::vector<float> m_baseX, m_baseY, m_baseZ;// animated subcutaneous target positions
    std::vector<float> m_baseNx, m_baseNy, m_baseNz; // unit normals on base surface
    std::vector<float> m_invMass;                // 0 = pinned, >0 = free

    // Reordered constraints grouped by graph color (lock-free parallel Gauss-Seidel!)
    std::vector<EdgeConstraint> m_edges;
    std::vector<ColorGroup> m_edgeColors;

    std::vector<TriConstraint> m_tris;
    std::vector<ColorGroup> m_triColors;

    // Scratch accumulation arrays (preallocated once, ZERO heap allocation per step)
    std::vector<float> m_accumStretch;
    std::vector<float> m_accumCompress;
    std::vector<float> m_accumWeight;

    // External interactive handles & capsule colliders
    std::vector<DermaPinchHandle> m_handles;
    std::vector<DermaCapsule> m_capsules;

    // Interleaved zero-copy output buffers for Blender
    std::vector<float> m_outPosXyz;
    std::vector<float> m_outStrainRgba;

    std::unique_ptr<WorkerPool> m_pool;
    DermaStats m_stats{};
};

} // namespace dermasim
