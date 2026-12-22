#include "dermasim/Solver.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <thread>
#include <unordered_map>

namespace dermasim {

namespace {

inline float clamp01(float v) {
    return v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
}

inline float smoothstep01(float t) {
    t = clamp01(t);
    return t * t * (3.0f - 2.0f * t);
}

inline uint64_t edgeKey(uint32_t a, uint32_t b) {
    if (a > b) std::swap(a, b);
    return (static_cast<uint64_t>(a) << 32) | static_cast<uint64_t>(b);
}

// Compute principal stretches (sigma_max, sigma_min) AND the 3D principal compression
// unit direction vector (along which the skin is compressed; wrinkles form perpendicular to it).
inline void computeTrianglePrincipalStrain(
    float x0, float y0, float z0,
    float x1, float y1, float z1,
    float x2, float y2, float z2,
    const TriConstraint& tri,
    float& outSigmaMax,
    float& outSigmaMin,
    float& outCompDx,
    float& outCompDy,
    float& outCompDz) {
    const float e1x = x1 - x0, e1y = y1 - y0, e1z = z1 - z0;
    const float e2x = x2 - x0, e2y = y2 - y0, e2z = z2 - z0;

    // F = [e1, e2] * Dm^{-1}  (3x2 columns f0, f1)
    const float f0x = e1x * tri.dmInv00 + e2x * tri.dmInv10;
    const float f0y = e1y * tri.dmInv00 + e2y * tri.dmInv10;
    const float f0z = e1z * tri.dmInv00 + e2z * tri.dmInv10;

    const float f1x = e1x * tri.dmInv01 + e2x * tri.dmInv11;
    const float f1y = e1y * tri.dmInv01 + e2y * tri.dmInv11;
    const float f1z = e1z * tri.dmInv01 + e2z * tri.dmInv11;

    // Right Cauchy-Green tensor C = F^T F
    const float c00 = f0x * f0x + f0y * f0y + f0z * f0z;
    const float c11 = f1x * f1x + f1y * f1y + f1z * f1z;
    const float c01 = f0x * f1x + f0y * f1y + f0z * f1z;

    const float tr = 0.5f * (c00 + c11);
    const float diff = 0.5f * (c00 - c11);
    const float disc = std::sqrt(std::max(0.0f, diff * diff + c01 * c01));

    const float lamMax = std::max(0.0f, tr + disc);
    const float lamMin = std::max(0.0f, tr - disc);

    outSigmaMax = std::sqrt(lamMax);
    outSigmaMin = std::sqrt(lamMin);

    // 2D eigenvector of C corresponding to lamMin (direction of maximum compression in rest frame)
    float vx = 1.0f, vy = 0.0f;
    if (std::fabs(c01) > 1e-7f) {
        vx = lamMin - c11;
        vy = c01;
        float vl = std::sqrt(vx * vx + vy * vy);
        if (vl > 1e-7f) {
            vx /= vl;
            vy /= vl;
        }
    } else if (c11 < c00) {
        vx = 0.0f;
        vy = 1.0f;
    }

    // Push eigenvector forward to deformed 3D surface tangent space: d = F * v_min
    float dx = f0x * vx + f1x * vy;
    float dy = f0y * vx + f1y * vy;
    float dz = f0z * vx + f1z * vy;
    float dl = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dl > 1e-7f) {
        float inv = 1.0f / dl;
        outCompDx = dx * inv;
        outCompDy = dy * inv;
        outCompDz = dz * inv;
    } else {
        outCompDx = 1.0f;
        outCompDy = 0.0f;
        outCompDz = 0.0f;
    }
}

} // namespace

SkinSolver::SkinSolver(uint32_t numVerts,
                       const float* restPositions,
                       uint32_t numTris,
                       const uint32_t* triangles,
                       const float* pinnedWeights,
                       const DermaConfig& config)
    : m_cfg(config), m_numVerts(numVerts) {
    m_px.resize(numVerts); m_py.resize(numVerts); m_pz.resize(numVerts);
    m_prevX.resize(numVerts); m_prevY.resize(numVerts); m_prevZ.resize(numVerts);
    m_vx.assign(numVerts, 0.0f); m_vy.assign(numVerts, 0.0f); m_vz.assign(numVerts, 0.0f);
    m_restX.resize(numVerts); m_restY.resize(numVerts); m_restZ.resize(numVerts);
    m_baseX.resize(numVerts); m_baseY.resize(numVerts); m_baseZ.resize(numVerts);
    m_baseNx.assign(numVerts, 0.0f); m_baseNy.assign(numVerts, 0.0f); m_baseNz.assign(numVerts, 1.0f);
    m_invMass.assign(numVerts, 1.0f);

    m_accumStretch.assign(numVerts, 0.0f);
    m_accumCompress.assign(numVerts, 0.0f);
    m_accumWeight.assign(numVerts, 0.0f);
    m_accumDirX.assign(numVerts, 0.0f);
    m_accumDirY.assign(numVerts, 0.0f);
    m_accumDirZ.assign(numVerts, 0.0f);

    m_outPosXyz.resize(static_cast<size_t>(numVerts) * 3, 0.0f);
    m_outStrainRgba.resize(static_cast<size_t>(numVerts) * 4, 0.0f);
    m_outCompDirRgba.resize(static_cast<size_t>(numVerts) * 4, 0.5f);

    for (uint32_t i = 0; i < numVerts; ++i) {
        const float x = restPositions[i * 3 + 0];
        const float y = restPositions[i * 3 + 1];
        const float z = restPositions[i * 3 + 2];
        m_restX[i] = m_baseX[i] = m_px[i] = m_prevX[i] = x;
        m_restY[i] = m_baseY[i] = m_py[i] = m_prevY[i] = y;
        m_restZ[i] = m_baseZ[i] = m_pz[i] = m_prevZ[i] = z;

        if (pinnedWeights) {
            float pin = clamp01(pinnedWeights[i]);
            m_invMass[i] = (pin >= 0.999f) ? 0.0f : (1.0f - pin);
        }
    }

    buildTopologyAndColoring(numTris, triangles);
    computeBaseNormals();
    computeStrainField();
    syncOutputBuffers();

    m_stats.vertexCount = m_numVerts;
    m_stats.edgeCount = static_cast<uint32_t>(m_edges.size());
    m_stats.triangleCount = static_cast<uint32_t>(m_tris.size());
    m_stats.bendingCount = static_cast<uint32_t>(m_bends.size());
    m_stats.edgeColorGroups = static_cast<uint32_t>(m_edgeColors.size());
    m_stats.triColorGroups = static_cast<uint32_t>(m_triColors.size());
    m_stats.bendColorGroups = static_cast<uint32_t>(m_bendColors.size());
}

void SkinSolver::buildTopologyAndColoring(uint32_t numTris, const uint32_t* triangles) {
    struct EdgeAdjacency {
        uint32_t v0 = 0, v1 = 0;
        uint32_t opp0 = UINT32_MAX;
        uint32_t opp1 = UINT32_MAX;
    };
    std::unordered_map<uint64_t, EdgeAdjacency> edgeAdj;
    edgeAdj.reserve(static_cast<size_t>(numTris) * 2);

    std::vector<EdgeConstraint> rawEdges;
    rawEdges.reserve(static_cast<size_t>(numTris) * 2);

    std::vector<TriConstraint> rawTris;
    rawTris.reserve(numTris);

    auto registerEdge = [&](uint32_t a, uint32_t b, uint32_t opp) {
        uint64_t k = edgeKey(a, b);
        auto it = edgeAdj.find(k);
        if (it == edgeAdj.end()) {
            float dx = m_restX[b] - m_restX[a];
            float dy = m_restY[b] - m_restY[a];
            float dz = m_restZ[b] - m_restZ[a];
            float len = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (len > 1e-7f) {
                rawEdges.push_back({a, b, len, 0.0f});
            }
            edgeAdj.emplace(k, EdgeAdjacency{a, b, opp, UINT32_MAX});
        } else if (it->second.opp1 == UINT32_MAX && it->second.opp0 != opp) {
            it->second.opp1 = opp;
        }
    };

    for (uint32_t t = 0; t < numTris; ++t) {
        uint32_t i0 = triangles[t * 3 + 0];
        uint32_t i1 = triangles[t * 3 + 1];
        uint32_t i2 = triangles[t * 3 + 2];
        if (i0 >= m_numVerts || i1 >= m_numVerts || i2 >= m_numVerts) continue;

        registerEdge(i0, i1, i2);
        registerEdge(i1, i2, i0);
        registerEdge(i2, i0, i1);

        float e1x = m_restX[i1] - m_restX[i0];
        float e1y = m_restY[i1] - m_restY[i0];
        float e1z = m_restZ[i1] - m_restZ[i0];
        float e2x = m_restX[i2] - m_restX[i0];
        float e2y = m_restY[i2] - m_restY[i0];
        float e2z = m_restZ[i2] - m_restZ[i0];

        float cx = e1y * e2z - e1z * e2y;
        float cy = e1z * e2x - e1x * e2z;
        float cz = e1x * e2y - e1y * e2x;
        float area = 0.5f * std::sqrt(cx * cx + cy * cy + cz * cz);
        if (area <= 1e-9f) continue;

        float len1 = std::sqrt(e1x * e1x + e1y * e1y + e1z * e1z);
        if (len1 <= 1e-7f) continue;
        float invLen1 = 1.0f / len1;
        float ux = e1x * invLen1, uy = e1y * invLen1, uz = e1z * invLen1;

        float proj = e2x * ux + e2y * uy + e2z * uz;
        float vx = e2x - proj * ux;
        float vy = e2y - proj * uy;
        float vz = e2z - proj * uz;
        float lenV = std::sqrt(vx * vx + vy * vy + vz * vz);
        if (lenV <= 1e-7f) continue;

        TriConstraint tc{};
        tc.v0 = i0; tc.v1 = i1; tc.v2 = i2;
        tc.restArea = area;
        tc.dmInv00 = invLen1;
        tc.dmInv01 = -proj / (len1 * lenV);
        tc.dmInv10 = 0.0f;
        tc.dmInv11 = 1.0f / lenV;
        rawTris.push_back(tc);
    }

    // Build opposite-vertex XPBD bending constraints for all interior shared edges
    std::vector<BendingConstraint> rawBends;
    rawBends.reserve(edgeAdj.size());
    for (const auto& kv : edgeAdj) {
        const auto& adj = kv.second;
        if (adj.opp0 == UINT32_MAX || adj.opp1 == UINT32_MAX) continue;
        float dx = m_restX[adj.opp1] - m_restX[adj.opp0];
        float dy = m_restY[adj.opp1] - m_restY[adj.opp0];
        float dz = m_restZ[adj.opp1] - m_restZ[adj.opp0];
        float len = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (len > 1e-7f) {
            rawBends.push_back({adj.opp0, adj.opp1, len, 0.0f});
        }
    }

    // Generic greedy graph coloring helper
    auto colorConstraints = [&](auto& rawList, auto& outList, auto& outGroups, auto getVerts) {
        std::vector<uint32_t> colorOf(rawList.size(), UINT32_MAX);
        std::vector<std::vector<uint32_t>> vertUsedColors(m_numVerts);
        uint32_t maxColor = 0;

        for (size_t idx = 0; idx < rawList.size(); ++idx) {
            auto verts = getVerts(rawList[idx]);
            uint32_t c = 0;
            while (true) {
                bool conflict = false;
                for (uint32_t v : verts) {
                    for (uint32_t uc : vertUsedColors[v]) {
                        if (uc == c) { conflict = true; break; }
                    }
                    if (conflict) break;
                }
                if (!conflict) break;
                ++c;
            }
            colorOf[idx] = c;
            for (uint32_t v : verts) vertUsedColors[v].push_back(c);
            if (c + 1 > maxColor) maxColor = c + 1;
        }

        std::vector<std::vector<uint32_t>> buckets(maxColor);
        for (size_t idx = 0; idx < rawList.size(); ++idx) {
            buckets[colorOf[idx]].push_back(static_cast<uint32_t>(idx));
        }
        outList.clear();
        outList.reserve(rawList.size());
        outGroups.clear();
        for (const auto& b : buckets) {
            if (b.empty()) continue;
            uint32_t off = static_cast<uint32_t>(outList.size());
            for (uint32_t i : b) outList.push_back(rawList[i]);
            outGroups.push_back({off, static_cast<uint32_t>(b.size())});
        }
    };

    colorConstraints(rawEdges, m_edges, m_edgeColors,
        [](const EdgeConstraint& e) { return std::array<uint32_t, 2>{e.v0, e.v1}; });
    colorConstraints(rawTris, m_tris, m_triColors,
        [](const TriConstraint& t) { return std::array<uint32_t, 3>{t.v0, t.v1, t.v2}; });
    colorConstraints(rawBends, m_bends, m_bendColors,
        [](const BendingConstraint& b) { return std::array<uint32_t, 2>{b.v2, b.v3}; });
}

void SkinSolver::computeBaseNormals() {
    std::fill(m_baseNx.begin(), m_baseNx.end(), 0.0f);
    std::fill(m_baseNy.begin(), m_baseNy.end(), 0.0f);
    std::fill(m_baseNz.begin(), m_baseNz.end(), 0.0f);

    for (const auto& tri : m_tris) {
        uint32_t i0 = tri.v0, i1 = tri.v1, i2 = tri.v2;
        float e1x = m_baseX[i1] - m_baseX[i0], e1y = m_baseY[i1] - m_baseY[i0], e1z = m_baseZ[i1] - m_baseZ[i0];
        float e2x = m_baseX[i2] - m_baseX[i0], e2y = m_baseY[i2] - m_baseY[i0], e2z = m_baseZ[i2] - m_baseZ[i0];

        float nx = e1y * e2z - e1z * e2y;
        float ny = e1z * e2x - e1x * e2z;
        float nz = e1x * e2y - e1y * e2x;

        m_baseNx[i0] += nx; m_baseNy[i0] += ny; m_baseNz[i0] += nz;
        m_baseNx[i1] += nx; m_baseNy[i1] += ny; m_baseNz[i1] += nz;
        m_baseNx[i2] += nx; m_baseNy[i2] += ny; m_baseNz[i2] += nz;
    }

    for (uint32_t i = 0; i < m_numVerts; ++i) {
        float l = std::sqrt(m_baseNx[i] * m_baseNx[i] + m_baseNy[i] * m_baseNy[i] + m_baseNz[i] * m_baseNz[i]);
        if (l > 1e-7f) {
            float inv = 1.0f / l;
            m_baseNx[i] *= inv; m_baseNy[i] *= inv; m_baseNz[i] *= inv;
        } else {
            m_baseNz[i] = 1.0f;
        }
    }
}

void SkinSolver::setConfig(const DermaConfig& config) {
    m_cfg = config;
}

void SkinSolver::reset() {
    m_px = m_restX; m_py = m_restY; m_pz = m_restZ;
    m_prevX = m_restX; m_prevY = m_restY; m_prevZ = m_restZ;
    m_baseX = m_restX; m_baseY = m_restY; m_baseZ = m_restZ;
    std::fill(m_vx.begin(), m_vx.end(), 0.0f);
    std::fill(m_vy.begin(), m_vy.end(), 0.0f);
    std::fill(m_vz.begin(), m_vz.end(), 0.0f);
    computeBaseNormals();
    computeStrainField();
    syncOutputBuffers();
}

void SkinSolver::updateBasePositions(const float* basePositions, uint32_t numVerts) {
    uint32_t n = std::min(numVerts, m_numVerts);
    for (uint32_t i = 0; i < n; ++i) {
        m_baseX[i] = basePositions[i * 3 + 0];
        m_baseY[i] = basePositions[i * 3 + 1];
        m_baseZ[i] = basePositions[i * 3 + 2];
        if (m_invMass[i] == 0.0f) {
            m_px[i] = m_baseX[i];
            m_py[i] = m_baseY[i];
            m_pz[i] = m_baseZ[i];
        }
    }
    computeBaseNormals();
}

void SkinSolver::setPinchHandles(const DermaPinchHandle* handles, uint32_t count) {
    if (!handles || count == 0) {
        m_handles.clear();
        return;
    }
    m_handles.assign(handles, handles + count);
}

void SkinSolver::setCapsules(const DermaCapsule* capsules, uint32_t count) {
    if (!capsules || count == 0) {
        m_capsules.clear();
        return;
    }
    m_capsules.assign(capsules, capsules + count);
}

void SkinSolver::solveEdgeRange(uint32_t begin, uint32_t end, float alphaTilde) {
    for (uint32_t e = begin; e < end; ++e) {
        auto& c = m_edges[e];
        uint32_t i0 = c.v0, i1 = c.v1;
        float w0 = m_invMass[i0], w1 = m_invMass[i1];
        float wSum = w0 + w1;
        if (wSum <= 0.0f) continue;

        float dx = m_px[i1] - m_px[i0];
        float dy = m_py[i1] - m_py[i0];
        float dz = m_pz[i1] - m_pz[i0];
        float len = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (len < 1e-7f) continue;

        float C = len - c.restLen;
        float dLambda = (-C - alphaTilde * c.lambda) / (wSum + alphaTilde);
        c.lambda += dLambda;

        float invLen = 1.0f / len;
        float nx = dx * invLen, ny = dy * invLen, nz = dz * invLen;

        if (w0 > 0.0f) {
            float s0 = -w0 * dLambda;
            m_px[i0] += nx * s0; m_py[i0] += ny * s0; m_pz[i0] += nz * s0;
        }
        if (w1 > 0.0f) {
            float s1 = w1 * dLambda;
            m_px[i1] += nx * s1; m_py[i1] += ny * s1; m_pz[i1] += nz * s1;
        }
    }
}

void SkinSolver::solveAreaRange(uint32_t begin, uint32_t end, float alphaTilde) {
    for (uint32_t t = begin; t < end; ++t) {
        auto& c = m_tris[t];
        uint32_t i0 = c.v0, i1 = c.v1, i2 = c.v2;
        float w0 = m_invMass[i0], w1 = m_invMass[i1], w2 = m_invMass[i2];
        if (w0 + w1 + w2 <= 0.0f) continue;

        float e1x = m_px[i1] - m_px[i0], e1y = m_py[i1] - m_py[i0], e1z = m_pz[i1] - m_pz[i0];
        float e2x = m_px[i2] - m_px[i0], e2y = m_py[i2] - m_py[i0], e2z = m_pz[i2] - m_pz[i0];

        float cx = e1y * e2z - e1z * e2y;
        float cy = e1z * e2x - e1x * e2z;
        float cz = e1x * e2y - e1y * e2x;
        float crossLen = std::sqrt(cx * cx + cy * cy + cz * cz);
        if (crossLen < 1e-8f) continue;

        float area = 0.5f * crossLen;
        float C = area - c.restArea;

        float invCross = 0.5f / crossLen;
        float nx = cx * invCross, ny = cy * invCross, nz = cz * invCross;

        float g1x = e2y * nz - e2z * ny;
        float g1y = e2z * nx - e2x * nz;
        float g1z = e2x * ny - e2y * nx;

        float g2x = ny * e1z - nz * e1y;
        float g2y = nz * e1x - nx * e1z;
        float g2z = nx * e1y - ny * e1x;

        float g0x = -(g1x + g2x);
        float g0y = -(g1y + g2y);
        float g0z = -(g1z + g2z);

        float denom = w0 * (g0x * g0x + g0y * g0y + g0z * g0z) +
                      w1 * (g1x * g1x + g1y * g1y + g1z * g1z) +
                      w2 * (g2x * g2x + g2y * g2y + g2z * g2z) + alphaTilde;
        if (denom < 1e-10f) continue;

        float dLambda = (-C - alphaTilde * c.lambda) / denom;
        c.lambda += dLambda;

        if (w0 > 0.0f) { m_px[i0] += w0 * dLambda * g0x; m_py[i0] += w0 * dLambda * g0y; m_pz[i0] += w0 * dLambda * g0z; }
        if (w1 > 0.0f) { m_px[i1] += w1 * dLambda * g1x; m_py[i1] += w1 * dLambda * g1y; m_pz[i1] += w1 * dLambda * g1z; }
        if (w2 > 0.0f) { m_px[i2] += w2 * dLambda * g2x; m_py[i2] += w2 * dLambda * g2y; m_pz[i2] += w2 * dLambda * g2z; }
    }
}

void SkinSolver::solveBendingRange(uint32_t begin, uint32_t end, float alphaTilde) {
    // Singularity-free XPBD opposite-vertex bending constraint across shared interior edges
    for (uint32_t b = begin; b < end; ++b) {
        auto& c = m_bends[b];
        uint32_t i0 = c.v2, i1 = c.v3;
        float w0 = m_invMass[i0], w1 = m_invMass[i1];
        float wSum = w0 + w1;
        if (wSum <= 0.0f) continue;

        float dx = m_px[i1] - m_px[i0];
        float dy = m_py[i1] - m_py[i0];
        float dz = m_pz[i1] - m_pz[i0];
        float len = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (len < 1e-7f) continue;

        float C = len - c.restLen;
        float dLambda = (-C - alphaTilde * c.lambda) / (wSum + alphaTilde);
        c.lambda += dLambda;

        float invLen = 1.0f / len;
        float nx = dx * invLen, ny = dy * invLen, nz = dz * invLen;

        if (w0 > 0.0f) {
            float s0 = -w0 * dLambda;
            m_px[i0] += nx * s0; m_py[i0] += ny * s0; m_pz[i0] += nz * s0;
        }
        if (w1 > 0.0f) {
            float s1 = w1 * dLambda;
            m_px[i1] += nx * s1; m_py[i1] += ny * s1; m_pz[i1] += nz * s1;
        }
    }
}

void SkinSolver::solveSubcutaneousAndHandles(float dt) {
    const float invDt2 = 1.0f / std::max(dt * dt, 1e-8f);
    const float alphaN = m_cfg.normalAttachCompliance * invDt2;
    const float alphaT = m_cfg.tangentSlideCompliance * invDt2;

    for (uint32_t i = 0; i < m_numVerts; ++i) {
        float w = m_invMass[i];
        if (w <= 0.0f) {
            m_px[i] = m_baseX[i];
            m_py[i] = m_baseY[i];
            m_pz[i] = m_baseZ[i];
            continue;
        }

        // Anisotropic subcutaneous tether
        float dx = m_px[i] - m_baseX[i];
        float dy = m_py[i] - m_baseY[i];
        float dz = m_pz[i] - m_baseZ[i];

        float nx = m_baseNx[i], ny = m_baseNy[i], nz = m_baseNz[i];
        float dn = dx * nx + dy * ny + dz * nz;

        float tx = dx - dn * nx;
        float ty = dy - dn * ny;
        float tz = dz - dn * nz;

        float corrN = -dn * (w / (w + alphaN));
        float corrT = -(w / (w + alphaT));

        m_px[i] += corrN * nx + corrT * tx;
        m_py[i] += corrN * ny + corrT * ty;
        m_pz[i] += corrN * nz + corrT * tz;

        // Smooth Gaussian pinch/pull handles (eliminates sharp circular rim folds)
        for (const auto& h : m_handles) {
            if (!h.active || h.radius <= 1e-5f) continue;
            float rx = m_restX[i] - h.restPos[0];
            float ry = m_restY[i] - h.restPos[1];
            float rz = m_restZ[i] - h.restPos[2];
            float dist = std::sqrt(rx * rx + ry * ry + rz * rz);
            if (dist >= h.radius) continue;

            float u = dist / h.radius;
            float gauss = std::exp(-3.2f * u * u) * smoothstep01(1.0f - u);
            float pull = clamp01(gauss * h.stiffness);

            float targetX = h.pos[0] + rx;
            float targetY = h.pos[1] + ry;
            float targetZ = h.pos[2] + rz;

            m_px[i] += (targetX - m_px[i]) * pull;
            m_py[i] += (targetY - m_py[i]) * pull;
            m_pz[i] += (targetZ - m_pz[i]) * pull;
        }
    }
}

void SkinSolver::solveCapsules() {
    if (m_capsules.empty()) return;
    for (uint32_t i = 0; i < m_numVerts; ++i) {
        if (m_invMass[i] <= 0.0f) continue;
        for (const auto& cap : m_capsules) {
            float abx = cap.p1[0] - cap.p0[0];
            float aby = cap.p1[1] - cap.p0[1];
            float abz = cap.p1[2] - cap.p0[2];
            float abLen2 = abx * abx + aby * aby + abz * abz;

            float apx = m_px[i] - cap.p0[0];
            float apy = m_py[i] - cap.p0[1];
            float apz = m_pz[i] - cap.p0[2];

            float t = (abLen2 > 1e-8f) ? clamp01((apx * abx + apy * aby + apz * abz) / abLen2) : 0.0f;
            float qx = cap.p0[0] + t * abx;
            float qy = cap.p0[1] + t * aby;
            float qz = cap.p0[2] + t * abz;

            float dx = m_px[i] - qx;
            float dy = m_py[i] - qy;
            float dz = m_pz[i] - qz;
            float dist2 = dx * dx + dy * dy + dz * dz;
            if (dist2 < cap.radius * cap.radius) {
                if (dist2 > 1e-10f) {
                    float dist = std::sqrt(dist2);
                    float push = (cap.radius - dist) / dist;
                    m_px[i] += dx * push;
                    m_py[i] += dy * push;
                    m_pz[i] += dz * push;
                } else {
                    m_px[i] = qx + m_baseNx[i] * cap.radius;
                    m_py[i] = qy + m_baseNy[i] * cap.radius;
                    m_pz[i] = qz + m_baseNz[i] * cap.radius;
                }
            }
        }
    }
}

void SkinSolver::step(float dt) {
    auto t0 = std::chrono::steady_clock::now();

    const uint32_t substeps = std::max(1u, m_cfg.substeps);
    const uint32_t iters = std::max(1u, m_cfg.solverIterations);
    const float h = dt / static_cast<float>(substeps);
    const float invH = 1.0f / std::max(h, 1e-6f);
    const float invH2 = invH * invH;
    const float damp = 1.0f - clamp01(m_cfg.damping);

    uint32_t threads = m_cfg.threadCount;
    if (threads == 0) {
        threads = std::min(4u, std::max(1u, std::thread::hardware_concurrency()));
    }
    if (!m_pool || m_pool->totalThreads() != threads) {
        m_pool = std::make_unique<WorkerPool>(threads);
    }

    const float alphaStretch = m_cfg.stretchCompliance * invH2;
    const float alphaArea = m_cfg.areaCompliance * invH2;
    const float alphaBend = m_cfg.bendingCompliance * invH2;

    for (uint32_t s = 0; s < substeps; ++s) {
        for (uint32_t i = 0; i < m_numVerts; ++i) {
            m_prevX[i] = m_px[i];
            m_prevY[i] = m_py[i];
            m_prevZ[i] = m_pz[i];
            if (m_invMass[i] > 0.0f) {
                m_px[i] += m_vx[i] * h;
                m_py[i] += m_vy[i] * h;
                m_pz[i] += m_vz[i] * h;
            }
        }

        for (auto& e : m_edges) e.lambda = 0.0f;
        for (auto& t : m_tris) t.lambda = 0.0f;
        for (auto& b : m_bends) b.lambda = 0.0f;

        for (uint32_t it = 0; it < iters; ++it) {
            for (const auto& grp : m_edgeColors) {
                m_pool->parallelFor(grp.offset, grp.offset + grp.count,
                    [this, alphaStretch](uint32_t b, uint32_t e) { solveEdgeRange(b, e, alphaStretch); });
            }
            for (const auto& grp : m_triColors) {
                m_pool->parallelFor(grp.offset, grp.offset + grp.count,
                    [this, alphaArea](uint32_t b, uint32_t e) { solveAreaRange(b, e, alphaArea); });
            }
            if (m_cfg.bendingCompliance > 0.0f) {
                for (const auto& grp : m_bendColors) {
                    m_pool->parallelFor(grp.offset, grp.offset + grp.count,
                        [this, alphaBend](uint32_t b, uint32_t e) { solveBendingRange(b, e, alphaBend); });
                }
            }
            solveSubcutaneousAndHandles(h);
            solveCapsules();
        }

        for (uint32_t i = 0; i < m_numVerts; ++i) {
            if (m_invMass[i] > 0.0f) {
                m_vx[i] = (m_px[i] - m_prevX[i]) * invH * damp;
                m_vy[i] = (m_py[i] - m_prevY[i]) * invH * damp;
                m_vz[i] = (m_pz[i] - m_prevZ[i]) * invH * damp;
            } else {
                m_vx[i] = m_vy[i] = m_vz[i] = 0.0f;
            }
        }
    }

    computeStrainField();
    syncOutputBuffers();

    auto t1 = std::chrono::steady_clock::now();
    m_stats.lastStepMs = std::chrono::duration<double, std::milli>(t1 - t0).count();
}

void SkinSolver::computeStrainField() {
    std::fill(m_accumStretch.begin(), m_accumStretch.end(), 0.0f);
    std::fill(m_accumCompress.begin(), m_accumCompress.end(), 0.0f);
    std::fill(m_accumWeight.begin(), m_accumWeight.end(), 0.0f);
    std::fill(m_accumDirX.begin(), m_accumDirX.end(), 0.0f);
    std::fill(m_accumDirY.begin(), m_accumDirY.end(), 0.0f);
    std::fill(m_accumDirZ.begin(), m_accumDirZ.end(), 0.0f);

    for (const auto& tri : m_tris) {
        uint32_t i0 = tri.v0, i1 = tri.v1, i2 = tri.v2;
        float sMax = 1.0f, sMin = 1.0f;
        float cdx = 1.0f, cdy = 0.0f, cdz = 0.0f;
        computeTrianglePrincipalStrain(
            m_px[i0], m_py[i0], m_pz[i0],
            m_px[i1], m_py[i1], m_pz[i1],
            m_px[i2], m_py[i2], m_pz[i2],
            tri, sMax, sMin, cdx, cdy, cdz);

        float stretch = std::max(0.0f, sMax - 1.0f);
        float compress = std::max(0.0f, 1.0f - sMin);
        float w = tri.restArea;
        float dirW = w * (compress + 1e-4f);

        auto accumVert = [&](uint32_t vi) {
            m_accumStretch[vi] += stretch * w;
            m_accumCompress[vi] += compress * w;
            m_accumWeight[vi] += w;
            // Nematic sign-aligned accumulation so +/- eigenvectors do not cancel
            float dot = m_accumDirX[vi] * cdx + m_accumDirY[vi] * cdy + m_accumDirZ[vi] * cdz;
            float sign = (dot < 0.0f) ? -1.0f : 1.0f;
            m_accumDirX[vi] += sign * cdx * dirW;
            m_accumDirY[vi] += sign * cdy * dirW;
            m_accumDirZ[vi] += sign * cdz * dirW;
        };
        accumVert(i0);
        accumVert(i1);
        accumVert(i2);
    }

    float maxS = 0.0f, maxC = 0.0f, maxSl = 0.0f;
    const float scale = (m_cfg.strainScale > 1e-5f) ? m_cfg.strainScale : 4.5f;

    for (uint32_t i = 0; i < m_numVerts; ++i) {
        float invW = (m_accumWeight[i] > 1e-10f) ? (1.0f / m_accumWeight[i]) : 0.0f;
        float rawStretch = m_accumStretch[i] * invW;
        float rawCompress = m_accumCompress[i] * invW;

        float dx = m_px[i] - m_baseX[i];
        float dy = m_py[i] - m_baseY[i];
        float dz = m_pz[i] - m_baseZ[i];
        float dn = dx * m_baseNx[i] + dy * m_baseNy[i] + dz * m_baseNz[i];
        float tx = dx - dn * m_baseNx[i];
        float ty = dy - dn * m_baseNy[i];
        float tz = dz - dn * m_baseNz[i];
        float slide = std::sqrt(tx * tx + ty * ty + tz * tz);

        maxS = std::max(maxS, rawStretch);
        maxC = std::max(maxC, rawCompress);
        maxSl = std::max(maxSl, slide);

        float r = clamp01(rawStretch * scale);
        float g = clamp01(rawCompress * scale);
        float b = clamp01(slide * scale);
        float a = clamp01(0.5f + 0.5f * (r - g));

        m_outStrainRgba[i * 4 + 0] = r;
        m_outStrainRgba[i * 4 + 1] = g;
        m_outStrainRgba[i * 4 + 2] = b;
        m_outStrainRgba[i * 4 + 3] = a;

        // Normalize principal compression direction and pack to [0, 1] RGBA
        float dl = std::sqrt(m_accumDirX[i] * m_accumDirX[i] +
                             m_accumDirY[i] * m_accumDirY[i] +
                             m_accumDirZ[i] * m_accumDirZ[i]);
        float ux = 1.0f, uy = 0.0f, uz = 0.0f;
        if (dl > 1e-8f) {
            float inv = 1.0f / dl;
            ux = m_accumDirX[i] * inv;
            uy = m_accumDirY[i] * inv;
            uz = m_accumDirZ[i] * inv;
            // Canonical hemisphere sign so adjacent vertices never create +/- sign-flip seams in shaders
            if (ux < -1e-4f || (std::fabs(ux) <= 1e-4f && uy < -1e-4f) ||
                (std::fabs(ux) <= 1e-4f && std::fabs(uy) <= 1e-4f && uz < 0.0f)) {
                ux = -ux; uy = -uy; uz = -uz;
            }
        }
        m_outCompDirRgba[i * 4 + 0] = clamp01(0.5f * ux + 0.5f);
        m_outCompDirRgba[i * 4 + 1] = clamp01(0.5f * uy + 0.5f);
        m_outCompDirRgba[i * 4 + 2] = clamp01(0.5f * uz + 0.5f);
        m_outCompDirRgba[i * 4 + 3] = g;
    }

    m_stats.maxStretch = maxS;
    m_stats.maxCompression = maxC;
    m_stats.maxSlide = maxSl;
}

void SkinSolver::syncOutputBuffers() {
    for (uint32_t i = 0; i < m_numVerts; ++i) {
        m_outPosXyz[i * 3 + 0] = m_px[i];
        m_outPosXyz[i * 3 + 1] = m_py[i];
        m_outPosXyz[i * 3 + 2] = m_pz[i];
    }
}

} // namespace dermasim
