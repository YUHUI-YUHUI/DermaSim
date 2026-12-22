#pragma once

#include <cstdint>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
  #define DERMA_API __declspec(dllexport)
#else
  #define DERMA_API __attribute__((visibility("default")))
#endif

typedef struct DermaSolverHandle DermaSolverHandle;

typedef struct DermaConfig {
    float stretchCompliance;      // XPBD compliance for edge stretch (smaller = stiffer), e.g. 1.5e-4
    float areaCompliance;         // XPBD compliance for triangle area preservation (Poisson effect), e.g. 4e-4
    float bendingCompliance;      // XPBD compliance for dihedral bending (prevents sharp folding spikes), e.g. 2e-3
    float normalAttachCompliance; // Resistance to lifting off subcutaneous base, e.g. 2e-4
    float tangentSlideCompliance; // Low stiffness allowing tangential skin sliding, e.g. 3.5e-2
    float damping;                // Velocity damping per substep [0, 1], e.g. 0.05
    uint32_t substeps;            // Substeps per frame, e.g. 6
    uint32_t solverIterations;    // Constraint iterations per substep, e.g. 4
    uint32_t threadCount;         // 0 = auto, 1 = single-threaded, >1 = graph-colored parallel
    float strainScale;            // Normalization multiplier for shader tension/compression output
} DermaConfig;

typedef struct DermaPinchHandle {
    float pos[3];                 // Target world/local position of pinch/pull handle
    float restPos[3];             // Original rest position on skin
    float radius;                 // Influence falloff radius (Gaussian * smoothstep)
    float stiffness;              // Handle pull weight [0, 1]
    int32_t active;               // 0 = inactive, 1 = active
} DermaPinchHandle;

typedef struct DermaCapsule {
    float p0[3];
    float p1[3];
    float radius;
} DermaCapsule;

typedef struct DermaStats {
    double lastStepMs;
    uint32_t vertexCount;
    uint32_t edgeCount;
    uint32_t triangleCount;
    uint32_t bendingCount;
    uint32_t edgeColorGroups;
    uint32_t triColorGroups;
    uint32_t bendColorGroups;
    float maxStretch;
    float maxCompression;
    float maxSlide;
} DermaStats;

DERMA_API DermaConfig derma_default_config(void);

DERMA_API DermaSolverHandle* derma_create(
    uint32_t numVerts,
    const float* restPositions,
    uint32_t numTris,
    const uint32_t* triangles,
    const float* pinnedWeights,
    const DermaConfig* config);

DERMA_API void derma_destroy(DermaSolverHandle* handle);

DERMA_API void derma_set_config(DermaSolverHandle* handle, const DermaConfig* config);

DERMA_API void derma_reset(DermaSolverHandle* handle);

DERMA_API void derma_update_base_positions(
    DermaSolverHandle* handle,
    const float* basePositions,
    uint32_t numVerts);

DERMA_API void derma_set_pinch_handles(
    DermaSolverHandle* handle,
    const DermaPinchHandle* handles,
    uint32_t count);

DERMA_API void derma_set_capsules(
    DermaSolverHandle* handle,
    const DermaCapsule* capsules,
    uint32_t count);

DERMA_API void derma_step(DermaSolverHandle* handle, float dt);

// Zero-copy readback pointers (valid until derma_destroy)
// Positions: interleaved xyz (3 * numVerts floats)
DERMA_API const float* derma_get_positions_xyz(const DermaSolverHandle* handle);

// Per-vertex RGBA attribute (4 * numVerts floats):
//   R = normalized stretch [0, 1]
//   G = normalized compression [0, 1]
//   B = normalized tangential slide [0, 1]
//   A = signed blood-flow bias (0.5 = neutral, >0.5 = stretched, <0.5 = compressed)
DERMA_API const float* derma_get_strain_rgba(const DermaSolverHandle* handle);

// Per-vertex principal compression direction encoded as RGBA in [0, 1] (4 * numVerts floats):
//   RGB = 0.5 * unit_dir + 0.5  (wrinkle ridges run perpendicular to this axis)
//   A   = anisotropy confidence [0, 1]
DERMA_API const float* derma_get_comp_dir_rgba(const DermaSolverHandle* handle);

DERMA_API void derma_copy_positions_xyz(const DermaSolverHandle* handle, float* outXyz);
DERMA_API void derma_copy_strain_rgba(const DermaSolverHandle* handle, float* outRgba);
DERMA_API void derma_copy_comp_dir_rgba(const DermaSolverHandle* handle, float* outRgba);

DERMA_API DermaStats derma_get_stats(const DermaSolverHandle* handle);

#ifdef __cplusplus
}
#endif
