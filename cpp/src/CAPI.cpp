#include "dermasim/CAPI.h"
#include "dermasim/Solver.hpp"

#include <cstring>

struct DermaSolverHandle {
    dermasim::SkinSolver solver;
};

extern "C" {

DermaConfig derma_default_config(void) {
    DermaConfig cfg{};
    cfg.stretchCompliance = 1.5e-4f;
    cfg.areaCompliance = 4.0e-4f;
    cfg.bendingCompliance = 2.0e-3f;
    cfg.normalAttachCompliance = 2.5e-4f;
    cfg.tangentSlideCompliance = 4.5e-2f;
    cfg.damping = 0.05f;
    cfg.substeps = 6;
    cfg.solverIterations = 4;
    cfg.threadCount = 0; // auto
    cfg.strainScale = 4.5f;
    return cfg;
}

DermaSolverHandle* derma_create(
    uint32_t numVerts,
    const float* restPositions,
    uint32_t numTris,
    const uint32_t* triangles,
    const float* pinnedWeights,
    const DermaConfig* config) {
    DermaConfig cfg = config ? *config : derma_default_config();
    return new DermaSolverHandle{
        dermasim::SkinSolver(numVerts, restPositions, numTris, triangles, pinnedWeights, cfg)
    };
}

void derma_destroy(DermaSolverHandle* handle) {
    delete handle;
}

void derma_set_config(DermaSolverHandle* handle, const DermaConfig* config) {
    if (handle && config) handle->solver.setConfig(*config);
}

void derma_reset(DermaSolverHandle* handle) {
    if (handle) handle->solver.reset();
}

void derma_update_base_positions(
    DermaSolverHandle* handle,
    const float* basePositions,
    uint32_t numVerts) {
    if (handle && basePositions) handle->solver.updateBasePositions(basePositions, numVerts);
}

void derma_set_pinch_handles(
    DermaSolverHandle* handle,
    const DermaPinchHandle* handles,
    uint32_t count) {
    if (handle) handle->solver.setPinchHandles(handles, count);
}

void derma_set_capsules(
    DermaSolverHandle* handle,
    const DermaCapsule* capsules,
    uint32_t count) {
    if (handle) handle->solver.setCapsules(capsules, count);
}

void derma_step(DermaSolverHandle* handle, float dt) {
    if (handle) handle->solver.step(dt);
}

const float* derma_get_positions_xyz(const DermaSolverHandle* handle) {
    return handle ? handle->solver.positionsXyz() : nullptr;
}

const float* derma_get_strain_rgba(const DermaSolverHandle* handle) {
    return handle ? handle->solver.strainRgba() : nullptr;
}

const float* derma_get_comp_dir_rgba(const DermaSolverHandle* handle) {
    return handle ? handle->solver.compDirRgba() : nullptr;
}

void derma_copy_positions_xyz(const DermaSolverHandle* handle, float* outXyz) {
    if (!handle || !outXyz) return;
    std::memcpy(outXyz, handle->solver.positionsXyz(),
                static_cast<size_t>(handle->solver.vertexCount()) * 3 * sizeof(float));
}

void derma_copy_strain_rgba(const DermaSolverHandle* handle, float* outRgba) {
    if (!handle || !outRgba) return;
    std::memcpy(outRgba, handle->solver.strainRgba(),
                static_cast<size_t>(handle->solver.vertexCount()) * 4 * sizeof(float));
}

void derma_copy_comp_dir_rgba(const DermaSolverHandle* handle, float* outRgba) {
    if (!handle || !outRgba) return;
    std::memcpy(outRgba, handle->solver.compDirRgba(),
                static_cast<size_t>(handle->solver.vertexCount()) * 4 * sizeof(float));
}

DermaStats derma_get_stats(const DermaSolverHandle* handle) {
    return handle ? handle->solver.stats() : DermaStats{};
}

} // extern "C"
