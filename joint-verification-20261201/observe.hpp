// Test executable only, GNU ld --wrap. Forward the original call exactly once.
#include "mppi.hpp"
#include <optional>
#include <stdexcept>
namespace observe {
using namespace mppi_racer;
std::optional<costs::Field> final_ttc;
#define STAGE_ARGS const MPPI* self, const ModelBatch& paths, const DenseArray<double,2>& steer, int idx, const std::vector<Obstacle>& obs, StageTrace* trace, const char* path
StageResult real_stage(STAGE_ARGS) asm("__real_" STAGE_SYMBOL);
StageResult observed_stage(STAGE_ARGS) asm("__wrap_" STAGE_SYMBOL);
StageResult observed_stage(STAGE_ARGS) {
    auto result = real_stage(self, paths, steer, idx, obs, trace, path);
    if (std::string(path) == "final costs") {
        if (final_ttc || result.ttc.shape != costs::Shape{1, paths.shape()[1]-1})
            throw std::runtime_error("unexpected final evaluation count/shape");
        final_ttc = result.ttc;
    }
    return result;
}
#undef STAGE_ARGS
}
