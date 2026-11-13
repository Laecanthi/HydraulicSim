#pragma once

#include <vector>

#include "LGDL/LGDL.h"
#include "physics.h"
#include "types.h"

void DrawSimulationScene(
    LGDL::Renderer& renderer,
    const std::vector<SpringInteraction>& springs,
    const State& state);
