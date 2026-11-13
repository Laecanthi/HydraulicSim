#pragma once

#include <vector>

#include "LGDL/LGDL.h"
#include "physics.h"
#include "types.h"

void DrawSimulationScene(
    LGDL::Renderer& renderer,
    LGDL::Font& font,
    const State& state,
    const SimulationData& data);
