#pragma once

#include <vector>

#include "LGDL/LGDL.h"
#include "physics.h"
#include "types.h"

#include "simulation_setup.h"

const float fRHO = static_cast<float>(RHO);
const float fPIPE_AREA = static_cast<float>(PIPE_AREA);
const float fCYLINDER_AREA = static_cast<float>(CYLINDER_AREA);
const float fB0 = static_cast<float>(B0); // bulk modulus
const float fB0Prime = static_cast<float>(B0Prime); // first derivative of bulk modulus with respect to pressure
const float fK = static_cast<float>(K);
const float frMAX = static_cast<float>(rMAX);

void DrawSimulationScene(
    LGDL::Renderer& renderer,
    LGDL::Font& font,
    const State& state,
    const SimulationData& data);
