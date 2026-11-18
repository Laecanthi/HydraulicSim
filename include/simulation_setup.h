#pragma once

#include <functional>
#include <vector>

#include "events.h"
#include "physics.h"
#include "simulation.h"
#include "types.h"

#if LSIM_DER
using SimulationAccel = std::function<std::vector<double>(double, const std::vector<double>&, const std::vector<double>&)>;
using SimulationSystem = SecondOrder<SimulationAccel>;
#else

using FunctionFormat = std::function<std::vector<double>(double, const std::vector<double>&, const std::vector<double>&)>;

struct SimulationSystem
{
    FunctionFormat diff;
    FunctionFormat part;
};
#endif

void InitializeSimulationSystem(
    SimulationSystem& system,
    State& state,
    SimulationData& data,
    std::vector<IndEvent>& independent,
    std::vector<DepEvent>& dependent,
    std::vector<ConditionEvent>& conditions);