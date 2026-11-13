#pragma once

#include <functional>
#include <vector>

#include "events.h"
#include "physics.h"
#include "simulation.h"

using SimulationAccel = std::function<std::vector<double>(double, const std::vector<double>&, const std::vector<double>&)>;
using SimulationSystem = SecondOrder<SimulationAccel>;

void InitializeSimulationSystem(
    SimulationSystem& system,
    State& state,
    std::vector<SpringInteraction>& springs,
    std::vector<IndEvent>& independent,
    std::vector<DepEvent>& dependent,
    std::vector<ConditionEvent>& conditions);
