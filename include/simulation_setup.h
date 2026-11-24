#pragma once

#include <functional>
#include <vector>

#include "events.h"
#include "physics.h"
#include "simulation.h"
#include "types.h"

const double RHO = 870;
const double PIPE_AREA = 7.85e-5; // 1 cm diameter
const double CYLINDER_AREA = 0.004;
const double B0 = 1.4E+9; // bulk modulus: 1.4 GPa
const double B0Prime = 8.0; // first derivative of bulk modulus with respect to pressure
const double K = B0 / B0Prime;
const double rMAX = 1.2;

const Unit STATE_UNITS[6] = {meters, meters_per_second, cubic_meters, cubic_meters, cubic_meters, cubic_meters};

#if LSIM_DER
using SimulationAccel = std::function<std::vector<double>(double, const std::vector<double>&, const std::vector<double>&)>;
using SimulationSystem = SecondOrder<SimulationAccel>;
#else

using FunctionFormat = std::function<State(double, const State&)>;

using SimulationSystem = FunctionFormat;

#endif

inline double smoothPos(double x, double w) {
        return 0.5 * (x + std::sqrt(x * x + w * w));
};

void InitializeSimulationSystem(
    SimulationSystem& system,
    State& state,
    SimulationData& data,
    std::vector<IndEvent>& independent,
    std::vector<DepEvent>& dependent,
    std::vector<ConditionEvent>& conditions);