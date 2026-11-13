#include "../include/simulation_setup.h"

#include <vector>

void InitializeSimulationSystem(
    SimulationSystem& system,
    State& state,
    SimulationData& data,
    std::vector<IndEvent>& independent,
    std::vector<DepEvent>& dependent,
    std::vector<ConditionEvent>& conditions)
{
    (void)independent;
    (void)dependent;
    (void)conditions;

    state = State{{5.0, 0.0}, {0.0, 0.0}};
    data.volume = {5,5};
    data.connections.push_back({0,1});

    const SimulationAccel accel = [&](double, const std::vector<double>& y, const std::vector<double>& yp) {
        std::vector<double> acc(y.size(), 0.0);

        for(int i = 0; i < data.connections.size(); ++i)
        {
            const int a = data.connections[i].first;
            const int b = data.connections[i].second;
            double diff = y[a] - y[b];
            acc[a] = -diff;
            acc[b] = +diff;
        }

        for(int i = 0; i < y.size(); ++i)
        {
            acc[i] += yp[i] * -0.95;
        }

        return acc;
    };

    system = SimulationSystem{accel};
}
