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

    state = State{{1.0, 5.0, 0.0}, {0.0, 0.0, 0.0}};
    data.tankIDs = {1,2};
    data.volume = {5,1};
    data.connections.push_back({0,1});

    const SimulationAccel accel = [&](double, const std::vector<double>& y, const std::vector<double>& yp) {
        std::vector<double> acc(y.size(), 0.0);

        acc[data.tankIDs[0]] = y[0];

        for(int i = 0; i < data.connections.size(); ++i)
        {
            const int a = data.connections[i].first;
            const int b = data.connections[i].second;
            const int ad = data.tankIDs[data.connections[i].first];
            const int bd = data.tankIDs[data.connections[i].second];
            double diff = y[ad]/data.volume[a] - y[bd]/data.volume[b];
            acc[ad] = -diff;
            acc[bd] = +diff;
        }

        for(int i = 0; i < data.tankIDs.size(); ++i)
        {
            const int id = data.tankIDs[i];
            acc[id] += yp[id] * -0.95;
        }

        return acc;
    };

    system = SimulationSystem{accel};
}
