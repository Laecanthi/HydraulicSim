#include "../include/simulation_setup.h"

#include <vector>

const double RHO = 1000;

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

    state = State{0.0, 35000, 6000.0, 0.0, 8000.0, 0.0};
    data.tankIDs = {1,2,4};
    data.position = {{0,0}, {1.5,-0.5}, {1.5, 0.5}};
    data.connections.push_back({0,1});
    data.connections.push_back({0,2});

    const FunctionFormat diff = [&](double, const std::vector<double>& y, const std::vector<double>& yp) {
        std::vector<double> acc(y.size(), 0.0);

        //acc[data.tankIDs[0]] = y[0] - yp[data.tankIDs[0]];

        /*for(Pair con : data.connections)
        {
            int aid = data.tankIDs[con.first];
            int bid = data.tankIDs[con.second];

            double deltaP = y[bid] - y[aid];

            double driving = deltaP / (RHO * 1.5);
            double friction = (0.02, std::abs(yp[aid]) * yp[aid]) / (2.0 * 0.025);

            acc[aid] += driving - friction;
            acc[bid] -= driving - friction;
        }*/

        acc[0] = (yp[data.tankIDs[1]] - yp[data.tankIDs[2]]) * 0.0025;
        acc[0] -= 9.8;
        acc[0] -= yp[0] * 0.9999;
        acc[data.tankIDs[1]] = yp[data.tankIDs[1]] * -yp[0] / 2;
        acc[data.tankIDs[2]] = yp[data.tankIDs[2]] * yp[0];

        return acc;
    };

    const FunctionFormat part = [&](double, const std::vector<double>& y, const std::vector<double>& yp) {
        std::vector<double> acc(y.size(), 0.0);
        return acc;
    };

    #if LSIM_DER

    system = SimulationSystem{acc};

    #else

    system = SimulationSystem{diff, part};

    #endif
}
