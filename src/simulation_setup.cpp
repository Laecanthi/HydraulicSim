#include "../include/simulation_setup.h"

#include <vector>

const double RHO = 870;
const double PIPE_AREA = 0.001963;
const double CD = 0.62;
const double BULK = 1.4 * 1E+9; // 1.4 GPa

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

    state = State{0.05, 0.002, 0.004};
    data.tankIDs = {0, 1, 2};
    data.position = {{0,0}, {1.5,-0.5}, {1.5,0.5}};
    data.connections.push_back({0,1});

    independent.push_back(
        {
            "Valve Open",
            2.5,
            [&](State& s, SimulationData& d)
            {
                d.connections.push_back({0,2});
            }
        }
    );

    std::function<double(double)> getPressure = [&](double V)
    {
        return V * 1000000;
    };

    std::function<double(double, double)> getQ = [getPressure](double a, double b)
    {
        double p1 = getPressure(a);
        double p2 = getPressure(b);

        double Q = CD * PIPE_AREA * std::sqrt(2.0 * std::abs(p1 - p2) / RHO);

        double flow_direction = (p1 - p2 > 0) ? 1.0 : -1.0;

        return flow_direction * Q; // Q is from a to b, positive means into b, negative means into a
    };

    std::function<double(double, double)> getQPrime = [getPressure](double a, double b)
    {
        double p1 = getPressure(a);
        double p2 = getPressure(b);

        double deltaP = std::abs(p1 - p2);

        double Q = (CD * PIPE_AREA * deltaP) / (2.0 * std::sqrt(2.0 * deltaP / RHO) * RHO);

        double flow_direction = (p1 - p2 > 0) ? 1.0 : -1.0;

        return flow_direction * Q; // Q is from a to b, positive means into b, negative means into a
    };

    const FunctionFormat diff = [&data, getQ](double t, const State& y) {
        State a(y.size(), 0.0);

        for(std::size_t i = 0; i < data.connections.size(); ++i)
        {
            Pair con = data.connections[i];
            double Q = getQ(y[con.first], y[con.second]);

            a[con.first] -= Q;
            a[con.second] += Q;
        }

        return a;
    };

    const FunctionFormat part = [&data, getQPrime](double t, const State& y) {
        State a(y.size(), 0.0);

        for(std::size_t i = 0; i < data.connections.size(); ++i)
        {
            Pair con = data.connections[i];
            double Q = getQPrime(y[con.first], y[con.second]);

            a[con.first] -= Q;
            a[con.second] += Q;
        }
        
        return a;
    };

    #if LSIM_DER

    system = SimulationSystem{acc};

    #else

    system = SimulationSystem{diff, part};

    #endif
}
