#include "../include/simulation_setup.h"

#include <vector>
#include <exception>

const double RHO = 870;
const double PIPE_AREA = 0.001963;
const double BULK = 1.4E+9; // 1.4 GPa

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

    state = State{0.50, 0.00, 0.00201, 0.002, 0.002, 0.002, 0.002, 0.002};
    data.tankIDs = {2, 4, 6};
    data.position = {{0,0}, {1.5,-0.5}, {1.5,0.5}};
    data.connections.push_back({0,1});
    data.connections.push_back({0,2});
    data.CD = {0.62, 0};

    independent.push_back(
        {
            "Valve Open",
            10,
            [&](State& s, SimulationData& d)
            {
                data.CD[1] = 0.62;
            }
        }
    );

    std::function<double(double, double)> getPressure = [&](double initV, double finalV)
    {
        if(initV <= 0.0) throw std::invalid_argument("[LSIM]: invalid volume of fluid: " + std::to_string(initV));

        return - BULK * (finalV - initV) / initV;
    };

    std::function<double(double, double, double, double, double)> getQ = [getPressure](double a, double aV, double b, double bV, double CD)
    {
        double p1 = getPressure(a, aV);
        double p2 = getPressure(b, bV);

        double Q = CD * PIPE_AREA * std::sqrt(2.0 * std::abs(p1 - p2) / RHO);

        double flow_direction = (p1 - p2 > 0) ? 1.0 : -1.0;

        return flow_direction * Q; // Q is from a to b, positive means into b, negative means into a
    };

    const FunctionFormat diff = [&data, getQ, getPressure](double t, const State& y) {
        State a(y.size(), 0.0);

        // change in position is velocity
        a[0] = y[1];
        // change in velocity is blah
        //a[1] = 

        // calculating pressure in tanks
        for(std::size_t i = 0; i < data.connections.size(); ++i)
        {
            Pair con = data.connections[i];
            int aID = data.tankIDs[con.first];
            int bID = data.tankIDs[con.second];
            double Q = getQ(y[aID], y[aID + 1], y[bID], y[bID + 1], data.CD[i]);

            a[data.tankIDs[con.first]] -= Q;
            a[data.tankIDs[con.second]] += Q;
        }

        return a;
    };

    #if LSIM_DER

    system = SimulationSystem{acc};

    #else

    system = diff;

    #endif
}
