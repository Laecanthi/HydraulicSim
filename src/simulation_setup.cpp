#include "../include/simulation_setup.h"

#include <vector>
#include <exception>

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

    state = State{0.50, 0.00, 0.0022, 0.05, 0.0021, 0.0021};
    data.tankIDs = {2, 3, 4, 5};
    data.volume = {0.002, 0.05, 0.0021, 0.0021};
    data.position = {{0,-0.5}, {0, 0.5}, {1.5,-0.5}, {1.5,0.5}};
    data.connections.push_back({0,2}); // pump to bottom
    data.connections.push_back({1,3}); // front to return
    data.connections.push_back({0,3}); // pump to front
    data.connections.push_back({1,2}); // bottom to return
    data.CD = {0.62, 0.62, 0.62, 0.62};
    data.valveOpening = {1, 1, 0, 0};
    data.pumpOn = true;

    /*independent.push_back(
        {
            "Vent",
            5,
            [&](State& s, SimulationData& d)
            {
                static bool done = false;
                if (done){
                    std::printf("attempting to vent more than once!\n");
                    return;
                }
                done = true;
                d.connections.push_back({1,-1});
            }
        }
    );*/

    independent.push_back(
        {
            "Back",
            5,
            [&](State& s, SimulationData& d)
            {
                d.valveOpening = {0, 0, 1, 1};
            }
        }
    );

    independent.push_back(
        {
            "Turn off pump",
            10,
            [&](State& s, SimulationData& d)
            {
                d.pumpOn = false;
            }
        }
    );

    std::function<double(double, double)> getPressure = [&](double initV, double finalV)
    {
        finalV = smoothPos(finalV, 1e-5); // makes finalV never equal to or below 0

        double r = initV / finalV;

        if(r <= rMAX)
            return K * (std::pow((r), B0Prime) - 1.0); // if pressure is below maximum, return true value

        double pMax = K * (std::pow((rMAX), B0Prime) - 1.0);
        double slope = B0 * std::pow(rMAX, B0Prime - 1.0);
        return pMax + slope * (r - rMAX); // if pressure is above maximum, return linearization
    };

    std::function<double(double, double, double, double, double, double)> getQ = [getPressure](double a, double aV, double b, double bV, double CD, double valveArea)
    {
        double p1 = getPressure(a, aV);
        double p2 = getPressure(b, bV);

        double Q = CD * PIPE_AREA * valveArea * std::sqrt(2.0 / RHO) * (p1 - p2) / std::sqrt(std::abs(p1 - p2) + 1e4);

        return Q; // Q is from a to b, positive means into b, negative means into a
    };

    std::function<double(double, double, double, double)> getQToAtmosphere = [getPressure](double a, double aV, double CD, double valveArea)
    {
        double p1 = getPressure(a, aV);
        double p2 = 0.0;

        double Q = CD * PIPE_AREA * valveArea * std::sqrt(2.0 / RHO) * (p1 - p2) / std::sqrt(std::abs(p1 - p2) + 1e4);

        return Q;
    };

    const FunctionFormat diff = [&data, getQ, getQToAtmosphere, getPressure](double t, const State& y) {
        State a(y.size(), 0.0);

        // change in position is velocity
        a[0] = y[1];

        // change in velocity is acceleration, via pressure
        const double Vmin = 1e-4;
        const double MASS   = 2.5;
        const double K_STOP = 2e6;     // N/m
        const double C_STOP = 1.5e3;   // N·s/m
        const double W      = 2e-4;    // smoothing width (m)
        const double STOP_DIST = 0.1;  // distance that springs affect

        double x = y[0];
        double over  = smoothPos(STOP_DIST + x - 1.0, W);        // ~penetration past upper stop
        double under = smoothPos(STOP_DIST - x, W);              // ~penetration past lower stop

        // damper fades in smoothly with penetration instead of switching on
        double sOver  = over  / (over  + W);
        double sUnder = under / (under + W);

        double F = -K_STOP * over  - C_STOP * sOver  * y[1]
                +  K_STOP * under - C_STOP * sUnder * y[1];
        a[1] += F / MASS;

        // chamber volumes: smooth, no kinks
        double V2 = smoothPos(x,       W) * CYLINDER_AREA + Vmin;
        double V3 = smoothPos(1.0 - x, W) * CYLINDER_AREA + Vmin;

        a[1] += (  getPressure(y[data.tankIDs[2]], V2)
                -  getPressure(y[data.tankIDs[3]], V3))
                * CYLINDER_AREA / 2.5;

        a[1] -= y[1] * 0.25; // friction
        a[1] -= 9.8; // a cool thing called gravity

        data.volume[2] = V2;
        data.volume[3] = V3;

        // calculating pressure in tanks

        // connection 0: moving 1L/s from 1 to 0 (imagine a pump in between)
        // naive implementation

        double tank1Pressure = getPressure(y[data.tankIDs[1]], data.volume[1]);

        double rate = 0.001 - smoothPos((tank1Pressure - 1e6 + 2500) / 1e9, 1e-4);
        rate = 0.001 - smoothPos(rate, 1e-4);

        if(!data.pumpOn) rate = 0;

        double deltaP = getPressure(y[data.tankIDs[0]], data.volume[0]) - tank1Pressure;

        double slip = deltaP * 1e-3 / 1.5e7 * 0.25; // 25% slip at 150 bar

        rate -= slip;

        //rate *= 10;
        //rate = std::max(rate, 0.0);

        a[data.tankIDs[0]] += rate;
        a[data.tankIDs[1]] -= rate;

        for(std::size_t i = 0; i < data.connections.size(); ++i)
        {
            Pair con = data.connections[i];

            if(con.second == -1)
            {
                int ID = data.tankIDs[con.first];
                double Q = getQToAtmosphere(y[ID], data.volume[con.first], data.CD[i], data.valveOpening[i]);

                a[ID] -= Q;
            }else{
                int aID = data.tankIDs[con.first];
                int bID = data.tankIDs[con.second];
                double Q = getQ(y[aID], data.volume[con.first], y[bID], data.volume[con.second], data.CD[i], data.valveOpening[i]);

                a[aID] -= Q;
                a[bID] += Q;
            }
        }

        return a;
    };

    #if LSIM_DER

    system = SimulationSystem{acc};

    #else

    system = diff;

    #endif
}
