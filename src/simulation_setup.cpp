#include "../include/simulation_setup.h"

#include <vector>

void InitializeSimulationSystem(
    SimulationSystem& system,
    State& state,
    std::vector<SpringInteraction>& springs,
    std::vector<IndEvent>& independent,
    std::vector<DepEvent>& dependent,
    std::vector<ConditionEvent>& conditions)
{
    (void)independent;
    (void)dependent;
    (void)conditions;

    state = State{{0.0,0.0, 1.0,0.0}, {0.0,0.0, 0.0,0.0}};
    springs.clear();

    const std::vector<double> masses = {2.0, 1.0};
    const std::vector<float> radii = {0.4f, 0.2f};

    AddSpring(springs, 0, 1, 5.0, 1.0, 0.2);
    AddSpring(springs, 0, DVec2{0.0, 0.0}, 2.0, 1.3, 0.1);
    AddCollisionEvent({0, 1, 0.9}, masses, radii);
    AddFloorCollision(0, 0.4, -1.0, 0.65, 0.9995);
    AddFloorCollision(1, 0.2, -1.0, 0.65, 0.9995);

    const SimulationAccel accel = [&](double, const std::vector<double>& y, const std::vector<double>& yp) {
        std::vector<double> a(y.size(), 0.0);

        ApplySpringForces(springs, y, yp, a, masses);

        constexpr double gravity = -9.81;
        for (std::size_t i = 1; i < y.size(); i += 2)
        {
            a[i] += gravity;
        }

        return a;
    };

    system = SimulationSystem{accel};
}
