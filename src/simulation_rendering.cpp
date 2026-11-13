#include "../include/simulation_rendering.h"

#include "../include/rendering.h"

void DrawSimulationScene(
    LGDL::Renderer& renderer,
    const std::vector<SpringInteraction>& springs,
    const State& state)
{
    renderer.SetState(0, 10);
    renderer.DrawRect({-100.0f, -101.0f}, {200.0f, 100.0f}, {0.5f, 0.5f, 0.5f, 1.0f});

    renderer.SetState(0, 5);
    DrawSprings(renderer, springs, state);

    for (std::size_t i = 0; i + 1 < state.first.size(); i += 2)
    {
        renderer.DrawCircle(16, {{static_cast<float>(state.first[i]), static_cast<float>(state.first[i + 1])}, {0.15f, 0.15f}, 0}, {0, 0, 1, 1});
    }

    renderer.SetState(5, 0);
}
