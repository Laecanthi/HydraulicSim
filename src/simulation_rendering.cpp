#include "../include/simulation_rendering.h"

#include "../include/rendering.h"
#include <format>
#include <algorithm>

void DrawSimulationScene(
    LGDL::Renderer& renderer,
    LGDL::Font& font,
    const State& state,
    const SimulationData& data)
{
    renderer.SetState(0, 10);
    renderer.DrawRect({-100.0f, -101.0f}, {200.0f, 100.0f}, {0.5f, 0.5f, 0.5f, 1.0f});

    renderer.SetState(0, 5);
    //DrawSprings(renderer, springs, state);

    std::vector<float> pressure;
    std::vector<float> sideLength;
    pressure.resize(state.first.size());
    sideLength.resize(state.first.size());
    const float padding = 0.2f;
    float acc = 0;
    for(int i = 0; i < state.first.size(); ++i)
    {
        pressure[i] = static_cast<float>((data.volume[i] - state.first[i]) / data.volume[i]);
        sideLength[i] = sqrtf(static_cast<float>(data.volume[i]));
        float fill = std::min(pressure[i], 1.0f) * sideLength[i];
        float overpressure = std::max(pressure[i], 1.0f) - 1.0f;
        renderer.DrawRect({acc - padding, -padding}, {sideLength[i] + padding*2, sideLength[i] + padding*2}, {0.5f + overpressure, 0.5f - overpressure, 0.5f - overpressure, 1.0f});
        renderer.DrawRect({acc, 0.0f}, {sideLength[i], fill}, {0.2f, 0.6f, 0.9f, 1});
        acc += sideLength[i] + 0.5f;
    }

    renderer.SetState(5, 0);

    acc = 0;
    for(int i = 0; i < state.first.size(); ++i)
    {
        renderer.Write(std::format("{0:.2f}", pressure[i]), {acc, -0.2f - padding}, 0.15f, font, {1,1,1,1});
        acc += sideLength[i] + 0.5f;
    }
    
}
