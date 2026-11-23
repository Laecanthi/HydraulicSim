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
    //renderer.DrawRect({-100.0f, -101.0f}, {200.0f, 100.0f}, {0.5f, 0.5f, 0.5f, 1.0f});

    renderer.SetState(0, 5);
    //DrawSprings(renderer, springs, state);

    std::vector<Gauge> gauges;

    std::function<float(float, float)> getPressure = [&](float initV, float finalV)
    {
        return - 1.4E+9f * (finalV - initV) / initV;
    };
    
    for(int i = 0; i < data.tankIDs.size(); ++i)
    {
        const int id = data.tankIDs[i];
        
        renderer.DrawRect({{static_cast<float>(data.position[i].first), static_cast<float>(data.position[i].second)},
                           {1, 1}, 0}, {0.75f, 0.75f, 0.75f, 1});

        gauges.push_back(
            Gauge{
                std::format("tank {}", id),
                "Bar",
                {static_cast<float>(data.position[i].first), static_cast<float>(data.position[i].second)},
                0.4f,
                5,
                5,
                0,
                100,
                getPressure(state[id], state[id+1]) / 1E+5
            }
        );
    }

    //DrawPipe(renderer, 0.15f, 0.25f, {1,1.5f}, 0, {3,2.5f}, -LGDL::PI, {{2,1}, {2,2}});
    DrawPipe(renderer, 0.1f, 0.1f, {0.5,0.15}, 0, {1,0.5}, -LGDL::PI, {{0.75,0.15},{0.75,0.5}});
    DrawPipe(renderer, 0.1f, 0.1f, {0.5,-0.15}, 0, {1,-0.5}, -LGDL::PI, {{0.75,-0.15},{0.75,-0.5}});
    //DrawPipe(renderer, 0.1f, 0.1f, {0.5f,0}, 0, {1,0}, -LGDL::PI, {});
    //renderer.DrawRect({1,static_cast<float>(state.first[0]) + 1}, {1, 0.25f}, {0.5, 0.5, 0.5, 1});
    renderer.DrawRect({1,static_cast<float>(state[0]) + 1}, {1, 0.25f}, {0.5f, 0.5f, 0.5f, 1});
    renderer.DrawLine({1.5f, 1}, {1.5f, static_cast<float>(state[0]) + 1}, 0.25f, {0.25f, 0.25f, 0.25f, 1});

    for(Gauge gauge : gauges)
    {
        DrawGauge(renderer, gauge);
    }

    renderer.SetState(5, 0);

    for(Gauge gauge : gauges)
    {
        DrawGaugeLabel(renderer, font, gauge);
    }
}
