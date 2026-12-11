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
    renderer.SetState(ID{0}, ID{10});
    //renderer.DrawRect({-100.0f, -101.0f}, {200.0f, 100.0f}, {0.5f, 0.5f, 0.5f, 1.0f});

    renderer.SetState(ID{0}, ID{5});
    //DrawSprings(renderer, springs, state);

    std::vector<Gauge> gauges;

    std::function<float(float, float)> getPressure = [&](float initV, float finalV)
    {
        finalV = (float)smoothPos(finalV, 1e-5); // makes finalV never equal to or below 0

        float r = initV / finalV;

        if(r <= rMAX)
            return K * (std::pow((r), B0Prime) - 1.0); // if pressure is below maximum, return true value

        float pMax = K * (std::pow((rMAX), B0Prime) - 1.0);
        float slope = B0 * std::pow(rMAX, B0Prime - 1.0);
        return pMax + slope * (r - rMAX); // if pressure is above maximum, return linearization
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
                500,
                getPressure(state[id], data.volume[i]) / 1E+5
            }
        );
    }

    //DrawPipe(renderer, 0.15f, 0.25f, {1,1.5f}, 0, {3,2.5f}, -LGDL::PI, {{2,1}, {2,2}});

    DrawPipe(renderer, 0.075f, 0.05f, {0.5,0.7}, 0, {1,0.7}, -LGDL::PI, {}); // front to return
    DrawPipe(renderer, 0.075f, 0.05f, {0.5,-0.7}, 0, {1,-0.7}, -LGDL::PI, {}); // pump to bottom

    DrawPipe(renderer, 0.075f, 0.05f, {0.5,-0.4}, 0, {1,0.4}, -LGDL::PI, {{0.85,-0.4},{0.85,0.4}}); // pump to front

    renderer.DrawRect({{0.85f, -0.2f}, {0.075f, 0.1f}, 0}, {0.2f, 0.2f, 0.2f, 0.4f}); // main shadow
    renderer.DrawRect({{0.85f, -0.2f}, {0.075f, 0.125f}, 0}, {0.2f, 0.2f, 0.2f, 0.1f}); // shadow

    DrawPipe(renderer, 0.075f, 0.05f, {0.5,0.4}, 0, {1,-0.2}, -LGDL::PI, {{0.65,0.4},{0.65,-0.2}}); // bottom to return

    DrawValve(renderer, 0.075f, {0.75, -0.7}, 0, data.valveOpening[0]); // pump to bottom
    DrawValve(renderer, 0.075f, {0.75, 0.7}, 0, data.valveOpening[1]); // front to return
    DrawValve(renderer, 0.075f, {0.85, 0}, LGDL::PI / 2, data.valveOpening[2]); // pump to front
    DrawValve(renderer, 0.075f, {0.65, 0}, LGDL::PI / 2, data.valveOpening[3]); // bottom to return

    //DrawPipe(renderer, 0.1f, 0.1f, {0.5f,0}, 0, {1,0}, -LGDL::PI, {});
    //renderer.DrawRect({1,static_cast<float>(state.first[0]) + 1}, {1, 0.25f}, {0.5, 0.5, 0.5, 1});
    renderer.DrawRect({1,static_cast<float>(state[0]) + 1}, {1, 0.25f}, {0.5f, 0.5f, 0.5f, 1});
    renderer.DrawLine({1.5f, 1}, {1.5f, static_cast<float>(state[0]) + 1}, 0.25f, {0.25f, 0.25f, 0.25f, 1});

    //DrawBezier(renderer, 0.015f, 50, {{-1, 0}, {-1, 1}, {-2, 1}, {-2, 2}}, {1,1,1,1});
    //DrawSpline(renderer, 0.015f, 1.0f, 50, {{-1, 0}, {-1, 1}, {-2, 1}, {-2, 2}}, {1,1,1,1});

    for(Gauge gauge : gauges)
    {
        DrawGauge(renderer, gauge);
    }

    renderer.SetState(ID{5}, ID{0});

    for(Gauge gauge : gauges)
    {
        DrawGaugeLabel(renderer, font, gauge);
    }

    //std::printf("%.4f, %.4f, %.4f, %.4f\n", data.volume[0],data.volume[1], data.volume[2], data.volume[3]);

    //renderer.Write(std::format("Piston Vel: {:4f}", state[1]), {1.5f,1}, 0.15f, font, {1,1,1,1});
    //renderer.Write(std::format("Piston pos: {:4f}", state[0]), {1.5f,1.5f}, 0.15f, font, {1,1,1,1});
    //renderer.Write(std::format("Tank Size: {:4f}L", data.volume[2] * 1000), {2,-1}, 0.15f, font, {1,1,1,1});
    //renderer.Write(std::format("Tank Size: {:4f}L", data.volume[3] * 1000), {2,0}, 0.15f, font, {1,1,1,1});
}
