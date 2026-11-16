#include "../include/rendering.h"

#include <algorithm>
#include <format>

LGDL::Vec2 GetSpringEndpoint(const SpringInteraction& spring, const State& state, bool isA)
{
    const std::size_t idx = isA ? spring.a : spring.b;
    if ((isA && spring.aIsFixed) || (!isA && spring.bIsFixed))
    {
        const DVec2& anchor = isA ? spring.anchorA : spring.anchorB;
        return {static_cast<float>(anchor.x), static_cast<float>(anchor.y)};
    }

    if (2 * idx + 1 >= state.first.size())
    {
        return {0.0f, 0.0f};
    }

    return {static_cast<float>(state.first[2 * idx]), static_cast<float>(state.first[2 * idx + 1])};
}

void DrawSpringShape(
    LGDL::Renderer& renderer,
    const LGDL::Vec2& start,
    const LGDL::Vec2& end,
    int segments,
    float w,
    float t,
    const LGDL::Color& color)
{
    LGDL::Vec2 diff = end - start;
    float dist = LGDL::VMag(diff);
    if (dist < 1e-6f)
    {
        return;
    }

    LGDL::Vec2 dir = diff / dist;
    float eLength = w * 2.0f;
    if (dist / 4.0f < eLength)
    {
        eLength = dist / 4.0f;
    }

    LGDL::Vec2 ss = start + dir * eLength;
    LGDL::Vec2 se = end - dir * eLength;
    float sd = dist - eLength * 2.0f;
    renderer.DrawLine(start, ss, t, color);
    renderer.DrawLine(end, se, t, color);

    LGDL::Vec2 perp = {-dir.y, dir.x};
    segments *= 2;
    float segment = sd / (segments + 1);
    renderer.DrawLine(ss, ss + dir * segment + perp * w, t, color);
    renderer.DrawLine(se, se - dir * segment - perp * w, t, color);

    float joint = t * 0.6f;
    for (int i = 1; i < segments; ++++i)
    {
        renderer.DrawLine(ss + dir * segment * i + perp * w, ss + dir * segment * (i + 1) - perp * w, t, color);
        renderer.DrawCircle(6, {ss + dir * segment * i + perp * w, {joint, joint}, 0}, color);
    }
    for (int i = 2; i < segments; ++++i)
    {
        renderer.DrawLine(ss + dir * segment * i - perp * w, ss + dir * segment * (i + 1) + perp * w, t, color);
        renderer.DrawCircle(6, {ss + dir * segment * i - perp * w, {joint, joint}, 0}, color);
    }

    renderer.DrawCircle(6, {ss + dir * segment * segments - perp * w, {joint, joint}, 0}, color);
    renderer.DrawCircle(6, {ss, {joint, joint}, 0}, color);
    renderer.DrawCircle(6, {se, {joint, joint}, 0}, color);

    float radius = t * 2.0f;
    renderer.DrawCircle(8, {start, {radius, radius}, 0}, color);
    renderer.DrawCircle(8, {end, {radius, radius}, 0}, color);
}

void DrawSprings(LGDL::Renderer& renderer, const std::vector<SpringInteraction>& springs, const State& state)
{
    for (const auto& spring : springs)
    {
        const LGDL::Vec2 start = GetSpringEndpoint(spring, state, true);
        const LGDL::Vec2 end = GetSpringEndpoint(spring, state, false);
        const float springLength = LGDL::VMag(end - start);
        const float targetLength = static_cast<float>(spring.restLength);
        const float stress = targetLength > 0.0f
            ? std::clamp((springLength - targetLength) / targetLength, 0.0f, 1.0f)
            : 0.0f;

        LGDL::Color color = {1.0f, 1.0f - stress, 1.0f - stress, 1.0f};
        DrawSpringShape(renderer, start, end, 5, 0.025f * static_cast<float>(spring.stiffness), 0.01f, color);
    }
}

void DrawGauge(LGDL::Renderer& renderer, Gauge& g)
{
    renderer.DrawCircle(32, {g.pos, {g.size * 1.1f, g.size *1.1f}, 0}, {0.5f,0.5f,0.5f,1});
    renderer.DrawCircle(32, {g.pos, {g.size, g.size}, 0}, {0.9f,0.9f,0.9f,1});

    float majorStep = LGDL::PI * 1.5f / (float)(g.major - 1);
    float minorStep = majorStep / (float)g.minor;

    float angle = - LGDL::PI * 0.75f;
    for(int M = 1; M < g.major; ++M)
    {
        renderer.DrawRect({g.pos + LGDL::Vec2(cosf(angle) * g.size * 0.825f, sinf(angle) * g.size * 0.825f),
                          {0.15f * g.size, 0.025f * g.size}, angle},
                          {0.1f, 0.1f, 0.1f, 1});

        float minorAngle = angle;
        for(int m = 1; m < g.minor; ++m)
        {
            minorAngle -= minorStep;
            renderer.DrawRect({g.pos + LGDL::Vec2(cosf(minorAngle) * g.size * 0.85f, sinf(minorAngle) * g.size * 0.85f),
                              {0.1f * g.size, 0.01f * g.size}, minorAngle},
                              {0.1f, 0.1f, 0.1f, 1});
        }

        angle -= majorStep;
    }

    renderer.DrawRect({g.pos + LGDL::Vec2(cosf(angle) * g.size * 0.825f, sinf(angle) * g.size * 0.825f),
                          {0.15f * g.size, 0.025f * g.size}, angle},
                          {0.1f, 0.1f, 0.1f, 1});
    
    renderer.DrawLineArc(32, 0.015f * g.size, -LGDL::PI * 0.75f, LGDL::PI * 0.75f,
                         {g.pos, {g.size * 0.9f, g.size * 0.9f}, LGDL::PI * 0.5f},
                         {0.1f, 0.1f, 0.1f, 1});

    float needle = - static_cast<float>((g.value - g.min) / g.max);
    needle *= LGDL::PI * 1.5f;
    needle -= LGDL::PI * 0.75f;

    renderer.DrawCircle(12, {g.pos, {0.05f * g.size, 0.05f * g.size}, 0}, {0.5f, 0.5f, 0.5f, 1});
    renderer.DrawCircle(12, {g.pos, {0.025f * g.size, 0.025f * g.size}, 0}, {0.95f, 0.1f, 0.1f, 1});
    renderer.DrawLine(g.pos, g.pos + LGDL::Vec2(
                      cosf(needle) * g.size * 0.7f, sinf(needle) * g.size * 0.7f),
                      0.025f * g.size,
                      {0.95f, 0.1f, 0.1f, 1});
}

void DrawGaugeLabel(LGDL::Renderer& renderer, LGDL::Font font, Gauge& g)
{
    renderer.Write(g.title, g.pos - LGDL::Vec2(0, 0.75f * g.size), 0.15f * g.size, font, {0.1f, 0.1f, 0.1f, 1}, 21);
    renderer.Write(std::format("{0:.2f}", g.value), g.pos - LGDL::Vec2(0, 0.8f * g.size), 0.1f * g.size, font, {0.1f, 0.1f, 0.1f, 1}, 23);

    float angleStep = LGDL::PI * 1.5f / (float)(g.major - 1);
    double valueStep = (g.max - g.min) / (double)(g.major - 1);

    float angle = - LGDL::PI * 0.75f;
    double v = (double)g.min;
    for(int M = 0; M < g.major; ++M)
    {
        LGDL::Vec2 position = LGDL::Vec2(cosf(angle) * g.size * 0.75f, sinf(angle) * g.size * 0.75f);

        int anchor = 11;

        if(position.x>-0.015f)
        {
            anchor += 10;
            if(position.x>0.015f) anchor += 10;
        }

        if(position.y>-0.015f)
        {
            anchor++;
            if(position.y>0.015f) anchor++;
        }

        position += g.pos;

        renderer.Write(std::format("{0:.2g}", v), position,
                       0.1f * g.size,
                       font, {0.1f, 0.1f, 0.1f, 1},
                       anchor
                    );
        angle -= angleStep;
        v += valueStep;
    }
}