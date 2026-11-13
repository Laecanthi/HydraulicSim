#include "../include/rendering.h"

#include <algorithm>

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
