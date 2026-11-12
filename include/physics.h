#pragma once

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "events.h"
#include "math.h"

struct SpringInteraction
{
    std::size_t a = 0;
    std::size_t b = 0;
    bool aIsFixed = false;
    bool bIsFixed = false;
    DVec2 anchorA{0.0, 0.0};
    DVec2 anchorB{0.0, 0.0};
    double stiffness = 0.0;
    double restLength = 1.0;
    double damping = 0.05;
};

inline void AddSpring(
    std::vector<SpringInteraction>& springs,
    std::size_t a,
    std::size_t b,
    double stiffness,
    double restLength,
    double damping = 0.05)
{
    springs.push_back({a, b, false, false, {0.0, 0.0}, {0.0, 0.0}, stiffness, restLength, damping});
}

inline void AddSpring(
    std::vector<SpringInteraction>& springs,
    std::size_t particle,
    const DVec2& anchor,
    double stiffness,
    double restLength,
    double damping = 0.05)
{
    springs.push_back({particle, 0, false, true, {0.0, 0.0}, anchor, stiffness, restLength, damping});
}

inline void AddSpring(
    std::vector<SpringInteraction>& springs,
    const DVec2& anchor,
    std::size_t particle,
    double stiffness,
    double restLength,
    double damping = 0.05)
{
    springs.push_back({0, particle, true, false, anchor, {0.0, 0.0}, stiffness, restLength, damping});
}

inline void ApplySpringForces(
    const std::vector<SpringInteraction>& springs,
    const std::vector<double>& y,
    const std::vector<double>& yp,
    std::vector<double>& a,
    const std::vector<double>& masses)
{
    for (const auto& spring : springs)
    {
        const std::size_t particleCount = y.size() / 2;

        const auto pointForA = [&]() -> DVec2
        {
            if (spring.aIsFixed)
            {
                return spring.anchorA;
            }
            if (spring.a >= particleCount)
            {
                return {0.0, 0.0};
            }
            return {y[2 * spring.a], y[2 * spring.a + 1]};
        };

        const auto pointForB = [&]() -> DVec2
        {
            if (spring.bIsFixed)
            {
                return spring.anchorB;
            }
            if (spring.b >= particleCount)
            {
                return {0.0, 0.0};
            }
            return {y[2 * spring.b], y[2 * spring.b + 1]};
        };

        const DVec2 pa = pointForA();
        const DVec2 pb = pointForB();
        const DVec2 rel = pb - pa;
        const double dist = std::max(rel.mag(), 1e-9);
        const DVec2 dir = rel / dist;

        const double velA = spring.aIsFixed ? 0.0 : yp[2 * spring.a];
        const double velB = spring.bIsFixed ? 0.0 : yp[2 * spring.b];
        const double velAY = spring.aIsFixed ? 0.0 : yp[2 * spring.a + 1];
        const double velBY = spring.bIsFixed ? 0.0 : yp[2 * spring.b + 1];
        const double relVel = ((velB - velA) * dir.x) + ((velBY - velAY) * dir.y);
        const double forceMag = -(spring.stiffness * (dist - spring.restLength)) - (spring.damping * relVel);
        const DVec2 force = dir * forceMag;

        if (!spring.aIsFixed && spring.a < particleCount)
        {
            const std::size_t ia = spring.a * 2;
            a[ia] -= force.x / masses[spring.a];
            a[ia + 1] -= force.y / masses[spring.a];
        }

        if (!spring.bIsFixed && spring.b < particleCount)
        {
            const std::size_t ib = spring.b * 2;
            a[ib] += force.x / masses[spring.b];
            a[ib + 1] += force.y / masses[spring.b];
        }
    }
}

inline LGDL::Vec2 GetSpringEndpoint(const SpringInteraction& spring, const State& state, bool isA)
{
    const std::size_t idx = isA ? spring.a : spring.b;
    if ((isA && spring.aIsFixed) || (!isA && spring.bIsFixed))
    {
        const DVec2& anchor = isA ? spring.anchorA : spring.anchorB;
        return {static_cast<float>(anchor.x), static_cast<float>(anchor.y)};
    }

    return {
        static_cast<float>(state.first[2 * idx]),
        static_cast<float>(state.first[2 * idx + 1])
    };
}

inline void DrawSpringShape(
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

inline void DrawSprings(LGDL::Renderer& renderer, const std::vector<SpringInteraction>& springs, const State& state)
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

struct CollisionInteraction
{
    std::size_t a = 0;
    std::size_t b = 0;
    double restitution = 0.95;
};

inline void AddCollisionEvent(
    const CollisionInteraction& collision,
    const std::vector<double>& masses,
    const std::vector<float>& radii)
{
    AddDepEvent({
        "Collision " + std::to_string(collision.a) + "-" + std::to_string(collision.b),
        [collision, radii](const State& s)
        {
            const DVec2 pa{s.first[2 * collision.a], s.first[2 * collision.a + 1]};
            const DVec2 pb{s.first[2 * collision.b], s.first[2 * collision.b + 1]};
            const double sqrDist = (pb - pa).sqrMag();
            const double sqrRad = (radii[collision.a] + radii[collision.b]);
            return sqrDist - (sqrRad * sqrRad);
        },
        [collision, masses, radii](State& s)
        {
            const DVec2 pa{s.first[2 * collision.a], s.first[2 * collision.a + 1]};
            const DVec2 pb{s.first[2 * collision.b], s.first[2 * collision.b + 1]};
            const DVec2 va{s.second[2 * collision.a], s.second[2 * collision.a + 1]};
            const DVec2 vb{s.second[2 * collision.b], s.second[2 * collision.b + 1]};

            DVec2 normal = pa - pb;
            if (normal.sqrMag() < 1e-12)
            {
                normal = {1.0, 0.0};
            }
            normal.Normalize();

            const double da = Dot(va, normal);
            const double db = Dot(vb, normal);
            const double totalMass = masses[collision.a] + masses[collision.b];
            const double impulse = ((da - db) * totalMass) / (totalMass == 0.0 ? 1.0 : totalMass);

            const DVec2 deltaV = normal * impulse;

            s.second[2 * collision.a] -= deltaV.x / masses[collision.a];
            s.second[2 * collision.a + 1] -= deltaV.y / masses[collision.a];
            s.second[2 * collision.b] += deltaV.x / masses[collision.b];
            s.second[2 * collision.b + 1] += deltaV.y / masses[collision.b];
        },
        Direction::Negative,
        true
    });
}

inline void AddFloorCollision(
    std::size_t particleIndex,
    double radius,
    double floorY = -1.0,
    double restitution = 0.65,
    double friction = 0.9995)
{
    AddConditionEvent({
        "floor",
        [particleIndex, floorY, radius](const State& s)
        {
            return s.first[2 * particleIndex + 1] - (floorY + radius);
        },
        [particleIndex, floorY, radius, restitution, friction](State& s)
        {
            const std::size_t i = 2 * particleIndex;
            s.first[i + 1] = floorY + radius + 1E-9;
            s.second[i] *= friction;
            s.second[i + 1] *= -restitution;

            if (s.second[i + 1] < 1E-9)
            {
                s.first[i + 1] = floorY + radius + 1E-9;
                s.second[i + 1] = 0.0;
            }
        }
    });
}
