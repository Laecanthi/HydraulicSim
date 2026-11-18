#include "../include/physics.h"

#include <algorithm>
#include <cmath>
#include <string>

void AddSpring(
    std::vector<SpringInteraction>& springs,
    std::size_t a,
    std::size_t b,
    double stiffness,
    double restLength,
    double damping)
{
    springs.push_back({a, b, false, false, {0.0, 0.0}, {0.0, 0.0}, stiffness, restLength, damping});
}

void AddSpring(
    std::vector<SpringInteraction>& springs,
    std::size_t particle,
    const DVec2& anchor,
    double stiffness,
    double restLength,
    double damping)
{
    springs.push_back({particle, 0, false, true, {0.0, 0.0}, anchor, stiffness, restLength, damping});
}

void AddSpring(
    std::vector<SpringInteraction>& springs,
    const DVec2& anchor,
    std::size_t particle,
    double stiffness,
    double restLength,
    double damping)
{
    springs.push_back({0, particle, true, false, anchor, {0.0, 0.0}, stiffness, restLength, damping});
}

void ApplySpringForces(
    const std::vector<SpringInteraction>& springs,
    const std::vector<double>& y,
    const std::vector<double>& yp,
    std::vector<double>& a,
    const std::vector<double>& masses)
{
    if (y.size() < 2 || yp.size() < 2 || a.size() < y.size())
    {
        return;
    }

    for (const auto& spring : springs)
    {
        const std::size_t particleCount = y.size() / 2;

        if (spring.a >= masses.size() && !spring.aIsFixed)
        {
            continue;
        }
        if (spring.b >= masses.size() && !spring.bIsFixed)
        {
            continue;
        }

        const auto pointForA = [&]() -> DVec2
        {
            if (spring.aIsFixed)
            {
                return spring.anchorA;
            }
            if (spring.a >= particleCount || 2 * spring.a + 1 >= y.size())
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
            if (spring.b >= particleCount || 2 * spring.b + 1 >= y.size())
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

        const auto velocityForA = [&]() -> DVec2
        {
            if (spring.aIsFixed || spring.a >= particleCount || 2 * spring.a + 1 >= yp.size())
            {
                return {0.0, 0.0};
            }
            return {yp[2 * spring.a], yp[2 * spring.a + 1]};
        };

        const auto velocityForB = [&]() -> DVec2
        {
            if (spring.bIsFixed || spring.b >= particleCount || 2 * spring.b + 1 >= yp.size())
            {
                return {0.0, 0.0};
            }
            return {yp[2 * spring.b], yp[2 * spring.b + 1]};
        };

        const DVec2 velA = velocityForA();
        const DVec2 velB = velocityForB();
        const double relVel = ((velB.x - velA.x) * dir.x) + ((velB.y - velA.y) * dir.y);
        const double forceMag = -(spring.stiffness * (dist - spring.restLength)) - (spring.damping * relVel);
        const DVec2 force = dir * forceMag;

        if (!spring.aIsFixed && spring.a < particleCount && spring.a < masses.size())
        {
            const std::size_t ia = spring.a * 2;
            if (ia + 1 < a.size())
            {
                a[ia] -= force.x / masses[spring.a];
                a[ia + 1] -= force.y / masses[spring.a];
            }
        }

        if (!spring.bIsFixed && spring.b < particleCount && spring.b < masses.size())
        {
            const std::size_t ib = spring.b * 2;
            if (ib + 1 < a.size())
            {
                a[ib] += force.x / masses[spring.b];
                a[ib + 1] += force.y / masses[spring.b];
            }
        }
    }
}

#if LSIM_DER
void AddCollisionEvent(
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

void AddFloorCollision(
    std::size_t particleIndex,
    double radius,
    double floorY,
    double restitution,
    double friction)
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
#endif