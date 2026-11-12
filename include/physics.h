#pragma once

#include <cstddef>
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

struct CollisionInteraction
{
    std::size_t a = 0;
    std::size_t b = 0;
    double restitution = 0.95;
};

void AddSpring(
    std::vector<SpringInteraction>& springs,
    std::size_t a,
    std::size_t b,
    double stiffness,
    double restLength,
    double damping = 0.05);

void AddSpring(
    std::vector<SpringInteraction>& springs,
    std::size_t particle,
    const DVec2& anchor,
    double stiffness,
    double restLength,
    double damping = 0.05);

void AddSpring(
    std::vector<SpringInteraction>& springs,
    const DVec2& anchor,
    std::size_t particle,
    double stiffness,
    double restLength,
    double damping = 0.05);

void ApplySpringForces(
    const std::vector<SpringInteraction>& springs,
    const std::vector<double>& y,
    const std::vector<double>& yp,
    std::vector<double>& a,
    const std::vector<double>& masses);

void AddCollisionEvent(
    const CollisionInteraction& collision,
    const std::vector<double>& masses,
    const std::vector<float>& radii);

void AddFloorCollision(
    std::size_t particleIndex,
    double radius,
    double floorY = -1.0,
    double restitution = 0.65,
    double friction = 0.9995);
