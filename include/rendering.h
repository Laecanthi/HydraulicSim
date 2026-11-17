#pragma once

#include <vector>

#include "LGDL/LGDL.h"
#include "math.h"
#include "physics.h"

using namespace LGDL;

struct Gauge
{
    std::string title;
    Vec2 pos;
    float size;
    int major;
    int minor;
    double min;
    double max;
    double value;
};

Vec2 GetSpringEndpoint(const SpringInteraction& spring, const State& state, bool isA);
void DrawSpringShape(
    Renderer& renderer,
    const Vec2& start,
    const Vec2& end,
    int segments,
    float w,
    float t,
    const Color& color);
void DrawSprings(Renderer& renderer, const std::vector<SpringInteraction>& springs, const State& state);
void DrawGauge(Renderer& renderer, Gauge& g);
void DrawGaugeLabel(Renderer& renderer, Font font, Gauge& g);
void DrawPipe();
