#pragma once

#include <vector>

#include "LGDL/LGDL.h"
#include "math.h"
#include "physics.h"

struct Gauge
{
    std::string title;
    LGDL::Vec2 pos;
    float size;
    int major;
    int minor;
    double min;
    double max;
    double value;
};

LGDL::Vec2 GetSpringEndpoint(const SpringInteraction& spring, const State& state, bool isA);
void DrawSpringShape(
    LGDL::Renderer& renderer,
    const LGDL::Vec2& start,
    const LGDL::Vec2& end,
    int segments,
    float w,
    float t,
    const LGDL::Color& color);
void DrawSprings(LGDL::Renderer& renderer, const std::vector<SpringInteraction>& springs, const State& state);
void DrawGauge(LGDL::Renderer& renderer, Gauge& g);
void DrawGaugeLabel(LGDL::Renderer& renderer, LGDL::Font font, Gauge& g);
