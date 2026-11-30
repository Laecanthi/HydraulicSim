#pragma once

#include <vector>

#include "LGDL/LGDL.h"
#include "math.h"
#include "physics.h"

using namespace LGDL;

struct Gauge
{
    std::string title;
    std::string unit;
    Vec2 pos;
    float size;
    int major;
    int minor;
    double min;
    double max;
    double value;
};

std::string format_compact(double value);
std::string format_unit(double value, std::string unit);
#if LSIM_DER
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
#endif
void DrawGauge(Renderer& renderer, Gauge& g);
void DrawGaugeLabel(Renderer& renderer, Font font, Gauge& g);
void DrawPipe(Renderer& renderer, float diameter, float bendRadius, Vec2 startPos, float startAngle, Vec2 endPos, float endAngle, std::vector<Vec2> bends);

void DrawValve(Renderer& renderer, float diameter, Vec2 pos, float angle, float value);

void DrawBezier(Renderer& renderer, float thickness, int segments, std::vector<Vec2> points, const Color& color);

void DrawSpline(Renderer& renderer, float thickness, float tau, int segments, std::vector<Vec2> points, const Color& color);