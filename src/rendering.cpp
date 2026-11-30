#include "../include/rendering.h"

#include <algorithm>
#include <format>

std::string format_compact(double value)
{
    static const char* suffixes[] = { "", "K", "M", "B", "T" };
    
    if (value == 0) return "0.00";
    
    // Determine the magnitude index (0 = none, 1 = K, 2 = M, etc.)
    int i = std::max(0, std::min(4, static_cast<int>(std::log10(std::abs(value)) / 3)));
    
    // Scale the number down to the appropriate suffix
    double scaled = value / std::pow(1000, i);
    
    // Format to 3 significant figures dynamically based on size
    if (std::abs(scaled) >= 100) {
        return std::format("{:.0f}{}", scaled, suffixes[i]); // e.g., 123M
    } else if (std::abs(scaled) >= 10) {
        return std::format("{:.1f}{}", scaled, suffixes[i]); // e.g., 12.3M
    } else {
        return std::format("{:.2f}{}", scaled, suffixes[i]); // e.g., 1.23M
    }
}

std::string format_unit(double value, std::string unit)
{
    static const char* suffixes[] = { "p", "n", "micro", "m", "", "k", "M", "G", "T" };
    // 4 lower than none, 4 higher than none
    
    if (value == 0) return "0.00" + unit;
    
    // Determine the magnitude index (2 = micro, 3 = m, 4 = none, 5 = k, 6 = M, etc.)
    int i = 4 + std::max(-4, std::min(4, static_cast<int>(std::log10(std::abs(value)) / 3)));
    
    // Scale the number down to the appropriate suffix
    double scaled = value / std::pow(1000, i - 4);
    
    // Format to 3 significant figures dynamically based on size
    if (std::abs(scaled) >= 100) {
        return std::format("{:.0f}{}{}", scaled, suffixes[i], unit); // e.g., 123MPa
    } else if (std::abs(scaled) >= 10) {
        return std::format("{:.1f}{}{}", scaled, suffixes[i], unit); // e.g., 12.3km
    } else {
        return std::format("{:.2f}{}{}", scaled, suffixes[i], unit); // e.g., 1.23ns
    }
}

#if LSIM_DER
Vec2 GetSpringEndpoint(const SpringInteraction& spring, const State& state, bool isA)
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
    Renderer& renderer,
    const Vec2& start,
    const Vec2& end,
    int segments,
    float w,
    float t,
    const Color& color)
{
    Vec2 diff = end - start;
    float dist = VMag(diff);
    if (dist < 1e-6f)
    {
        return;
    }

    Vec2 dir = diff / dist;
    float eLength = w * 2.0f;
    if (dist / 4.0f < eLength)
    {
        eLength = dist / 4.0f;
    }

    Vec2 ss = start + dir * eLength;
    Vec2 se = end - dir * eLength;
    float sd = dist - eLength * 2.0f;
    renderer.DrawLine(start, ss, t, color);
    renderer.DrawLine(end, se, t, color);

    Vec2 perp = {-dir.y, dir.x};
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

void DrawSprings(Renderer& renderer, const std::vector<SpringInteraction>& springs, const State& state)
{
    for (const auto& spring : springs)
    {
        const Vec2 start = GetSpringEndpoint(spring, state, true);
        const Vec2 end = GetSpringEndpoint(spring, state, false);
        const float springLength = VMag(end - start);
        const float targetLength = static_cast<float>(spring.restLength);
        const float stress = targetLength > 0.0f
            ? std::clamp((springLength - targetLength) / targetLength, 0.0f, 1.0f)
            : 0.0f;

        Color color = {1.0f, 1.0f - stress, 1.0f - stress, 1.0f};
        DrawSpringShape(renderer, start, end, 5, 0.025f * static_cast<float>(spring.stiffness), 0.01f, color);
    }
}
#endif

void DrawGauge(Renderer& renderer, Gauge& g)
{
    renderer.DrawCircle(32, {g.pos, {g.size * 1.1f, g.size *1.1f}, 0}, {0.5f,0.5f,0.5f,1});
    renderer.DrawCircle(32, {g.pos, {g.size, g.size}, 0}, {0.9f,0.9f,0.9f,1});

    float majorStep = PI * 1.5f / (float)(g.major - 1);
    float minorStep = majorStep / (float)g.minor;

    float angle = - PI * 0.75f;
    for(int M = 1; M < g.major; ++M)
    {
        renderer.DrawRect({g.pos + Vec2(cosf(angle) * g.size * 0.825f, sinf(angle) * g.size * 0.825f),
                          {0.15f * g.size, 0.025f * g.size}, angle},
                          {0.1f, 0.1f, 0.1f, 1});

        float minorAngle = angle;
        for(int m = 1; m < g.minor; ++m)
        {
            minorAngle -= minorStep;
            renderer.DrawRect({g.pos + Vec2(cosf(minorAngle) * g.size * 0.85f, sinf(minorAngle) * g.size * 0.85f),
                              {0.1f * g.size, 0.01f * g.size}, minorAngle},
                              {0.1f, 0.1f, 0.1f, 1});
        }

        angle -= majorStep;
    }

    renderer.DrawRect({g.pos + Vec2(cosf(angle) * g.size * 0.825f, sinf(angle) * g.size * 0.825f),
                          {0.15f * g.size, 0.025f * g.size}, angle},
                          {0.1f, 0.1f, 0.1f, 1});
    
    renderer.DrawLineArc(32, 0.015f * g.size, -PI * 0.75f, PI * 0.75f,
                         {g.pos, {g.size * 0.9f, g.size * 0.9f}, PI * 0.5f},
                         {0.1f, 0.1f, 0.1f, 1});

    float needle = - static_cast<float>((g.value - g.min) / g.max);
    needle *= PI * 1.5f;
    needle -= PI * 0.75f;

    renderer.DrawCircle(12, {g.pos, {0.05f * g.size, 0.05f * g.size}, 0}, {0.5f, 0.5f, 0.5f, 1});
    renderer.DrawCircle(12, {g.pos, {0.025f * g.size, 0.025f * g.size}, 0}, {0.95f, 0.1f, 0.1f, 1});
    renderer.DrawLine(g.pos, g.pos + Vec2(
                      cosf(needle) * g.size * 0.7f, sinf(needle) * g.size * 0.7f),
                      0.025f * g.size,
                      {0.95f, 0.1f, 0.1f, 1});
}

void DrawGaugeLabel(Renderer& renderer, Font font, Gauge& g)
{
    renderer.Write(g.title, g.pos - Vec2(0, 0.75f * g.size), 0.15f * g.size, font, {0.1f, 0.1f, 0.1f, 1}, 21);
    renderer.Write(format_unit(g.value, g.unit), g.pos - Vec2(0, 0.8f * g.size), 0.1f * g.size, font, {0.1f, 0.1f, 0.1f, 1}, 23);

    float angleStep = PI * 1.5f / (float)(g.major - 1);
    double valueStep = (g.max - g.min) / (double)(g.major - 1);

    float angle = - PI * 0.75f;
    double v = (double)g.min;
    for(int M = 0; M < g.major; ++M)
    {
        Vec2 position = Vec2(cosf(angle) * g.size * 0.75f, sinf(angle) * g.size * 0.75f);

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

        renderer.Write(format_unit(v, g.unit), position,
                       0.1f * g.size,
                       font, {0.1f, 0.1f, 0.1f, 1},
                       anchor
                    );
        angle -= angleStep;
        v += valueStep;
    }
}

void DrawPipe(Renderer& renderer, float diameter, float bendRadius, Vec2 startPos, float startAngle, Vec2 endPos, float endAngle, std::vector<Vec2> bends)
{

    const float radius = diameter / 2;

    bends.push_back(endPos + Polar(endAngle, diameter));
    bends.push_back(endPos);
    bends.insert(bends.begin(), startPos + Polar(startAngle, diameter));

    Vec2 pos = startPos;
    float angle = startAngle;

    std::vector<Vec2> points;

    points.push_back(startPos);

    for(Vec2 bend : bends)
    {
        float nextAngle = VDir(bend - pos);
        Vec2 perpVec = Vec2(-sinf(nextAngle), cosf(nextAngle));
        //renderer.DrawLine(pos, bend, 0.015f, {1,0,0,1});
        //renderer.DrawLine(pos + perpVec * radius, bend + perpVec * radius, 0.015f, {0,0,1,1});

        float delAngle = nextAngle - (angle + PI);
        float bisect = delAngle/2;

        float distSide = bendRadius / tanf(std::abs(bisect));
        float distCenter = bendRadius / sinf(std::abs(bisect));

        bisect += angle + PI;
        //renderer.DrawVector(pos, Polar(bisect, 0.15f), 0.015f, {0,1,0,1});

        if(delAngle+PI<=0)
        {
            distSide *= -1;
            distCenter *= -1;
        }

        Vec2 bendCenter = pos + Polar(bisect, distCenter);

        //renderer.DrawLineArc(32, 0.025f, 0, 2 * PI, {bendCenter, {bendRadius, bendRadius}, 0}, {1,1,1,1});

        Vec2 end = pos - Polar(angle, distSide);
        Vec2 nextStart = pos + Polar(nextAngle, distSide);

        //renderer.DrawCircle(16, {end, {0.015f, 0.015f}, 0}, {1,1,0,1});
        //renderer.DrawCircle(16, {nextStart, {0.015f, 0.015f}, 0}, {1,1,0,1});

        points.push_back(end);
        points.push_back(bendCenter);
        points.push_back(nextStart);

        pos = bend;
        angle = nextAngle;
    }

    float outsideRadius = bendRadius + radius;
    Vec2 last;

    for(int i = 0; i + 2 < points.size(); i += 3)
    {
        renderer.DrawLine(points[i], points[i+1], diameter, {0.5f,0.5f,0.5f,1});

        float s = VDir(points[i+1] - points[i+2]);
        last = points[i+3];
        float e = VDir(last - points[i+2]);

        if(std::abs(e-s)>PI)
        {
            e += 2 * PI;
        }
        
        renderer.DrawLineArc(16, diameter / outsideRadius, s, e, {points[i+2], {outsideRadius, outsideRadius}, 0}, {0.5f,0.5f,0.5f,1});
    }

    renderer.DrawLine(last, endPos, diameter, {0.5f,0.5f,0.5f,1});

    renderer.DrawLine(startPos, startPos + Polar(startAngle, diameter * 0.5f), diameter * 1.25f, {0.2f,0.2f,0.2f,1});
    renderer.DrawLine(endPos, endPos + Polar(endAngle, diameter * 0.5f), diameter * 1.25f, {0.2f,0.2f,0.2f,1});
}

void DrawValve(Renderer& renderer, float diameter, Vec2 pos, float angle, float value)
{
    const float radius = diameter / 2.0f;
    renderer.DrawRect({pos, {diameter * 2.5f, diameter * 1.25f}, angle}, {0.2f, 0.2f, 0.2f, 1});
    renderer.DrawRect({pos, {diameter * 2.0f, diameter * 1.25f}, angle}, {0.5f, 0.5f, 0.5f, 1});
    renderer.DrawCircle(32, {pos, {diameter, diameter}, 0}, {0.5f,0.5f,0.5f,1});

    renderer.DrawCircle(12, {pos, {radius * 0.2f, radius * 0.2f}, 0}, {0.8f, 0.8f, 0.8f, 1});

    renderer.DrawLine(pos + Polar(angle, radius * 0.6f), pos + Polar(angle, radius * 1.4f), radius * 0.5f, {0.25f, 1, 0.25f, 0.5f});
    renderer.DrawLine(pos - Polar(angle, radius * 0.6f), pos - Polar(angle, radius * 1.4f), radius * 0.5f, {0.25f, 1, 0.25f, 0.5f});

    angle += PI / 2.0;

    renderer.DrawLine(pos + Polar(angle, radius * 0.6f), pos + Polar(angle, radius * 1.4f), radius * 0.5f, {1, 0.25f, 0.25f, 0.5f});
    renderer.DrawLine(pos - Polar(angle, radius * 0.6f), pos - Polar(angle, radius * 1.4f), radius * 0.5f, {1, 0.25f, 0.25f, 0.5f});

    float valveAngle = angle + (value * PI / 2.0);

    renderer.DrawLine(pos + Polar(valveAngle, radius * 0.5f), pos + Polar(valveAngle, radius * 1.5f), radius * 0.2f, {0.8f, 0.8f, 0.8f, 1});
    renderer.DrawLine(pos - Polar(valveAngle, radius * 0.5f), pos - Polar(valveAngle, radius * 1.5f), radius * 0.2f, {0.8f, 0.8f, 0.8f, 1});
}

Vec2 Lerp(Vec2 a, Vec2 b, float t)
{
    return a * t + b * (1.0 - t);
}

Vec2 Bezier(std::vector<Vec2> points, float t)
{
    std::vector<Vec2> P;
    std::size_t d = points.size() - 1;

    for(int r = 1; r <= d; ++r)
    {
        for(int i = 0; i <= d - r; ++i)
        {
            P.push_back(Lerp(points[i], points[i+1], t));
        }
        points = P;
        P.resize(0);
    }

    return points[0];
}

void DrawBezier(Renderer& renderer, float thickness, int segments, std::vector<Vec2> points, const Color& color)
{

    Vec2 last = Bezier(points, 0);

    for(int i = 1; i <= segments; ++i)
    {
        float t = (float)i / (float)segments;

        Vec2 newP = Bezier(points, t);

        renderer.DrawLine(last, newP, thickness, color);

        last = newP;
    }
}

void DrawSpline(Renderer& renderer, float thickness, float tau, int segments, std::vector<Vec2> points, const Color& color)
{
    std::vector<Vec2> P;
    P.push_back(points[0]);
    P.insert(P.end(), points.begin(), points.end());
    P.push_back(points[points.size() - 1]);

    for(int i = 1; i + 2 < P.size(); ++i)
    {
        Vec2 C1 = P[i] + ( P[i+1] - P[i-1] ) / (6.0 * tau);
        Vec2 C2 = P[i+1] - ( P[i+2] - P[i] ) / (6.0 * tau);

        DrawBezier(renderer, thickness, segments, {P[i], C1, C2, P[i+1]}, color);
    }
}