#include <GLFW/glfw3.h>
#include <LGDL/LGDL.h>

#include <algorithm>
#include <iostream>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <format>
#include "../include/integrators.h"
#include "../include/data.h"
#include "../include/events.h"
#include "../include/zero.h"

using namespace LGDL;

std::ofstream report;

namespace {
    double g_scrollDeltaY = 0.0;
    bool g_isPanning = false;
    double g_lastMouseX = 0.0;
    double g_lastMouseY = 0.0;

    void CameraScrollCallback(GLFWwindow*, double, double yOffset)
    {
        g_scrollDeltaY += yOffset;
    }

    void UpdateCameraInput(double dt, Camera& camera, GLFWwindow* window, const Screen& screen)
    {
        // Mouse wheel zoom.
        if (g_scrollDeltaY != 0.0)
        {
            const float zoomFactor = std::pow(1.12f, static_cast<float>(g_scrollDeltaY));
            camera.zoom *= zoomFactor;
            camera.zoom = std::clamp(camera.zoom, 0.15f, 24.0f);
            g_scrollDeltaY = 0.0;
        }

        // Keyboard pan.
        Vec2 keyboardPan = {0.0f, 0.0f};
        if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS)
            keyboardPan.y += 1.0f;
        if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS)
            keyboardPan.y -= 1.0f;
        if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS)
            keyboardPan.x += 1.0f;
        if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS)
            keyboardPan.x -= 1.0f;

        if (keyboardPan.x != 0.0f || keyboardPan.y != 0.0f)
        {
            const float speed = 0.75f / std::max(camera.zoom, 0.05f);
            camera.position += keyboardPan * speed * dt;
        }

        // Mouse drag pan.
        double mouseX = 0.0;
        double mouseY = 0.0;
        glfwGetCursorPos(window, &mouseX, &mouseY);

        if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS)
        {
            if (!g_isPanning)
            {
                g_lastMouseX = mouseX;
                g_lastMouseY = mouseY;
                g_isPanning = true;
            }
            else
            {
                const float deltaX = static_cast<float>(mouseX - g_lastMouseX);
                const float deltaY = static_cast<float>(mouseY - g_lastMouseY);
                const float panScaleX = 1.0f / std::max(camera.zoom / camera.aspectRatio, 0.05f);
                const float panScaleY = 1.0f / std::max(camera.zoom, 0.05f);

                camera.position.x -= deltaX * panScaleX / screen.dimensions.x * 2;
                camera.position.y += deltaY * panScaleY / screen.dimensions.y * 2;

                g_lastMouseX = mouseX;
                g_lastMouseY = mouseY;
            }
        }
        else
        {
            g_isPanning = false;
        }

        // Keep camera within a sane view range.
        camera.position.x = std::clamp(camera.position.x, -50.0f, 50.0f);
        camera.position.y = std::clamp(camera.position.y, -50.0f, 50.0f);
    }
}

template <class Integrator, FirstOrderSystem F>
void run(const Integrator& integ, F& system, State s, double t, double tEnd, double h) {
    while (t < tEnd) {
        s = integ.step(system, t, s, h);
        t += h;
    }
    std::printf("t=%.3f  y=%.6f  y'=%.6f\n", t, s.first, s.second);
}

template <class Integrator, FirstOrderSystem F>
void step(const Integrator& integ, F& system, State& s, double t, double h) {
    s = integ.step(system, t, s, h);
}

template <class Integrator, FirstOrderSystem F>
void stepDepEvent(const Integrator& integ, F& system, State& s, double& t, double h, DepEvent& depEvent) {
    const double startValue = depEvent.condition(s);
    State newS = integ.step(system, t, s, h);
    const double endValue = depEvent.condition(newS);

    const auto crossedZero = [&](Direction dir) {
        switch (dir)
        {
            case Direction::Positive:
                return startValue <= 0.0 && endValue >= 0.0;
            case Direction::Negative:
                return startValue >= 0.0 && endValue <= 0.0;
            case Direction::Both:
                return (startValue == 0.0) || (endValue == 0.0) ||
                       (startValue < 0.0 && endValue > 0.0) ||
                       (startValue > 0.0 && endValue < 0.0);
            default:
                return false;
        }
    };

    if (crossedZero(depEvent.direction))
    {
        Direction actualDirection = depEvent.direction;
        if (depEvent.direction == Direction::Both)
        {
            if (startValue == 0.0) {
                actualDirection = Direction::Positive;
            }
            else if (endValue == 0.0) {
                actualDirection = Direction::Negative;
            }
            else if (startValue < 0.0 && endValue > 0.0) {
                actualDirection = Direction::Positive;
            }
            else {
                actualDirection = Direction::Negative;
            }
        }

        const double newH = FindZero(0.0, h, actualDirection,
            depEvent.condition,
            [&](double x) { return integ.step(system, t, s, x); }
        );

        newS = integ.step(system, t, s, newH);
        depEvent.effect(newS);
        newS = integ.step(system, t + newH, newS, h - newH);
        depEvent.sign = depEvent.condition(newS) >= 0.0;
    }
    else
    {
        depEvent.sign = endValue >= 0.0;
    }

    s = newS;
    t += h;
}

template <class Integrator, FirstOrderSystem F>
void stepWithDependentEvents(
    const Integrator& integ,
    F& system,
    State& s,
    double& t,
    double h,
    std::vector<DepEvent>& events)
{
    for (auto& event : events)
    {
        event.triggersThisStep = 0;
    }

    double remaining = h;
    while (remaining > 0.0 && !events.empty()) {
        std::size_t earliestIndex = events.size();
        double earliestTime = remaining;

        for (std::size_t i = 0; i < events.size(); ++i)
        {
            auto& evt = events[i];
            if (evt.triggersThisStep >= evt.maxTriggersPerStep)
            {
                continue;
            }

            const double startValue = evt.condition(s);
            const State endState = integ.step(system, t, s, remaining);
            const double endValue = evt.condition(endState);

            if (startValue == 0.0 || endValue == 0.0 ||
                (startValue < 0.0 && endValue > 0.0) ||
                (startValue > 0.0 && endValue < 0.0) ||
                (evt.direction == Direction::Positive && startValue <= 0.0 && endValue >= 0.0) ||
                (evt.direction == Direction::Negative && startValue >= 0.0 && endValue <= 0.0))
            {
                Direction actualDirection = evt.direction;
                if (evt.direction == Direction::Both)
                {
                    if (startValue == 0.0) {
                        actualDirection = Direction::Positive;
                    }
                    else if (endValue == 0.0) {
                        actualDirection = Direction::Negative;
                    }
                    else if (startValue < 0.0 && endValue > 0.0) {
                        actualDirection = Direction::Positive;
                    }
                    else {
                        actualDirection = Direction::Negative;
                    }
                }

                const double eventTime = FindZero(0.0, remaining, actualDirection,
                    evt.condition,
                    [&](double x) { return integ.step(system, t, s, x); }
                );

                if (eventTime < earliestTime)
                {
                    earliestTime = eventTime;
                    earliestIndex = i;
                }
            }
        }

        if (earliestIndex == events.size())
        {
            s = integ.step(system, t, s, remaining);
            t += remaining;
            break;
        }

        if (earliestTime > 0.0) {
            s = integ.step(system, t, s, earliestTime);
            t += earliestTime;
            remaining -= earliestTime;
        }

        auto& event = events[earliestIndex];
        ++event.triggersThisStep;
        event.effect(s);
        if (event.destroyAfter) {
            events.erase(events.begin() + static_cast<std::ptrdiff_t>(earliestIndex));
        }
    }

    if (remaining > 0.0) {
        s = integ.step(system, t, s, remaining);
        t += remaining;
    }
}

template <class Integrator, class System>
void stepWithIndependentEvents(
    const Integrator& integ,
    System& system,
    State& s,
    double& t,
    double h,
    std::vector<IndEvent>& events)
{
    double start = t;
    double remaining = h;

    while (!events.empty()) {
        const auto& next = events.front();
        const double eventTime = next.value;

        if (eventTime >= t + remaining) {
            break; // no event in the remaining interval
        }

        const double beforeEvent = eventTime - t;
        if (beforeEvent > 0.0) {
            s = integ.step(system, t, s, beforeEvent);
        }

        AddReportEntry(report, next.title, eventTime);
        next.effect(s);      // apply the event
        events.erase(events.begin()); // remove processed event
        t = eventTime;
        remaining -= beforeEvent;
    }

    if (remaining > 0.0) {
        s = integ.step(system, t, s, remaining);
        t += remaining;
    }
}

template <class Integrator, FirstOrderSystem F>
void stepWithEvents(
    const Integrator& integ,
    F& system,
    State& s,
    double& t,
    double h,
    std::vector<IndEvent>& independent,
    std::vector<DepEvent>& dependent,
    std::vector<ConditionEvent>& conditions)
{
    for (auto& event : dependent)
    {
        event.triggersThisStep = 0;
    }
    for (auto& event : conditions)
    {
        event.triggersThisStep = 0;
    }

    double remaining = h;
    while (remaining > 0.0)
    {
        double nextIndependent = remaining;
        if (!independent.empty())
        {
            const double target = independent.front().value;
            if (target > t && target < t + remaining)
            {
                nextIndependent = target - t;
            }
            else
            {
                nextIndependent = remaining;
            }
        }

        double nextDependent = remaining;
        std::size_t dependentIndex = dependent.size();
        for (std::size_t i = 0; i < dependent.size(); ++i)
        {
            auto& evt = dependent[i];
            if (evt.triggersThisStep >= evt.maxTriggersPerStep)
            {
                continue;
            }

            const double startValue = evt.condition(s);
            const State endState = integ.step(system, t, s, remaining);
            const double endValue = evt.condition(endState);

            if (startValue == 0.0 || endValue == 0.0 ||
                (startValue < 0.0 && endValue > 0.0) ||
                (startValue > 0.0 && endValue < 0.0) ||
                (evt.direction == Direction::Positive && startValue <= 0.0 && endValue >= 0.0) ||
                (evt.direction == Direction::Negative && startValue >= 0.0 && endValue <= 0.0))
            {
                Direction actualDirection = evt.direction;
                if (evt.direction == Direction::Both)
                {
                    if (startValue == 0.0) {
                        actualDirection = Direction::Positive;
                    }
                    else if (endValue == 0.0) {
                        actualDirection = Direction::Negative;
                    }
                    else if (startValue < 0.0 && endValue > 0.0) {
                        actualDirection = Direction::Positive;
                    }
                    else {
                        actualDirection = Direction::Negative;
                    }
                }

                const double eventTime = FindZero(0.0, remaining, actualDirection,
                    evt.condition,
                    [&](double x) { return integ.step(system, t, s, x); }
                );

                if (eventTime < nextDependent)
                {
                    nextDependent = eventTime;
                    dependentIndex = i;
                }
            }
        }

        double nextCondition = remaining;
        std::size_t conditionIndex = conditions.size();
        for (std::size_t i = 0; i < conditions.size(); ++i)
        {
            auto& evt = conditions[i];
            if (evt.triggersThisStep >= evt.maxTriggersPerStep)
            {
                continue;
            }

            const double startValue = evt.condition(s);
            if (startValue < 0.0)
            {
                nextCondition = 0.0;
                conditionIndex = i;
                break;
            }

            const State endState = integ.step(system, t, s, remaining);
            const double endValue = evt.condition(endState);
            if (endValue < 0.0)
            {
                const double eventTime = FindZero(0.0, remaining, Direction::Negative,
                    evt.condition,
                    [&](double x) { return integ.step(system, t, s, x); }
                );
                if (eventTime < nextCondition)
                {
                    nextCondition = eventTime;
                    conditionIndex = i;
                }
            }
        }

        const bool independentWins = nextIndependent <= nextDependent && nextIndependent <= nextCondition;
        const bool dependentWins = !independentWins && nextDependent <= nextCondition;

        if (independentWins)
        {
            if (nextIndependent > 0.0)
            {
                s = integ.step(system, t, s, nextIndependent);
                t += nextIndependent;
                remaining -= nextIndependent;
            }

            if (!independent.empty() && independent.front().value == t)
            {
                auto next = independent.front();
                AddReportEntry(report, next.title, t);
                next.effect(s);
                independent.erase(independent.begin());
            }
            continue;
        }

        if (dependentWins && dependentIndex != dependent.size())
        {
            if (nextDependent > 0.0)
            {
                s = integ.step(system, t, s, nextDependent);
                t += nextDependent;
                remaining -= nextDependent;
            }

            auto& event = dependent[dependentIndex];
            ++event.triggersThisStep;
            event.effect(s);
            if(event.destroyAfter) dependent.erase(dependent.begin() + static_cast<std::ptrdiff_t>(dependentIndex));
            continue;
        }

        if (conditionIndex != conditions.size())
        {
            if (nextCondition > 0.0)
            {
                s = integ.step(system, t, s, nextCondition);
                t += nextCondition;
                remaining -= nextCondition;
            }

            auto& event = conditions[conditionIndex];
            ++event.triggersThisStep;
            event.effect(s);
            if(event.destroyAfter) conditions.erase(conditions.begin() + static_cast<std::ptrdiff_t>(conditionIndex));
            continue;
        }

        s = integ.step(system, t, s, remaining);
        t += remaining;
        break;
    }
}

template <class Integrator, FirstOrderSystem F>
State partialStep(const Integrator& integ, F& system, State& s, double t, double h) {
    return integ.step(system, t, s, h);
}

void Spring(Renderer& r, Vec2 start, Vec2 end, int segments, float w, float t, Color c)
{
    Vec2 diff = end - start;
    float dist = VMag(diff);
    Vec2 dir = diff / dist;
    float eLength = w * 2;
    if(dist / 4 < eLength) eLength = dist / 4;
    Vec2 SS = start + dir * eLength;
    Vec2 SE = end - dir * eLength;
    float SD = dist - eLength * 2;
    r.DrawLine(start, SS, t, c);
    r.DrawLine(end, SE, t, c);
    Vec2 perp = {-dir.y, dir.x};
    segments *= 2;
    float segment = SD / (segments + 1);
    r.DrawLine(SS, SS + dir * segment + perp * w, t, c);
    r.DrawLine(SE, SE - dir * segment - perp * w, t, c);
    float joint = t * 0.6f;
    for(int i = 1; i < segments; ++++i) // odd
    {
        r.DrawLine(SS + dir * segment * i + perp * w, SS + dir * segment * (i + 1) - perp * w, t, c);
        r.DrawCircle(6, {SS + dir * segment * i + perp * w, {joint,joint}, 0}, c);
    }
    for(int i = 2; i < segments; ++++i) // even
    {
        r.DrawLine(SS + dir * segment * i - perp * w, SS + dir * segment * (i + 1) + perp * w, t, c);
        r.DrawCircle(6, {SS + dir * segment * i - perp * w, {joint,joint}, 0}, c);
    }
    r.DrawCircle(6, {SS + dir * segment * segments - perp * w, {joint,joint}, 0}, c);
    r.DrawCircle(6, {SS, {joint,joint}, 0}, c);
    r.DrawCircle(6, {SE, {joint,joint}, 0}, c);
    float radius = t*2;
    r.DrawCircle(8, {start, {radius,radius}, 0}, c);
    r.DrawCircle(8, {end, {radius,radius}, 0}, c);
}

void Spring(Renderer& r, Vec2 start, Vec2 end, int segments, float w, float t, float l)
{
    float d = DistanceSquared(start, end);
    l *= l;
    float stress = min((d - l) * (d - l), 1);
    Color c = {1.0f, 1.0f - stress, 1.0f - stress, 1.0f};
    Spring(r, start, end, segments, w, t, c);
}

// Computes the sum of products of every combination of size K
double sumOfKProducts(const std::vector<double>& arr, int k) {
    int n = arr.size();
    if (k > n || k < 0) return 0;

    // dp[j] stores the sum of products of combinations of size j
    std::vector<double> dp(k + 1, 0);
    dp[0] = 1; // Base case: 1 way to choose 0 elements

    for (double x : arr) {
        // Traverse backwards to use the current element 'x' exactly once per combination
        for (int j = k; j >= 1; --j) {
            dp[j] += dp[j - 1] * x;
        }
    }

    return dp[k];
}

int main()
{
    if (!glfwInit())
    {
        std::cerr << "Failed to initialize GLFW." << std::endl;
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

    GLFWwindow* window = glfwCreateWindow(1280, 720, "HydraulicSim", nullptr, nullptr);
    if (!window)
    {
        std::cerr << "Failed to create GLFW window." << std::endl;
        glfwTerminate();
        return 1;
    }

    glfwSwapInterval(0);
    glfwSetScrollCallback(window, CameraScrollCallback);

    glfwMakeContextCurrent(window);

    if (!LGDL::Initialize((void*)glfwGetProcAddress))
    {
        std::cerr << "Failed to initialize LGDL." << std::endl;
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    LGDL::SetResourcePath("assets");

    Renderer renderer;
    renderer.Initialize();

    int width = 1280;
    int height = 720;
    glfwGetFramebufferSize(window, &width, &height);

    Camera camera{};
    camera.position = {1.0f, 0.0f};
    camera.zoom = 1.0f;
    camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);

    Screen screen{};
    screen.dimensions = {static_cast<float>(width), static_cast<float>(height)};

    LGDL::SetViewport(width, height);

    Texture robotoTexture = LGDL::LoadTexture("fonts/Roboto/Roboto Bitmap.png");
    Font roboto = LGDL::CreateFont("fonts/Roboto/Roboto Bitmap.json", robotoTexture);

    renderer.renderTargets[5].instanceBatch.texture = robotoTexture;
    renderer.renderTargets[15].instanceBatch.texture = robotoTexture;

    // exporting setup

    std::ofstream log;
    std::string lTitle = "Simulation";
    int lCopy = CreateLog(lTitle, log);
    if(lCopy != -1) lTitle += " (" + std::to_string(lCopy) + ")";
    InitializeLog(lTitle, log, {"time", "rk4"});

    std::string rTitle = lTitle + "-comp";
    int rCopy = CreateReport(rTitle, report, true);

    if(rCopy != -1) rTitle += " (" + std::to_string(rCopy) + ")";

    //std::vector<double> k = {5, 2, 1, 5};
    std::vector<double> k = {5};
    std::vector<double> l = {1, 2, 0.5, 1};
    std::vector<double> m = {1, 2, 0.5, 5};
    std::vector<float> radius;

    int ksize = k.size();

    l.resize(ksize, 1.0);
    m.resize(ksize, 1.0);
    radius.resize(ksize, 1.0);

    for(int i = 0; i < ksize; ++i)
    {
        radius[i] = 0.1 * sqrt(m[i]/PI);
    }

    SecondOrder sys{[&](double, std::vector<double> y, std::vector<double> yp) {

        std::vector<double> a(y.size());
        for(int i = 0; i < y.size() / 2; ++i) // go in pairs
        {
            Vec2 rel;
            if(i == 0)
            {
                rel = Vec2(y[2*i],y[2*i+1]);
            }else{
                rel = Vec2(y[2*i],y[2*i+1]) - Vec2(y[2*(i-1)],y[2*(i-1)+1]);
            }
            double dist = VMag(rel);
            Vec2 dir = Vec2(rel) / dist;
            dist -= l[i];
            double f = -k[i] * dist;
            Vec2 acc = {0,0};
            acc = dir * f;

            if(i != 0)
            {
                a[2*(i-1)] -= acc.x / m[i-1];
                a[2*(i-1)+1] -= acc.y / m[i-1];
            }

            acc.x -= yp[2*i] * 0.05;
            acc.y -= yp[2*i+1] * 0.05;
            acc = acc / m[i];

            a[2*i] += acc.x;
            a[2*i+1] += acc.y;
            a[2*i+1] -= 1;
        }
        return a;

    }};

    //State state{{1.5,0.5, 0.1,1.0, -0.5,-0.5, -1.0,0.0}, {0.0,0.0, -1.0,0.0, 0.0,0.0, 2.0,1.0}};

    State state{{1.5,0.5},{0,0}};

    double time = 0;
    double simTime = 0;
    double h = 0.01;

    double deltaTime = 0;
    double lastFrame = glfwGetTime();
    char fpsText[32] = {0};

    double printFreq = 0.15;
    double printTimer = 0;

    // events

    /*
    AddEvent({"Example Event", 5, [](State& s) {
                s.second += 1;
            }});

    AddEvent({"Example Event 2", 6, [](State& s) {
                s.second *= 0.15;
            }});

    AddEvent({"Example Event 3", 8, [](State& s) {
                s.first = 0;
            }});
    AddEvent({"Example Event 4", 8, [](State& s) {
                s.second -= 1;
            }});
    */

    ConditionEvent floorEvent = {
        "floor",
        [&](const State& s)
        {
            double val = s.first[1] + 1 - radius[0];
            return val;
        },
        [&](State& s)
        {
            s.first[1] = radius[0] - 1.0 + 1E-9;
            s.second[0] *= 0.9995;
            s.second[1] *= -0.65;

            if(s.second[1] < 1E-9)
            {
                s.first[1] = radius[0] - 1.0 + 1E-9;
                s.second[1] = 0;
            }
        }
    };
    AddConditionEvent(floorEvent);

    std::vector<std::vector<Vec2>> positions;

    AddReportEntry(report, "h", h);

    while (!glfwWindowShouldClose(window))
    {
        double currentFrame = glfwGetTime();
        deltaTime = currentFrame - lastFrame;
        lastFrame = currentFrame;

        if(deltaTime > 0.25) // ~4 fps
        {
            deltaTime = 0.25;
        }

        if(deltaTime > 0.035) // ~28 fps
        {
            std::printf("Lag spike: %.2f\n", time);
        }

        time += deltaTime;
        printTimer += deltaTime;

        int steps = 0;
        while(simTime < time && steps < 64)
        {
            stepWithEvents(RK4{}, sys, state, simTime, h, independentEvents, dependentEvents, conditionEvents);
            steps++;
        }
        if(steps >= 64)
        {
            time = simTime;
            std::printf("Max step count reached: %.2f\n", time);
        }

        glfwPollEvents();

        glfwGetFramebufferSize(window, &width, &height);
        camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);
        screen.dimensions = {static_cast<float>(width), static_cast<float>(height)};
        LGDL::SetViewport(width, height);

        UpdateCameraInput(deltaTime, camera, window, screen);

        renderer.BeginFrame(camera, screen);

        Vec2 prevPos = {0,0};

        renderer.SetState(0, 10);

        // ground: y = -1

        renderer.DrawRect({-100, -101}, {200, 100}, {0.5f, 0.5f, 0.5f, 1.0f});

        for(int i = 0; i < state.first.size() / 2; ++i)
        {
            Vec2 pos = Vec2(static_cast<float>(state.first[2*i]), static_cast<float>(state.first[2*i+1]));
            renderer.SetState(0, 5);
            Spring(renderer, prevPos, pos, 5*l[i], 0.025f*k[i], 0.01f, l[i]);
            renderer.SetState(0, 0);
            renderer.DrawCircle(16, {pos, {radius[i], radius[i]}, 0}, {0, 0, 1.0f, 1.0f});
            prevPos = pos;
            //renderer.DrawVector(pos, vel, 0.015f, {1, 1, 1, 1});
        }

        renderer.SetState(5, 0);
       
        // none

        renderer.SetState(15, 0);

        std::snprintf(fpsText, sizeof(fpsText), "%.1f", 1.0 / deltaTime);
        renderer.Write(fpsText, {0, 0}, 16, roboto, {1.0f, 1.0f, 1.0f, 1.0f});

        if(printTimer >= printFreq)
        {
            std::vector<Vec2> p;
            for(int i = 0; i < ksize; ++i)
            {
                p.push_back(Vec2(state.first[2*i], state.first[2*i+1]));
            }
            positions.push_back(p);

            log << simTime << ","
                << state.first[0] << "\n";
            
            printTimer = 0;
        }

        renderer.SetState(0, -5);

        for(int i = 1; i < positions.size(); ++i)
        {
            for(int j = 0; j < ksize; ++j)
            {
                renderer.DrawLine(positions.at(i-1).at(j), positions.at(i).at(j), 0.01f, {1,1,1,0.25});
            }
        }

        renderer.Flush();

        glfwSwapBuffers(window);
    }

    AddReportEntry(report, "End Time", simTime);
    AddReportEntry(report, "RK4", state.first[0]);

    report.close();
    PromoteTMP(rTitle);


    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
