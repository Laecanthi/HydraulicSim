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
    float radius = (w + t) / 2;
    r.DrawCircle(8, {start, {radius,radius}, 0}, c);
    r.DrawCircle(8, {end, {radius,radius}, 0}, c);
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

    std::vector<double> k = {1, 2, 25};
    std::vector<double> l = {1, 1, 0.5};
    std::vector<double> m = {1, 2, 1};

    double ksize = k.size();

    l.resize(ksize, 1.0);
    m.resize(ksize, 1.0);

    double keq = k[0];
    for(int i = 1; i < k.size(); ++i)
    {
        keq *= k[i];
    }
    keq /= sumOfKProducts(k, k.size());

    SecondOrder sys{[&](double, std::vector<double> y, std::vector<double> yp) {

        std::vector<double> a(y.size());
        for(int i = 0; i < y.size(); ++i)
        {
            a[i] = -keq * (y[i] - l[i]);
            a[i] -= yp[i] * 0.05;
            a[i] /= m[i];
        }
        return a;

    }};

    State state{{1.5,0.5, 0.1}, {0.0, 0.0, -1.0}};

    double time = 0;
    double simTime = 0;
    double h = 0.01;

    double deltaTime = 0;
    double lastFrame = glfwGetTime();
    char fpsText[32] = {0};

    double printFreq = 0.05;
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
            //stepWithIndependentEvents(Euler{}, sys, stateEuler, simTime, h, independentEvents);
            stepWithIndependentEvents(RK4{}, sys, state, simTime, h, independentEvents);
            //simTime += h;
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

        renderer.SetState(0, 0);

        Vec2 prevPos = {0,0};

        for(int i = 0; i < ksize; ++i)
        {
            Vec2 pos = prevPos + Vec2(static_cast<float>(state.first[i]), 0);
            Spring(renderer, prevPos, pos, 5, 0.025f, 0.01f, {1, 1, 1, 1});
            renderer.DrawCircle(16, {pos, {0.05, 0.05}, 0}, {0, 0, 1.0f, 1.0f});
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
            log << simTime << ","
                << state.first[0] << "\n";
            
            printTimer = 0;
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
