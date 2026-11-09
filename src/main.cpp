#include <GLFW/glfw3.h>
#include <LGDL/LGDL.h>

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
    camera.position = {0.0f, 0.0f};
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
    InitializeLog(lTitle, log, {"time", "euler", "exact", "rk4"});

    std::string rTitle = lTitle + "-comp";
    int rCopy = CreateReport(rTitle, report, true);

    if(rCopy != -1) rTitle += " (" + std::to_string(rCopy) + ")";

    // spring: y'' = -k*y, with k = 1. Exact solution from (1, 0) is cos(t).
    double k = 1.0;
    SecondOrder sys{[&](double, double y, double) { return -k * y; }};

    State stateEuler{1.0, 0.0};
    State stateRK4{1.0, 0.0};

    double time = 0;
    double simTime = 0;
    double h = 0.01;

    double deltaTime = 0;
    double lastFrame = 0;
    char fpsText[32] = {0};

    double printFreq = 1;
    double printTimer = 0;

    // events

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
            stepWithIndependentEvents(RK4{}, sys, stateRK4, simTime, h, independentEvents);
            //simTime += h;
            steps++;

            log << simTime << ","
                << stateEuler.first << ","
                << cos(simTime) << ","
                << stateRK4.first << "\n";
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

        renderer.BeginFrame(camera, screen);

        renderer.SetState(0, 0);

        renderer.DrawCircle(16, {{static_cast<float>(stateEuler.first), 0.5}, {0.05, 0.05}, 0}, {1.0f, 0, 0, 1.0f});
        renderer.DrawCircle(16, {{static_cast<float>(cos(simTime)), 0}, {0.05, 0.05}, 0}, {0, 1.0f, 0, 1.0f});
        renderer.DrawCircle(16, {{static_cast<float>(stateRK4.first), -0.5}, {0.05, 0.05}, 0}, {0, 0, 1.0f, 1.0f});

        renderer.DrawVector({static_cast<float>(stateEuler.first), 0.5}, {static_cast<float>(stateEuler.second), 0}, 0.015f, {1, 1, 1, 1});
        renderer.DrawVector({static_cast<float>(cos(simTime)), 0}, {static_cast<float>(-sin(simTime)), 0}, 0.015f, {1, 1, 1, 1});
        renderer.DrawVector({static_cast<float>(stateRK4.first), -0.5}, {static_cast<float>(stateRK4.second), 0}, 0.015f, {1, 1, 1, 1});

        renderer.SetState(5, 0);
        renderer.Write("Euler", {static_cast<float>(stateEuler.first) + 0.05f, 0.55f}, 0.075f, roboto, {1.0f, 1.0f, 1.0f, 1.0f});
        renderer.Write("Solved", {static_cast<float>(cos(simTime)) + 0.05f, 0.05f}, 0.075f, roboto, {1.0f, 1.0f, 1.0f, 1.0f});
        renderer.Write("RK4", {static_cast<float>(stateRK4.first) + 0.05f, -0.45f}, 0.075f, roboto, {1.0f, 1.0f, 1.0f, 1.0f});

        renderer.SetState(15, 0);
        std::snprintf(fpsText, sizeof(fpsText), "%.1f", 1.0 / deltaTime);
        renderer.Write(fpsText, {0, 0}, 16, roboto, {1.0f, 1.0f, 1.0f, 1.0f});

        if(printTimer >= printFreq)
        {
            std::printf("RK4 Acc: %.6f \n", stateRK4.first / cos(simTime) * 100);
            printTimer = 0;
        }

        renderer.Flush();

        glfwSwapBuffers(window);
    }

    AddReportEntry(report, "End Time", simTime);
    AddReportEntry(report, "Euler", stateEuler.first);
    AddReportEntry(report, "Real", cos(simTime));
    AddReportEntry(report, "RK4", stateRK4.first);
    AddReportEntry(report, "Error", pow(cos(simTime) - stateRK4.first, 2));

    report.close();
    PromoteTMP(rTitle);


    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
