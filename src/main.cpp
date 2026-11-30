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
#include "../include/math.h"
#include "../include/physics.h"
#include "../include/rendering.h"
#include "../include/input.h"
#include "../include/simulation.h"
#include "../include/simulation_setup.h"
#include "../include/simulation_rendering.h"

using namespace LGDL;

std::ofstream report;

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

    glfwWindowHint(GLFW_SAMPLES, 4);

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
    camera.position = {1.0f, 0.5f};
    camera.zoom = 0.5f;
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

    SimulationData data;
    SimulationSystem sys;
    State state;

    InitializeSimulationSystem(sys, state, data, independentEvents, dependentEvents, conditionEvents);

    double time = 0;
    double simTime = 0;
    double h = 0.01;

    double deltaTime = 0;
    double lastFrame = glfwGetTime();
    char fpsText[32] = {0};

    double printFreq = 0.5;
    double printTimer = 0;

    // events

    AddReportEntry(report, "h", h);

    while (!glfwWindowShouldClose(window))
    {
        double currentFrame = glfwGetTime();
        deltaTime = currentFrame - lastFrame;
        lastFrame = currentFrame;

        //deltaTime *= 0.05;

        if(deltaTime > 0.035) // ~28 fps
        {
            deltaTime = 0.035;
        }

        time += deltaTime;
        printTimer += deltaTime;

        int steps = 0;
        while(simTime < time && steps < 16)
        {
            stepWithEvents(BackwardsEuler{}, sys, data, state, simTime, h, independentEvents, dependentEvents, conditionEvents);
            steps++;
        }
        if(steps >= 16 - 1)
        {
            time = simTime;
        }

        glfwPollEvents();

        glfwGetFramebufferSize(window, &width, &height);
        camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);
        screen.dimensions = {static_cast<float>(width), static_cast<float>(height)};
        LGDL::SetViewport(width, height);

        UpdateCameraInput(deltaTime, camera, window, screen);

        renderer.BeginFrame(camera, screen);

        DrawSimulationScene(renderer, roboto, state, data);

        renderer.SetState(0, 0);

        // normal stuff

        renderer.SetState(5, 0);
       
        // none

        renderer.SetState(15, 0);

        std::snprintf(fpsText, sizeof(fpsText), "%.1f", 1.0 / deltaTime);
        renderer.Write(fpsText, {0, 0}, 16, roboto, {1.0f, 1.0f, 1.0f, 1.0f});

        if(printTimer >= printFreq)
        {

            //log << simTime << ","
            //    << state.first[0] << "\n";
            
            printTimer = 0;
        }

        renderer.SetState(0, -5);

        // background stuff

        renderer.Flush();

        glfwSwapBuffers(window);
    }

    AddReportEntry(report, "End Time", simTime);
    //AddReportEntry(report, "RK4", state.first[0]);

    report.close();
    PromoteTMP(rTitle);


    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
