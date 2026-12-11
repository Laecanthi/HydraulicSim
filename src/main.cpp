#include <GLFW/glfw3.h>
#include <LGDL/LGDL.h>

#include <algorithm>
#include <iostream>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <format>
#include <random>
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
#include "../include/ui.h"

#include <LGDL/Shader.h>
#include <algorithm>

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

    Texture robotoTexture = LGDL::LoadTexture("fonts/Roboto/Roboto.png");
    Font roboto = LGDL::CreateFont("fonts/Roboto/Roboto.json", robotoTexture);

    Texture latinMMTex = LGDL::LoadTexture("fonts/LatinModernMath/LatinModernMath.png");
    Font latinMM = LGDL::CreateFont("fonts/LatinModernMath/LatinModernMath.json", latinMMTex);

    renderer.renderTargets[ID{5}].instanceBatch.texture = latinMMTex;
    renderer.renderTargets[ID{15}].instanceBatch.texture = robotoTexture;

    renderer.shaderPrograms.emplace(4, CreateShaderProgram(
            "shaders/PrimitiveInstanceWorld.vert",
            "shaders/external/Particle.frag",
            {"uView"}
    ));

    renderer.shaderPrograms.emplace(5, CreateShaderProgram(
            "shaders/PrimitiveScreen.vert",
            "shaders/ExampleBlur.frag",
            {"uScreen", "uTexture0", "uDir"},
            {0, 0, Vec2(0, 1)}
    ));

    renderer.SetUniformValue(ID{5}, "uDir", Vec2{1, 0});

    FrameBuffer frameBuffer = renderer.CreateFrameBuffer(screen);
    renderer.AddRenderTarget(ID{1}, ID{4}, frameBuffer);
    renderer.AddRenderTarget(ID{2}, ID{0}, frameBuffer);
    renderer.AddRenderTarget(ID{3}, ID{5});
    renderer.renderTargets[ID{3}].instanceBatch.texture = frameBuffer.texture;

    //renderer.SortRenderTargets();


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

    std::random_device rd;

    std::mt19937 gen(rd());

    std::uniform_real_distribution<> distrib(0.0, 1.0);

    std::vector<Vec2> particlePos;
    std::vector<Vec2> particleVel;
    std::vector<float> particleSize;
    std::vector<float> particleOpacity;

    std::vector<Button> buttons;
    int selectedButton;

    buttons.push_back(
    {
        {100, 100},
        {200, 100},
        {0.7,0.7,0.7,1},

        "Test Button",
        16,
        {0,0,0,1},
        []() {
            std::printf("Button 1!\n");
        }
    });

    buttons.push_back(
    {
        {150, 100},
        {100, 50},
        {1,0.7,0.7,1},

        "Button 2",
        8,
        {0,0,0,1},
        []() {
            std::printf("Button 2!\n");
        }
    });

    buttons.push_back(
    {
        {300, 100},
        {200, 50},
        {0.7,0.7,0.7,1},

        "Button 3",
        8,
        {0,0,0,1},
        []() {
            std::printf("Button 3!\n");
        }
    });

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

        int lastWidth = width;
        int lastHeight = height;

        glfwGetFramebufferSize(window, &width, &height);
        camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);
        screen.dimensions = {static_cast<float>(width), static_cast<float>(height)};

        if(lastWidth != width || lastHeight != height)
        {
            LGDL::SetViewport(width, height);
            renderer.UpdateFrameBuffer(frameBuffer, screen);
        }

        UpdateCameraInput(deltaTime, camera, window, screen);

        double mouseX = 0.0;
        double mouseY = 0.0;
        glfwGetCursorPos(window, &mouseX, &mouseY);
        Vec2 mousePos = {static_cast<float>(mouseX), static_cast<float>(screen.dimensions.y - mouseY)};

        renderer.BeginFrame(camera, screen);

        DrawSimulationScene(renderer, latinMM, state, data);

        renderer.SetState(ID{0}, ID{0});

        //DrawSpline(renderer, 0.015f, 0.5f, 15, {{-0.95,1},{-1,1},{-1.05,1},{-3.95,2},{-4,2},{-4.05,2}}, {1,1,1,1});

        // normal stuff

        renderer.SetState(ID{1}, ID{0});

        particlePos.push_back({-1,1});
        if(distrib(gen) < 0.3)
        {
            /*if(distrib(gen) < 0.4)
            {
                float flip = 1;
                if(distrib(gen) < 0.5)
                {
                    flip = -1;
                }
                particleVel.push_back(Polar((distrib(gen) * 0.5f - PI/2.0)*flip, distrib(gen) * 1.0f + 0.5f));
            }else{
                particleVel.push_back(Polar(distrib(gen) * 0.3f - 0.15f, distrib(gen) * 1.5f + 1.0f));
            }*/

            particleVel.push_back(Polar(distrib(gen) * 0.2f - 0.1f, distrib(gen) * 0.75f + 2.0f));
            particleOpacity.push_back(distrib(gen) * 0.1f + 0.3f);
            particleSize.push_back(distrib(gen) * 0.1f + 0.2f);
            
        }else{
            particleVel.push_back(Polar(distrib(gen) * 0.1f - 0.05f, distrib(gen) * 1.5f + 2.0f));
            particleOpacity.push_back(distrib(gen) * 0.2f + 0.4f);
            particleSize.push_back(distrib(gen) * 0.1f + 0.4f);
        }

        for(int i = 0; i < particlePos.size(); ++i)
        {
            particlePos[i] += particleVel[i] * 1.5f * deltaTime;
            particleVel[i] = particleVel[i] * (1.0f - (0.25f * deltaTime));
            particleVel[i] += Vec2(0, 1) * deltaTime;
            particleVel[i] += Vec2(cos(particlePos[i].x * 11.0), sin(particlePos[i].x * 17.0 + 1.0)) *
                              Vec2(sin(particlePos[i].y * 17.0), cos(particlePos[i].y * 11.0 + 1.0)) *
                              0.5 * deltaTime;
            particleSize[i] *= 1.0f + (0.35f * deltaTime);
            particleSize[i] += 0.1f * deltaTime;
            particleOpacity[i] *= 1.0f - (0.75f * deltaTime);
            particleOpacity[i] -= 0.1f * deltaTime;
            if(particleOpacity[i] <= 0)
            {
                particlePos.erase(particlePos.begin() + i);
                particleVel.erase(particleVel.begin() + i);
                particleOpacity.erase(particleOpacity.begin() + i);
                particleSize.erase(particleSize.begin() + i);
                --i;
                continue;
            }
            renderer.AddInstance({particlePos[i] - Vec2(particleSize[i] / 2.0f, particleSize[i] / 2.0f), {particleSize[i], particleSize[i]}, 0}, {1,1,1,particleOpacity[i] * 0.25f});
        }

        if(particlePos.size() > 2000)
        {
            particlePos.erase(particlePos.begin());
            particleVel.erase(particleVel.begin());
            particleOpacity.erase(particleOpacity.begin());
            particleSize.erase(particleSize.begin());
        }

        renderer.SetState(ID{2}, ID{0});
        renderer.DrawRect({{-1,-1}, {1,1}, 0}, {0.5, 0.5, 0.5, 1});


        renderer.SetState(ID{3}, ID{0});
        renderer.AddInstance({{-1, -1}, {2, 2}, 0}, {1,1,1,1});

        renderer.SetState(ID{10}, ID{0});

        selectedButton = -1;

        for(int i = buttons.size() - 1; i >= 0; --i)
        {
            if(mousePos.x > buttons[i].pos.x && mousePos.y > buttons[i].pos.y &&
                mousePos.x < buttons[i].pos.x + buttons[i].size.x && mousePos.y < buttons[i].pos.y + buttons[i].size.y)
            {
                selectedButton = i;
                break;
            }
        }
       
        RenderButtons(renderer, roboto, buttons, selectedButton);

        renderer.SetState(ID{15}, ID{0});

        std::snprintf(fpsText, sizeof(fpsText), "%.1f", 1.0 / deltaTime);
        renderer.Write(fpsText, {0, 0}, 16, roboto, {1.0f, 1.0f, 1.0f, 1.0f});

        renderer.Write(std::format("{:.2f}, {:.2f}", mousePos.x, mousePos.y), mousePos, 16, roboto, {1,1,1,1}, 11);

        if(printTimer >= printFreq)
        {
            //std::printf("Particle count: %i\n", particleSize.size());

            //log << simTime << ","
            //    << state.first[0] << "\n";
            
            printTimer = 0;
        }

        renderer.SetState(ID{0}, ID{-5});

        // background stuff

        renderer.Flush();

        glfwSwapBuffers(window);
    }

    AddReportEntry(report, "End Time", simTime);
    //AddReportEntry(report, "RK4", state.first[0]);

    report.close();
    PromoteTMP(rTitle);

    // CLEAN UP LGDL HERE


    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
