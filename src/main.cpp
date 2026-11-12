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
#include "../include/simulation.h"

using namespace LGDL;

std::ofstream report;

struct DVec2
{
    double x;
    double y;

    DVec2(double a, double b)
    {
        x = a;
        y = b;
    }

    double mag()
    {
        return std::sqrt(x*x + y*y);
    }

    double sqrMag()
    {
        return x*x + y*y;
    }

    void Normal(double a, double b)
    {
        double m = mag();
        x = a / m;
        y = b / m;
    }

    void Normalize()
    {
        double m = mag();
        x /= m;
        y /= m;
    }
};

DVec2 operator+(const DVec2& a, const DVec2& b)
{
    DVec2 r = a;

    r.x += b.x;
    r.y += b.y;

    return r;
};

DVec2 operator-(const DVec2& a, const DVec2& b)
{
    DVec2 r = a;

    r.x -= b.x;
    r.y -= b.y;

    return r;
};

DVec2 operator*(const DVec2& v, double s)
{
    DVec2 r = v;

    r.x *= s;
    r.y *= s;

    return r;
};

DVec2& operator+=(DVec2& a, const DVec2& b)
{
    a.x += b.x;
    a.y += b.y;

    return a;
};

double Dot(const DVec2& a, const DVec2& b)
{
    return a.x*b.x + a.y*b.y;
}

DVec2 Reflect(const DVec2& v, const DVec2& n)
{
    return v - n*2*(Dot(v,n));
}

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

    //std::vector<double> k = {5, 2, 1, 5, 25};
    std::vector<double> k = {5, 2};
    std::vector<double> l = {1, 0.25, 0.5, 1, 0.25};
    std::vector<double> m = {1, 2, 0.5, 5, 2.5};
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
            a[2*i+1] -= 9.8;
        }
        return a;

    }};

    //State state{{1.5,0.5, 0.1,1.0, -0.5,-0.5, -1.0,0.0, 0.0,2.0}, {0.0,0.0, -1.0,0.0, 0.0,0.0, 2.0,1.0, -4.0,0.0}};

    State state{{1.5,0.5, 0,0},{0,0, 0,0}};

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

    for (int i = 0; i < ksize; ++i)
    {
        const int index = i;
        const double radiusValue = radius[i];

        AddConditionEvent({
            "floor",
            [index, radiusValue](const State& s)
            {
                double val = s.first[2 * index + 1] + 1.0 - radiusValue;
                return val;
            },
            [index, radiusValue](State& s)
            {
                s.first[2 * index + 1] = radiusValue - 1.0 + 1E-9;
                s.second[2 * index] *= 0.9995;
                s.second[2 * index + 1] *= -0.65;

                if (s.second[2 * index + 1] < 1E-9)
                {
                    s.first[2 * index + 1] = radiusValue - 1.0 + 1E-9;
                    s.second[2 * index + 1] = 0.0;
                }
            }
        });
    }

    AddDepEvent({
        "Collision",
        [&](const State& s)
        {
            DVec2 a = {s.first[0], s.first[1]};
            DVec2 b = {s.first[2], s.first[3]};
            double sqrDist = (b - a).sqrMag();
            double sqrRad = radius[0] + radius[1];
            sqrRad *= sqrRad;
            return sqrDist-sqrRad;
        },
        [&](State& s)
        {
            DVec2 pa = {s.first[0], s.first[1]};
            DVec2 pb = {s.first[2], s.first[3]};

            DVec2 va = {s.second[0], s.second[1]};
            DVec2 vb = {s.second[2], s.second[3]};

            //DVec2 colVel = va - vb;
            DVec2 normal = pa - pb; // to A
            normal.Normalize();

            double da = Dot(va, normal);
            double db = Dot(vb, normal);

            DVec2 deltaV = normal * (da * m[0] - db * m[1]);
            
            s.second[0] -= deltaV.x / m[0];
            s.second[1] -= deltaV.y / m[0];

            s.second[2] += deltaV.x / m[1];
            s.second[3] += deltaV.y / m[1];
        },
        Direction::Negative,
        true
    });

    std::vector<std::vector<Vec2>> positions;

    AddReportEntry(report, "h", h);

    while (!glfwWindowShouldClose(window))
    {
        double currentFrame = glfwGetTime();
        deltaTime = currentFrame - lastFrame;
        lastFrame = currentFrame;

        if(deltaTime > 0.035) // ~28 fps
        {
            deltaTime = 0.035;
        }

        time += deltaTime;
        printTimer += deltaTime;

        int steps = 0;
        while(simTime < time && steps < 16)
        {
            stepWithEvents(RK4{}, sys, state, simTime, h, independentEvents, dependentEvents, conditionEvents);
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
