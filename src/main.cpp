#include <GLFW/glfw3.h>
#include <LGDL/LGDL.h>

#include <iostream>

using namespace LGDL;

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

    Texture fontTexture = LGDL::LoadTexture("fonts/Roboto/Roboto Bitmap.png");
    Font font = LGDL::CreateFont("fonts/Roboto/Roboto Bitmap.json", fontTexture);

    renderer.renderTargets[5].instanceBatch.texture = fontTexture;
    renderer.renderTargets[15].instanceBatch.texture = fontTexture;

    Transform circleTransform{};
    circleTransform.position = {0.0f, 0.0f};
    circleTransform.scale = {1.0f, 1.0f};
    circleTransform.rotation = 0.0f;



    while (!glfwWindowShouldClose(window))
    {
        glfwPollEvents();

        glfwGetFramebufferSize(window, &width, &height);
        camera.aspectRatio = static_cast<float>(width) / static_cast<float>(height);
        screen.dimensions = {static_cast<float>(width), static_cast<float>(height)};
        LGDL::SetViewport(width, height);

        renderer.BeginFrame(camera, screen);

        renderer.SetState(0, 0);

        renderer.DrawCircle(48, circleTransform, {1.0f, 0.5f, 0.2f, 1.0f});

        renderer.SetState(5, 0);
        renderer.Write("Hello", {0.0f, 0.0f}, 1.0f, font, {1.0f, 1.0f, 1.0f, 1.0f});

        renderer.Flush();

        glfwSwapBuffers(window);
    }

    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
