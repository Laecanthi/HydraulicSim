#include "../include/input.h"

#include <algorithm>

namespace
{
    double g_scrollDeltaY = 0.0;
    bool g_isPanning = false;
    double g_lastMouseX = 0.0;
    double g_lastMouseY = 0.0;
}

void CameraScrollCallback(GLFWwindow*, double, double yOffset)
{
    g_scrollDeltaY += yOffset;
}

void UpdateCameraInput(double dt, LGDL::Camera& camera, GLFWwindow* window, const LGDL::Screen& screen)
{
    if (g_scrollDeltaY != 0.0)
    {
        const float zoomFactor = std::pow(1.12f, static_cast<float>(g_scrollDeltaY));
        camera.zoom *= zoomFactor;
        camera.zoom = std::clamp(camera.zoom, 0.15f, 24.0f);
        g_scrollDeltaY = 0.0;
    }

    LGDL::Vec2 keyboardPan = {0.0f, 0.0f};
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

    camera.position.x = std::clamp(camera.position.x, -50.0f, 50.0f);
    camera.position.y = std::clamp(camera.position.y, -50.0f, 50.0f);
}
