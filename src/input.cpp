#include "../include/input.h"

#include <algorithm>
#include "../include/globals.h"

namespace
{
    double g_scrollDeltaY = 0.0;
    bool g_isPanning = false;
    double g_lastMouseX = 0.0;
    double g_lastMouseY = 0.0;
}

std::string codepoint_to_utf8(char32_t cp) {
    std::string out;
    if (cp <= 0x7F) {
        out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FF) {
        out.push_back(static_cast<char>(0xC0 | ((cp >> 6) & 0x1F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else if (cp <= 0xFFFF) {
        // Reject UTF-16 surrogates (U+D800 to U+DFFF), which are invalid in UTF-8
        if (cp >= 0xD800 && cp <= 0xDFFF) return "\xEF\xBF\xBD"; // U+FFFD replacement char
        out.push_back(static_cast<char>(0xE0 | ((cp >> 12) & 0x0F)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else if (cp <= 0x10FFFF) {
        out.push_back(static_cast<char>(0xF0 | ((cp >> 18) & 0x07)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
        out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
    } else {
        return "\xEF\xBF\xBD"; // Out of Unicode range (> U+10FFFF)
    }
    return out;
}

void CharCallback(GLFWwindow*, unsigned int codepoint)
{
    inputText += codepoint_to_utf8(static_cast<char32_t>(codepoint));
}

void KeyCallback(GLFWwindow* window, int key, int scancode, int action, int mods)
{
    if (key == GLFW_KEY_ESCAPE && action == GLFW_PRESS) {
        glfwSetWindowShouldClose(window, GLFW_TRUE);
    }

    if(key == GLFW_KEY_BACKSPACE && action == GLFW_PRESS)
    {
        if (!inputText.empty()) {
            inputText.pop_back();
        }
    }

    if(key == GLFW_KEY_ENTER && action == GLFW_PRESS)
    {
        inputText += "\n";
    }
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
