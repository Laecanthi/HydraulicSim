#pragma once

#include <GLFW/glfw3.h>
#include <LGDL/LGDL.h>
#include <string>

std::string codepoint_to_utf8(char32_t cp);
void CharCallback(GLFWwindow*, unsigned int codepoint);
void KeyCallback(GLFWwindow* window, int key, int scancode, int action, int mods);
void CameraScrollCallback(GLFWwindow*, double, double yOffset);
void UpdateCameraInput(double dt, LGDL::Camera& camera, GLFWwindow* window, const LGDL::Screen& screen);
