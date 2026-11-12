#pragma once

#include <GLFW/glfw3.h>
#include <LGDL/LGDL.h>

void CameraScrollCallback(GLFWwindow*, double, double yOffset);
void UpdateCameraInput(double dt, LGDL::Camera& camera, GLFWwindow* window, const LGDL::Screen& screen);
