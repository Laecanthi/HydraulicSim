#pragma once

#include <LGDL/LGDL.h>
#include <functional>
#include <string>

using namespace LGDL;

using Interaction = std::function<void()>;

struct Button
{
    Vec2 pos;
    Vec2 size;
    Color color;

    std::string text;
    float fontSize;
    Color fontColor;
    Interaction interaction;
};

void RenderButton(Renderer& r, Font& f, Button& b, bool selected);

void RenderButtons(Renderer& r, Font& f, std::vector<Button>& btns, int selected);