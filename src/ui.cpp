#include "../include/ui.h"

void RenderButton(Renderer& r, Font& f, Button& b, bool selected)
{
    r.SetState(ID{10}, ID{0});

    Color c = b.color;

    if(selected)
    {
        c.r -= 0.1f;
        c.g -= 0.1f;
        c.b -= 0.1f;
    }
       
    r.DrawRect(b.pos, b.size, c);

    r.SetState(ID{15}, ID{0});

    r.Write(b.text, b.pos + (b.size / 2), b.fontSize, f, b.fontColor, 22);
}

void RenderButtons(Renderer& r, Font& f, std::vector<Button>& btns, int selected)
{
    r.SetState(ID{10}, ID{0});

    for(std::size_t i = 0; i < btns.size(); ++i)
    {
        Button& b = btns[i];

        Color c = b.color;

        if(selected == i)
        {
            c.r -= 0.1f;
            c.g -= 0.1f;
            c.b -= 0.1f;
        }
        
        r.DrawRect(b.pos, b.size, c);
    }

    r.SetState(ID{15}, ID{0});

    for(Button& b : btns)
    {
        r.Write(b.text, b.pos + (b.size / 2), b.fontSize, f, b.fontColor, 22);
    }
}