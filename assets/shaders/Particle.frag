#version 330 core

in vec4 vColor;
in vec2 vUV;

out vec4 FragColor;

void main()
{
    float dist = distance(vUV, vec2(0.5, 0.5));
    float value = max(0.5 - dist, 0);
    vec4 texColor = vec4(vColor.xyz, vColor.w * value * value * 4);

    /*if(texColor.w < 0.1)
    {
        FragColor = vec4(vColor.xyz,0);
    }else{
        FragColor = vec4(vColor.xyz, 1);
    }*/
    
    FragColor = texColor;

    //FragColor = vec4(vUV.xy, 0, 1);
}