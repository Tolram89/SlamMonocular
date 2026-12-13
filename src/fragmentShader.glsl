#version 330 core
out vec4 FragColor;
 
in vec3 color;
uniform int mode;
void main()
{   
   
   vec3 color_final;

    switch (mode) {
        case 0:
            color_final = color;
            break;
        case 1:
            color_final = vec3(1,167/255,233/255);
            break;
    };
    FragColor = vec4(color_final, 1.0);
}