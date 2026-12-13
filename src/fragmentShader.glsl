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
            color_final = vec3(1.0,167.0/255.0,233.0/255.0);
            break;
    };
    FragColor = vec4(color_final, 1.0);
}