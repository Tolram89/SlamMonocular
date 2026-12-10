#version 330 core
layout (location = 0) in vec3 entry;
uniform mat4 uModel; 
out vec3 vColor;
void main() { 
    gl_Position = uModel * vec4(entry, 1.0);
    vColor = vec3(1.0,1.0,1.0);
}