#version 330 core
layout (location = 0) in vec3 entry;
uniform mat4 uModel; 
void main() { 
    gl_Position = uModel * vec3(entry, 1.0);
}