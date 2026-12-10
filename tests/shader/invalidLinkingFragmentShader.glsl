   #version 330 core
out vec4 FragColor;
uniform vec3 uColor; 
in vec4 vColor;

void main() { 
    FragColor = vec4(uColor, 1.0) + vColor; 
}