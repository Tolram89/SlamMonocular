#include "../include/FreeCamera.hpp"
#include <cmath>
#include <stdexcept>
float FreeCamera::normalizeAngle(float angle)
{
    angle = std::fmod(angle, 360.0f);
    if (angle < 0.0f) {
        angle += 360.0f;
    }
    return angle;
}

void FreeCamera::updateCameraVectors()
{
    glm::vec3 front;
    front.x = cos(glm::radians(yaw)) * cos(glm::radians(pitch));
    front.y = sin(glm::radians(pitch));
    front.z = sin(glm::radians(yaw)) * cos(glm::radians(pitch));
    Front = glm::normalize(front);
    Right = glm::normalize(glm::cross(Front, WorldUp));  
    Up = glm::normalize(glm::cross(Right, Front));
}

glm::vec3 FreeCamera::getHorizontalForward() const
{
    return glm::vec3(glm::cos(glm::radians(yaw)), 0, glm::sin(glm::radians(yaw)));
}


FreeCamera::FreeCamera(float height, float pitch)
	: pitch(pitch), yaw(-90.0f), position(glm::vec3(0,height,0)), Front(glm::vec3(0.0f, 0.0f, -1.0f)), 
    MovementSpeed(2.5f), WorldUp(glm::vec3(0,1,0))
{
    if (height <= 0.0) {
        throw std::invalid_argument("Height cannot be negative or null");
    }
    updateCameraVectors();
}

void FreeCamera::rotate(float deltaYaw)
{
    float velocity = 10*MovementSpeed * deltaYaw;
    yaw += velocity;
    yaw = normalizeAngle(yaw);
    updateCameraVectors();
}

void FreeCamera::moveForward(float delta)
{
    float velocity = MovementSpeed * delta;
    position += getHorizontalForward() * velocity;
}

void FreeCamera::moveRight(float delta)
{
    float velocity = MovementSpeed * delta;
    position += Right * velocity;

}

glm::mat4 FreeCamera::getViewMatrix() const
{
    return glm::lookAt(position, position + Front, Up);
}
