/**
 * @file FreeCamera.hpp
 * @brief Declaration of the FreeCamera class for 3D SLAM map visualization.
 */

#pragma once
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

 /**
  * @class FreeCamera
  * @brief Fixed-altitude first-person camera for exploring a 3D SLAM map.
  *
  * Operates in the OpenGL world coordinate system (+X right, +Y up, -Z forward),
  * using (0, 1, 0) as the world up vector. The camera maintains a constant height
  * above the XZ ground plane and a fixed downward pitch angle to prevent gimbal lock.
  */
class FreeCamera {
private:
	float yaw;          ///< Horizontal azimuth angle around the Y axis (in degrees, [0, 360)).
	float pitch;        ///< Fixed downward elevation angle toward the ground plane (in degrees).
	glm::vec3 position; ///< Camera eye position in world coordinates (x, height, z).
	glm::vec3 Front;
	glm::vec3 Up;
	glm::vec3 Right;
	glm::vec3 WorldUp;
	float MovementSpeed;

	float normalizeAngle(float angle);
	void updateCameraVectors();
	glm::vec3 getHorizontalForward() const;
public:

	FreeCamera(float height, float pitch);

	void rotate(float deltaYaw);

	void moveForward(float delta);


	void moveRight(float delta);

	glm::mat4 getViewMatrix() const;
};