/**
 * @file FreeCamera.hpp
 * @brief Declaration of the FreeCamera class for 3D SLAM map visualization.
 */

#pragma once
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

 /**
  * @class FreeCamera
  * @brief Free-movement inspection camera for navigating the 3D map view.
  *
  * Computes a view matrix using yaw and pitch angles while keeping horizontal
  * movement aligned with the ground plane. This visualization camera is
  * independent of the estimated SLAM camera pose.
  */
class FreeCamera {
private:
	float yaw;               ///< Horizontal azimuth angle around the Y axis, in degrees (initially -90, normalized to [0, 360) upon rotation).
	float pitch;             ///< Elevation angle toward the scene, in degrees.
	glm::vec3 position;      ///< Camera eye position in visualization-world coordinates.
	glm::vec3 Front;         ///< Normalized forward direction vector.
	float MovementSpeed;     ///< Base translation speed in visualization units per second.
	glm::vec3 WorldUp;       ///< Global up reference vector.
	glm::vec3 Right;         ///< Normalized local right vector.
	glm::vec3 Up;            ///< Normalized local up vector.

	/**
	 * @brief Wraps an angle in degrees into the [0, 360) range.
	 * @param angle Input angle in degrees.
	 * @return Normalized angle in [0, 360).
	 */
	float normalizeAngle(float angle);

	/**
	 * @brief Recomputes Front, Right, and Up vectors from current yaw and pitch.
	 */
	void updateCameraVectors();

	/**
	 * @brief Returns the horizontal forward direction derived from yaw (Y component set to 0).
	 * @return Horizontal forward vector.
	 */
	glm::vec3 getHorizontalForward() const;

public:
	/**
	 * @brief Constructs a FreeCamera at (0, height, 5) with the given pitch.
	 * @param height Initial height above the origin plane (must be strictly positive).
	 * @param pitch Initial pitch angle in degrees.
	 * @throws std::invalid_argument If height is less than or equal to 0.0.
	 * @note The initial yaw is -90 degrees, facing the negative Z direction horizontally.
	 */
	FreeCamera(float height, float pitch);

	/**
	 * @brief Rotates the camera horizontally by adjusting yaw.
	 * @param deltaYaw Signed time step or rotation input factor. The angular
	 * increment is 10 * MovementSpeed * deltaYaw degrees.
	 */
	void rotate(float deltaYaw);

	/**
	 * @brief Moves the camera forward or backward along the horizontal forward direction.
	 * @param delta Time step (positive moves forward, negative moves backward).
	 */
	void moveForward(float delta);

	/**
	 * @brief Moves the camera right or left along the Right vector.
	 * @param delta Time step (positive moves right, negative moves left).
	 */
	void moveRight(float delta);

	/**
	 * @brief Computes and returns the view matrix for the current inspection camera pose.
	 * @return 4x4 visualization-world-to-view matrix.
	 */
	glm::mat4 getViewMatrix() const;
};
