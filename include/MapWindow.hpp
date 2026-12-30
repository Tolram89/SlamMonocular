/**
 * @file MapWindow.hpp
 * @brief Declaration of the MapWindow class for rendering the 3D SLAM map and camera frustum.
 */

#pragma once
#include <string>
#include <memory>
#include <vector>
#include <opencv2/core/mat.hpp>
#include "Shader.hpp"
#include "FreeCamera.hpp"
#include <GLFW/glfw3.h>

 /**
  * @class MapWindow
  * @brief OpenGL/GLFW visualization window displaying the colored 3D point cloud and camera frustum.
  *
  * Encapsulates GLFW window creation, GLAD loading, VAO/VBO buffers for
  * landmark positions, RGB colors and the camera frustum, shader management,
  * and free-fly navigation via FreeCamera.
  * Non-copyable because it manages unique GLFW and OpenGL resources.
  */
class MapWindow {
private:
	std::string title;       ///< Window title.
	GLuint mapVAO = 0, mapVBO = 0, cursorVAO = 0, cursorVBO = 0, colorVBO = 0; ///< OpenGL VAOs/VBOs for landmark positions, colors and the camera frustum.
	GLFWwindow* window = nullptr; ///< Underlying GLFW window handle.
	std::unique_ptr<Shader> shader; ///< Shader program used for rendering lines and points.
	FreeCamera camera;       ///< Independent navigation camera used to inspect the 3D scene.
	int screenWidth = 500, screenHeight = 500; ///< Initial viewport dimensions used for the projection aspect ratio.

	float deltaTime = 0;     ///< Time elapsed between the current and previous frame (in seconds).
	float lastFrame = 0;     ///< Timestamp of the previous frame (in seconds).

	size_t map3dSize = 0;       ///< Cached number of 3D points currently uploaded to mapVBO.

	/**
	 * @brief GLFW callback updating the OpenGL viewport when the framebuffer is resized.
	 *
	 * The first (unnamed) parameter is the GLFW window handle, which is not
	 * used by this callback.
	 *
	 * @param width New framebuffer width in pixels.
	 * @param height New framebuffer height in pixels.
	 */
	static void framebuffer_size_callback(GLFWwindow*, int width, int height);

	/**
	 * @brief Converts an OpenCV camera-to-world pose into a GLM model matrix for the frustum.
	 *
	 * Left-multiplies the pose by the world-axis conversion diag(1, -1, -1, 1)
	 * to map the OpenCV world axes to the OpenGL visualization. The local
	 * frustum vertices remain expressed in OpenCV camera coordinates.
	 * Converts OpenCV row/column indexing to column-major GLM indexing.
	 *
	 * @param m 4x4 camera-to-world pose (T_wc) in the OpenCV world coordinate system.
	 * @return 4x4 frustum model transformation in the visualization coordinate system.
	 */
	glm::mat4 cvCamPoseToOpenGL(const cv::Matx44f& m);

public:
	/**
	 * @brief Initializes GLFW, creates the window, loads GLAD, compiles shaders, and sets up buffers.
	 * @param title Window title.
	 * @param screen_width Initial window width in pixels.
	 * @param screen_height Initial window height in pixels.
	 * @throws std::runtime_error If GLFW, GLAD, window creation, or shader initialization fails.
	 */
	MapWindow(const std::string& title, int screen_width, int screen_height);

	/** @brief Copying is disabled because the window owns OpenGL and GLFW resources. */
	MapWindow(const MapWindow&) = delete;

	/**
	 * @brief Releases OpenGL and GLFW resources via close().
	 */
	~MapWindow();

	/**
	 * @brief Renders the colored point cloud and estimated camera frustum.
	 *
	 * Updates the position and color buffers, converts world axes for display
	 * and applies a visualization scale to map coordinates and camera translation.
	 * These transformations do not alter the underlying SLAM map or pose.
	 *
	 * @param map3D 3D landmarks expressed in the OpenCV world coordinate system.
	 * @param colors RGB colors (8 bits per channel), one per landmark in map3D order.
	 * @param cameraPose 4x4 camera-to-world pose (T_wc) in the OpenCV world coordinate system.
	 * @pre The window must be open and colors.size() must equal map3D.size().
	 */
	void render(const std::vector<cv::Point3f>& map3D, const std::vector<cv::Vec3b>& colors, const cv::Matx44f& cameraPose);

	/**
	 * @brief Destroys OpenGL buffers, shader, and GLFW window and terminates GLFW if active.
	 */
	void close();

	/**
	 * @brief Polls keyboard state to move or rotate the navigation camera or close the window.
	 */
	void processInput();

	/**
	 * @brief Returns the underlying GLFW window pointer.
	 * @return Pointer to the GLFWwindow instance (may be nullptr after close()).
	 */
	GLFWwindow* getWindow() const;


	/**
	 * @brief Processes pending GLFW events.
	 */
	void pollEvents();

	/** @brief Copy assignment is disabled because the window owns unique resources. */
	MapWindow& operator=(const MapWindow&) = delete;
};
