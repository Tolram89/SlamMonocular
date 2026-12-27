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
  * @brief OpenGL/GLFW visualization window displaying the 3D point cloud and camera frustum.
  *
  * Encapsulates GLFW window creation, GLAD loading, VAO/VBO buffers for the point cloud
  * and camera frustum, shader management, and free-fly navigation via FreeCamera.
  * Non-copyable because it manages unique GLFW and OpenGL resources.
  */
class MapWindow {
private:
	std::string title;       ///< Window title.
	GLuint mapVAO = 0, mapVBO = 0, cursorVAO = 0, cursorVBO = 0, colorVBO = 0; ///< OpenGL VAOs/VBOs for point cloud and frustum.
	GLFWwindow* window = nullptr; ///< Underlying GLFW window handle.
	std::unique_ptr<Shader> shader; ///< Shader program used for rendering lines and points.
	FreeCamera camera;       ///< Navigation camera used to inspect the 3D scene.
	int screenWidth = 500, screenHeight = 500; ///< Viewport dimensions in pixels.

	float deltaTime = 0;     ///< Time elapsed between the current and previous frame (in seconds).
	float lastFrame = 0;     ///< Timestamp of the previous frame (in seconds).

	size_t map3dSize = 0;       ///< Cached number of 3D points currently uploaded to mapVBO.

	/**
	 * @brief GLFW callback updating the OpenGL viewport when the framebuffer is resized.
	 * @param window Target GLFW window.
	 * @param width New framebuffer width in pixels.
	 * @param height New framebuffer height in pixels.
	 */
	static void framebuffer_size_callback(GLFWwindow*, int width, int height);

	/**
	 * @brief Converts a 4x4 camera pose from the OpenCV coordinate system to an OpenGL mat4.
	 *
	 * Applies the basis change diag(1, -1, -1) from OpenCV (+X right, +Y down, +Z forward)
	 * to OpenGL (+X right, +Y up, -Z forward) and maps row-major OpenCV elements
	 * into column-major GLM storage.
	 *
	 * @param m 4x4 pose matrix in the OpenCV camera frame.
	 * @return 4x4 transformation matrix in the OpenGL coordinate system.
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

	MapWindow(const MapWindow&) = delete;

	/**
	 * @brief Releases OpenGL and GLFW resources via close().
	 */
	~MapWindow();

	/**
	 * @brief Renders one frame containing the camera frustum and the 3D point cloud.
	 * @param map3D 3D map points expressed in the OpenCV world coordinate system.
	 * @param cameraPose 4x4 camera pose matrix in the OpenCV coordinate system.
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
	 * @brief call glfwPollEvents from glfw.
	 */
	void pollEvents();

	MapWindow& operator=(const MapWindow&) = delete;
};