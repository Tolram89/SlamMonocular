#pragma once
#include <string>
#include <memory>
#include <vector>
#include <opencv2/core/mat.hpp>
#include "Shader.hpp"
#include "FreeCamera.hpp"
#include <GLFW/glfw3.h>

class MapWindow {
private:
	std::string title;
	int screenWidth = 500, screenHeight = 500;
	GLuint mapVAO = 0, mapVBO = 0, cursorVAO = 0, cursorVBO = 0; 
	FreeCamera camera;
	GLFWwindow* window = nullptr;
	std::unique_ptr<Shader> shader;

	float deltaTime = 0;
	float lastFrame = 0;

	int map3dSize = 0;

	static void framebuffer_size_callback(GLFWwindow* window, int width, int height);


public:
	MapWindow(const std::string& title, int screen_width, int screen_height);
	MapWindow(const MapWindow&) = delete;
	~MapWindow();



	void render(const std::vector<cv::Point3f>& map3D, const glm::vec3& cameraPose);
	void close();
	void processInput();
	GLFWwindow* getWindow() const;

	MapWindow& operator=(const MapWindow&) = delete;
};