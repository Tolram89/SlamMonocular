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
	GLFWwindow* window = nullptr; 
	GLuint mapVAO = 0, mapVBO = 0, cursorVAO = 0, cursorVBO = 0; 
	std::unique_ptr<Shader> shader;
	FreeCamera camera;

	static void framebuffer_size_callback(GLFWwindow* window, int width, int height);


public:
	MapWindow(const std::string& title);
	MapWindow(const MapWindow&) = delete;
	~MapWindow();



	void render(const std::vector<cv::Point3f>& map3D, const cv::Mat& cameraPose);
	void close();

	MapWindow& operator=(const MapWindow&) = delete;
};