#include "../include/MapWindow.hpp"
#include <stdexcept>
#include <memory>
#include <array>

void MapWindow::framebuffer_size_callback(GLFWwindow* window, int width, int height)
{
	glViewport(0, 0, width, height);
}

MapWindow::MapWindow(const std::string& title)
	:title(title), camera(FreeCamera(2.0f, 30.0f))
{
	GLint success = glfwInit();
	
	if (success == GL_FALSE)
	{
		throw std::runtime_error("ERROR::INIT::MapWindow" );
	}
	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

	window = glfwCreateWindow(500, 500, title.c_str(), nullptr, nullptr);
	if (!window) {
		glfwTerminate();
		throw std::runtime_error("Failed to create GLFW mapWindow");
	}
	glfwMakeContextCurrent(window);
	glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);

	if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
		glfwDestroyWindow(window);
		glfwTerminate();
		throw std::runtime_error("error GLAD's initialisation of MapWindow");
	}

	glEnable(GL_DEPTH_TEST);
	glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);
	std::string vertexSource = "vertexShader.glsl";
	std::string fragmentSource = "fragmentShader.glsl";

	/////////
	// 
	//reprendre ici
	//
	/////////

	try
	{
		shader = std::make_unique<Shader>(vertexSource, fragmentSource);
	}
	catch (const std::exception&)
	{
		glfwDestroyWindow(window);
		glfwTerminate();
		throw std::runtime_error("MapWindow : error creating Shader");
	}
	
	
	constexpr float w = 0.2f;
	constexpr float h = 0.15f;
	constexpr float depth = 0.4f;


	glGenVertexArrays(1, &mapVAO);
	glGenBuffers(1, &mapVBO);
	glBindVertexArray(mapVAO);
	

	glBindBuffer(GL_ARRAY_BUFFER, mapVBO);

	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
	glEnableVertexAttribArray(0);
	glBindVertexArray(0);

	std::array<float, 16 * 3> frustumVertices = {
		// --- 4 arêtes depuis le sommet (0, 0, 0) vers la base à +depth ---
		0.0f, 0.0f, 0.0f,   -w, -h, depth, // Bas-gauche
		0.0f, 0.0f, 0.0f,    w, -h, depth, // Bas-droite
		0.0f, 0.0f, 0.0f,    w,  h, depth, // Haut-droite
		0.0f, 0.0f, 0.0f,   -w,  h, depth, // Haut-gauche

		// --- 4 arêtes du rectangle de base à +depth ---
		-w, -h, depth,       w, -h, depth, // Bas
		 w, -h, depth,       w,  h, depth, // Droite
		 w,  h, depth,      -w,  h, depth, // Haut
		-w,  h, depth,      -w, -h, depth  // Gauche
	};

	glGenVertexArrays(1, &cursorVAO);
	glGenBuffers(1, &cursorVBO);

	glBindVertexArray(cursorVAO);
	glBindBuffer(GL_ARRAY_BUFFER, cursorVBO);

	// Envoi des données statiques au GPU
	glBufferData(GL_ARRAY_BUFFER, sizeof(frustumVertices), frustumVertices.data(), GL_STATIC_DRAW);

	// Configuration de l'attribut location = 0
	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
	glEnableVertexAttribArray(0);
	glBindVertexArray(0);

	glBindBuffer(GL_ARRAY_BUFFER, 0);

}

MapWindow::~MapWindow()
{
	close();
}

void MapWindow::render(const std::vector<cv::Point3f>& map3D, const cv::Mat& cameraPose)
{
	//todo
}

void MapWindow::close()
{
	if (window != nullptr)
	{
		glfwMakeContextCurrent(window);
		if (cursorVAO != 0)
			glDeleteVertexArrays(1, &cursorVAO); cursorVAO = 0;
		if (cursorVBO != 0)
			glDeleteBuffers(1, &cursorVBO); cursorVBO = 0;
		if (mapVAO != 0)
			glDeleteVertexArrays(1, &mapVAO); mapVAO = 0;
		if (mapVBO != 0)
			glDeleteBuffers(1, &mapVBO); mapVBO = 0;

		shader.reset();
		glfwDestroyWindow(window);
		window = nullptr;
		glfwTerminate();
	}
}
