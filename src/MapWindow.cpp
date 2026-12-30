#include "../include/MapWindow.hpp"
#include <stdexcept>
#include <memory>
#include <array>

void MapWindow::framebuffer_size_callback(GLFWwindow*, int width, int height)
{
	glViewport(0, 0, width, height);
}

glm::mat4 MapWindow::cvCamPoseToOpenGL(const cv::Matx44f& m)
{
	glm::mat4 out(1.0f);

	// GLM indexe par [colonne][ligne], OpenCV par (ligne, colonne)
	// Changement d'axes diag(1, -1, -1) : signes inversés sur les lignes/colonnes 1 (Y) et 2 (Z)
	out[0][0] = m(0, 0);
	out[0][1] = -m(1, 0);
	out[0][2] = -m(2, 0);

	out[1][0] = m(0, 1);
	out[1][1] = -m(1, 1);
	out[1][2] = -m(2, 1);

	out[2][0] = m(0, 2);
	out[2][1] = -m(1, 2);
	out[2][2] = -m(2, 2);

	// Translation (colonne 3 en GLM)
	out[3][0] = m(0, 3);
	out[3][1] = -m(1, 3);
	out[3][2] = -m(2, 3);

	out[0][3] = 0.0f;
	out[1][3] = 0.0f;
	out[2][3] = 0.0f;
	out[3][3] = 1.0f;

	return out;
}

MapWindow::MapWindow(const std::string& title, int screen_width, int screen_height)
	:title(title), camera(FreeCamera(10.0f, -30.0f)), screenWidth(screen_width), screenHeight(screen_height)
{
	GLint success = glfwInit();

	if (success == GL_FALSE)
	{
		throw std::runtime_error("ERROR::INIT::MapWindow");
	}
	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

	window = glfwCreateWindow(screen_width, screen_height, title.c_str(), nullptr, nullptr);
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
	std::string vertexSource = "vertexShader.glsl";
	std::string fragmentSource = "fragmentShader.glsl";



	try
	{
		shader = std::make_unique<Shader>(vertexSource, fragmentSource);
	}
	catch (const std::exception& e)
	{
		glfwDestroyWindow(window);
		glfwTerminate();
		throw std::runtime_error(e.what());
	}


	constexpr float w = 0.2f;
	constexpr float h = 0.15f;
	constexpr float depth = 0.4f;


	//Dans le repere d'opencv parce que pas fait expres
	std::array<float, 8 * 2 * 3 * 2> frustumVertices = { // 8arrete, 2 points par arrete, 3 coordonnées (*2 pour la couleur)
		// --- 4 arêtes depuis le sommet (0, 0, 0) vers la base à +depth ---
		//premier point     couleur 1er point	deuxieme points		couleur deuxieme point
		0.0f, 0.0f, 0.0f,	0.0f,1.0f,0.0f,		-w, -h, depth,		1.0f,0.0f,0.0f,// Bas-gauche
		0.0f, 0.0f, 0.0f,   0.0f,1.0f,0.0f,		 w, -h, depth,		1.0f,0.0f,0.0f, // Bas-droite
		0.0f, 0.0f, 0.0f,   0.0f,1.0f,0.0f,		 w,  h, depth,		1.0f,0.0f,0.0f, // Haut-droite
		0.0f, 0.0f, 0.0f,   0.0f,1.0f,0.0f,		-w,  h, depth,		1.0f,0.0f,0.0f,// Haut-gauche

		// --- 4 arêtes du rectangle de base à +depth ---
		-w, -h, depth,      1.0f,0.0f,0.0f,		w, -h, depth,		1.0f,0.0f,0.0f,// Bas
		 w, -h, depth,      1.0f,0.0f,0.0f,		w,  h, depth,		1.0f,0.0f,0.0f,// Droite
		 w,  h, depth,      1.0f,0.0f,0.0f,		-w,  h, depth,		1.0f,0.0f,0.0f,// Haut
		-w,  h, depth,      1.0f,0.0f,0.0f,		-w, -h, depth,		1.0f,0.0f,0.0f// Gauche
	};

	glGenVertexArrays(1, &mapVAO);
	glGenBuffers(1, &mapVBO);
	glGenBuffers(1, &colorVBO);



	glGenVertexArrays(1, &cursorVAO);
	glGenBuffers(1, &cursorVBO);

	glBindVertexArray(cursorVAO);
	glBindBuffer(GL_ARRAY_BUFFER, cursorVBO);

	glBufferData(GL_ARRAY_BUFFER, sizeof(frustumVertices), frustumVertices.data(), GL_STATIC_DRAW);

	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)0);
	glEnableVertexAttribArray(0);

	glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (void*)(3 * sizeof(float)));
	glEnableVertexAttribArray(1);


	glBindBuffer(GL_ARRAY_BUFFER, 0);

}

MapWindow::~MapWindow()
{
	close();
}

void MapWindow::render(const std::vector<cv::Point3f>& map3D, const std::vector<cv::Vec3b>& colors, const cv::Matx44f& cameraPose)
{

	float currentFrame = static_cast<float>(glfwGetTime());
	deltaTime = currentFrame - lastFrame;
	lastFrame = currentFrame;

	processInput();
	glClearColor(0.35f, 0.35f, 0.35f, 1.0f);
	glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
	shader->use();


	//frustrum camera
	glm::mat4 projection = glm::perspective(glm::radians(45.0f), (float)screenWidth / (float)screenHeight, 0.1f, 100.0f);
	glm::mat4 view = camera.getViewMatrix();
	shader->setMat4("projection", projection);
	shader->setMat4("view", view);
	glm::mat4 model = cvCamPoseToOpenGL(cameraPose);

	constexpr float kDisplayScale = 15.0f;
	model[3] = glm::vec4(glm::vec3(model[3]) * kDisplayScale, 1.0f);

	shader->setMat4("model", model);
	shader->setInt("mode", 0);
	glBindVertexArray(cursorVAO);
	glDrawArrays(GL_LINES, 0, 16);


	map3dSize = map3D.size();
	glBindBuffer(GL_ARRAY_BUFFER, mapVBO);
	glBindVertexArray(mapVAO);
	glBufferData(GL_ARRAY_BUFFER, map3D.size() * sizeof(cv::Point3f), map3D.data(), GL_DYNAMIC_DRAW);
	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
	glEnableVertexAttribArray(0);

	glBindBuffer(GL_ARRAY_BUFFER, colorVBO);
	glBufferData(GL_ARRAY_BUFFER, colors.size() * sizeof(cv::Vec3b), colors.data(), GL_DYNAMIC_DRAW);
	glVertexAttribPointer(1, 3, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(cv::Vec3b), (void*)0);
	glEnableVertexAttribArray(1);

	model = glm::scale(glm::mat4(1), glm::vec3(kDisplayScale, -kDisplayScale, -kDisplayScale));
	shader->setMat4("model", model);
	shader->setInt("mode", 1);

	glBindVertexArray(mapVAO);
	glPointSize(4.0f);
	glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(map3D.size()));

	glfwSwapBuffers(window);
}

void MapWindow::close()
{
	if (window != nullptr)
	{
		glfwMakeContextCurrent(window);
		if (cursorVAO != 0)
		{
			glDeleteVertexArrays(1, &cursorVAO);
			cursorVAO = 0;
		}
		if (cursorVBO != 0)
		{
			glDeleteBuffers(1, &cursorVBO);
			cursorVBO = 0;
		}
		if (mapVAO != 0)
		{
			glDeleteVertexArrays(1, &mapVAO);
			mapVAO = 0;
		}
		if (mapVBO != 0)
		{
			glDeleteBuffers(1, &mapVBO);
			mapVBO = 0;
		}
		if (colorVBO != 0)
		{
			glDeleteBuffers(1, &colorVBO);
			colorVBO = 0;
		}

		shader.reset();
		glfwDestroyWindow(window);
		window = nullptr;
		glfwTerminate();
	}
}

void MapWindow::processInput()
{
	if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
		glfwSetWindowShouldClose(window, true);
	if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS)
		camera.moveForward(deltaTime);
	if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS)
		camera.moveForward(-deltaTime);
	if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS)
		camera.moveRight(deltaTime);
	if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS)
		camera.moveRight(-deltaTime);
	if (glfwGetKey(window, GLFW_KEY_E) == GLFW_PRESS)
		camera.rotate(deltaTime);
	if (glfwGetKey(window, GLFW_KEY_Q) == GLFW_PRESS)
		camera.rotate(-deltaTime);

}

GLFWwindow* MapWindow::getWindow() const
{
	return window;
}

void MapWindow::pollEvents()
{
	glfwPollEvents();
}