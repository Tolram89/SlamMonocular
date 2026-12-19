#include <gtest/gtest.h>
#include "../include/Shader.hpp"
#include <GLFW/glfw3.h>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

class ShaderTest : public ::testing::Test
{
protected:
	GLFWwindow* window = nullptr;
    std::string validVertexShader = std::string(TEST_SHADER_DIR) + "shader/validVertexShader.glsl";
    std::string validFragmentShader = std::string(TEST_SHADER_DIR) + "shader/validFragmentShader.glsl";

    void SetUp() override {
        if (!glfwInit()) {
            GTEST_SKIP() << "glfwInit a échoué (pas d'affichage ?)";
        }
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        window = glfwCreateWindow(800, 600, "ShaderTest", nullptr, nullptr);
        if (!window) {
            GTEST_SKIP() << "Impossible de créer un contexte OpenGL 3.3";
        }
        glfwMakeContextCurrent(window);
        if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) {
            GTEST_SKIP() << "glad n'a pas pu charger OpenGL";
        }
    }

    void TearDown() override {
        if (window) {
            glfwDestroyWindow(window);
            window = nullptr;
        }
        glfwTerminate();
    }
};

TEST_F(ShaderTest, TestValidLinkingAndCompilation)
{
    EXPECT_NO_THROW(Shader shader(validVertexShader, validFragmentShader));
}
TEST_F(ShaderTest, TestErrorLinking)
{
    std::string invalidVertexShader = std::string(TEST_SHADER_DIR) + "shader/invalidLinkingVertexShader.glsl";

    std::string invalidFragmentShader = std::string(TEST_SHADER_DIR) + "shader/invalidLinkingFragmentShader.glsl";

    EXPECT_THROW(Shader shader(invalidVertexShader, invalidFragmentShader), std::runtime_error);
}

TEST_F(ShaderTest, TestErrorCompilation)
{
    std::string invalidVertexShader = std::string(TEST_SHADER_DIR) + "shader/invalidCompilationVertexShader.glsl";

    std::string invalidFragmentShader = std::string(TEST_SHADER_DIR) + "shader/invalidCompilationFragmentShader.glsl";

    EXPECT_THROW(Shader shader(invalidVertexShader, validFragmentShader), std::runtime_error);
    EXPECT_THROW(Shader shader(validVertexShader, invalidFragmentShader), std::runtime_error);
    EXPECT_THROW(Shader shader(invalidVertexShader, invalidFragmentShader), std::runtime_error);
}

TEST_F(ShaderTest, TestActivation)
{
    Shader shader(validVertexShader, validFragmentShader);
    shader.use();
    GLint currentProgram = 0;
    glGetIntegerv(GL_CURRENT_PROGRAM, &currentProgram);
    EXPECT_GT(currentProgram, 0);
}

TEST_F(ShaderTest, TestSendUniformMat4)
{
    Shader shader(validVertexShader, validFragmentShader);

    shader.use();

    glm::mat4 model = glm::mat4(1.0f); 
    model = glm::translate(model, glm::vec3(1.5f, -0.5f, 0.0f)); 
    model = glm::scale(model, glm::vec3(0.5f, 0.5f, 0.5f));      

    shader.setMat4("uModel", model);

    GLint programId;
    glGetIntegerv(GL_CURRENT_PROGRAM, &programId);
    GLint location = glGetUniformLocation(programId, "uModel");

    GLfloat outMat[16];
    glGetUniformfv(programId, location, outMat);

    for (int i = 0; i < 16; ++i)
    {
        EXPECT_NEAR(outMat[i], glm::value_ptr(model)[i], 1e-5f);
    }

    EXPECT_THROW(shader.setMat4("uInexistant", model), std::runtime_error);
}

TEST_F(ShaderTest, TestSendUniformVec3)
{
    Shader shader(validVertexShader, validFragmentShader);

    shader.use();

    glm::vec3 color = glm::vec3(1.0f);

    shader.setVec3("uColor", color);
    GLint programId;
    glGetIntegerv(GL_CURRENT_PROGRAM, &programId);
    GLint location = glGetUniformLocation(programId, "uColor");

    GLfloat outVec[3];
    glGetUniformfv(programId, location, outVec);
    for (int i = 0; i < 3; ++i)
    {
        EXPECT_NEAR(outVec[i], glm::value_ptr(color)[i], 1e-5f);
    }

    EXPECT_THROW(shader.setVec3("uInexistant", color), std::runtime_error);
   
}