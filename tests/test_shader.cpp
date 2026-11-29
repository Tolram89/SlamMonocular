#include <gtest/gtest.h>
#include "../include/Shader.hpp"
#include <GLFW/glfw3.h>

class ShaderTest : public ::testing::Test
{
protected:
	GLFWwindow* window = nullptr;
    std::string validVertexShader =
        R"(
            #version 330 core
            layout (location = 0) in vec3 entry;
            uniform mat4 uModel; 
            void main() { 
                gl_Position = uModel * vec4(entry, 1.0);
            }
        )";
    std::string validFragmentShader = 
        R"(
            #version 330 core
            out vec4 FragColor;
            uniform vec3 uColor; 
            void main() { 
                FragColor = vec4(uColor, 1.0); 
            }   
        )";

    void SetUp() override {
        glfwInit();
        glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3); 
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3); 
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
        window = glfwCreateWindow(800, 600, "ShaderTest", nullptr, nullptr);
        glfwMakeContextCurrent(window);
        gladLoadGLLoader((GLADloadproc)glfwGetProcAddress);
    }
    
    void TearDown() override {
        if(window)
        {
            glfwDestroyWindow(window);
            glfwTerminate();
        }
    }
};

TEST_F(ShaderTest, TestValidLinkingAndCompilation)
{
    EXPECT_NO_THROW(Shader shader(validVertexShader, validFragmentShader));
}
TEST_F(ShaderTest, TestErrorLinking)
{
    std::string invalidVertexShader =
        R"(
            #version 330 core
            layout (location = 0) in vec3 entry;
            uniform mat4 uModel; 
            out vec3 vColor;
            void main() { 
                gl_Position = uModel * vec4(entry, 1.0);
                vColor = vec3(1,1,1);
            }
        )";

    std::string invalidFragmentShader =
        R"(
            #version 330 core
            out vec4 FragColor;
            uniform vec3 uColor; 
            in vec4 vColor;

            void main() { 
                FragColor = vec4(uColor, 1.0) + vColor; 
            }   
        )";

    EXPECT_THROW(Shader shader(invalidVertexShader, invalidFragmentShader), std::runtime_error);
    EXPECT_THROW(Shader shader(invalidVertexShader, invalidFragmentShader), std::runtime_error);
    EXPECT_THROW(Shader shader(invalidVertexShader, invalidFragmentShader), std::runtime_error);
}

TEST_F(ShaderTest, TestErrorCompilation)
{
    std::string invalidVertexShader =
        R"(
            #version 330 core
            layout (location = 0) in vec3 entry;
            uniform mat4 uModel; 
            void main() { 
                gl_Position = uModel * vec3(entry, 1.0);
            }
        )";

    std::string invalidFragmentShader =
        R"(
            #version 330 core
            out vec4 FragColor;
            uniform vec3 uColor; 
            void main() { 
                FragColor = vec3(uColor, 1.0); 
            }   
        )";

    EXPECT_THROW(Shader shader(invalidVertexShader, invalidFragmentShader), std::runtime_error);
    EXPECT_THROW(Shader shader(invalidVertexShader, invalidFragmentShader), std::runtime_error);
    EXPECT_THROW(Shader shader(invalidVertexShader, invalidFragmentShader), std::runtime_error);
}

TEST_F(ShaderTest, TestActivation)
{

}

TEST_F(ShaderTest, TestSendUniformMat4)
{

}

TEST_F(ShaderTest, TestSendUniformVec3)
{

}