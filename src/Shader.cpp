#include "../include/Shader.hpp"
#include <stdexcept>
#include <glm/gtc/type_ptr.hpp> 


Shader::Shader(const std::string& vertexSource, const std::string& fragmentSource)
{
	ShaderStage vertex(GL_VERTEX_SHADER, vertexSource);
	ShaderStage fragment(GL_FRAGMENT_SHADER, fragmentSource);
	programId = glCreateProgram();
	glAttachShader(programId, vertex.id);
	glAttachShader(programId, fragment.id);
	glLinkProgram(programId);

	GLint success;
	glGetProgramiv(programId, GL_LINK_STATUS, &success);
	if (success == GL_FALSE)
	{
		GLsizei log_length = 0;
		GLchar message[1024];
		glGetProgramInfoLog(programId, 1024, &log_length, message);
		glDeleteProgram(programId);
		programId = 0;
		throw std::runtime_error("program linking error : " + std::string(message));
	}

	glDetachShader(programId, vertex.id);
	glDetachShader(programId, fragment.id);


}

Shader::~Shader()
{
	if (programId != 0)
	{
		glDeleteProgram(programId);
	}
}

void Shader::use() const
{
	glUseProgram(programId);
}

void Shader::setMat4(const std::string & name, const glm::mat4& value) const
{
	int location = glGetUniformLocation(programId, name.c_str());
	if (location == -1)
		throw std::runtime_error("Fail to get location (inexistant or optimized)");
	glUniformMatrix4fv(location, 1, GL_FALSE, glm::value_ptr(value));
}

void Shader::setVec3(const std::string & name, const glm::vec3& value) const
{
	int location = glGetUniformLocation(programId, name.c_str());
	if (location == -1)
		throw std::runtime_error("Fail to get location (inexistant or optimized)");
	glUniform3fv(location, 1, glm::value_ptr(value));
}

Shader::ShaderStage::ShaderStage(GLenum type, const std::string& source)
{
	GLuint shaderId = glCreateShader(type);
	const char* src = source.c_str();
	glShaderSource(shaderId, 1, &src, nullptr);
	glCompileShader(shaderId);
	GLint success;
	glGetShaderiv(shaderId, GL_COMPILE_STATUS, &success);
	if (success == GL_FALSE)
	{
		GLsizei log_length = 0;
		GLchar message[1024];
		glGetShaderInfoLog(shaderId, 1024, &log_length, message);
		glDeleteShader(shaderId);
		throw std::runtime_error("shader compilation error : " + std::string(message));
	}

	this->id = shaderId;
}

Shader::ShaderStage::~ShaderStage()
{
	if(this->id != 0)
		glDeleteShader(id);
}
