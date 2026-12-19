#include "../include/Shader.hpp"
#include <stdexcept>
#include <glm/gtc/type_ptr.hpp> 
#include <sstream>
#include <fstream>




Shader::Shader(const std::string& vertexSource, const std::string& fragmentSource)
{
	// 1. retrieve the vertex/fragment source code from filePath
	std::string vertexCode;
	std::string fragmentCode;
	std::ifstream vShaderFile;
	std::ifstream fShaderFile;
	// ensure ifstream objects can throw exceptions:
	vShaderFile.exceptions(std::ifstream::failbit | std::ifstream::badbit);
	fShaderFile.exceptions(std::ifstream::failbit | std::ifstream::badbit);
	try
	{
		// open files
		
		vShaderFile.open(vertexSource);
		fShaderFile.open(fragmentSource);
		std::stringstream vShaderStream, fShaderStream;
		// read file's buffer contents into streams
		vShaderStream << vShaderFile.rdbuf();
		fShaderStream << fShaderFile.rdbuf();
		// close file handlers
		vShaderFile.close();
		fShaderFile.close();
		// convert stream into string
		vertexCode = vShaderStream.str();
		fragmentCode = fShaderStream.str();
	}
	catch (std::ifstream::failure& e)
	{
		throw std::runtime_error("ERROR::SHADER::FILE_NOT_SUCCESFULLY_READ");
	}
	const char* vShaderCode = vertexCode.c_str();
	const char* fShaderCode = fragmentCode.c_str();

	ShaderStage vertex(GL_VERTEX_SHADER, vShaderCode);
	ShaderStage fragment(GL_FRAGMENT_SHADER, fShaderCode);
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
		throw std::runtime_error("ERROR::SHADER::PROGRAM::LINKING_FAILED : " + std::string(message));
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

void Shader::setInt(const std::string& name, const int& value) const
{
	int location = glGetUniformLocation(programId, name.c_str());
	if (location == -1)
		throw std::runtime_error("Fail to get location (inexistant or optimized)");
	glUniform1i(location, value);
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
		std::string type_string = "";
		if (type == GL_VERTEX_SHADER)
			type_string = "VERTEX";
		else if (type == GL_FRAGMENT_SHADER)
			type_string = "FRAGMENT";
		GLsizei log_length = 0;
		GLchar message[1024];
		glGetShaderInfoLog(shaderId, 1024, &log_length, message);
		glDeleteShader(shaderId);
		throw std::runtime_error("ERROR::SHADER"+ type_string+ "::COMPILATION_FAILED : " + std::string(message));
	}

	this->id = shaderId;
}

Shader::ShaderStage::~ShaderStage()
{
	if(this->id != 0)
		glDeleteShader(id);
}
