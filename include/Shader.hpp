/**
 * @file Shader.hpp
 * @brief Declaration of the Shader class wrapping an OpenGL shader program.
 */

#pragma once
#include <glad/glad.h>
#include <string>
#include <glm/glm.hpp>

 /**
  * @class Shader
  * @brief RAII wrapper around an OpenGL shader program (vertex + fragment stages).
  *
  * The constructor compiles both stages from GLSL source code and links them into
  * a program. The program is released automatically on destruction. The class owns
  * a unique OpenGL resource, so it is non-copyable.
  *
  * @note An active OpenGL context must exist when a Shader is created, used or destroyed.
  */
class Shader {
private:
	GLuint programId = 0; ///< OpenGL program object name (0 if no valid program is held).

	/**
	 * @struct ShaderStage
	 * @brief RAII wrapper around a single compiled shader object (vertex or fragment).
	 *
	 * The shader object is deleted on destruction, which is safe once the program
	 * has been linked. Non-copyable since it owns a unique OpenGL resource.
	 */
	struct ShaderStage
	{
		GLuint id = 0; ///< OpenGL shader object name.

		/**
		 * @brief Compiles a shader stage from GLSL source code.
		 * @param type Shader stage type (e.g. GL_VERTEX_SHADER, GL_FRAGMENT_SHADER).
		 * @param source GLSL source code of the stage.
		 * @throws std::runtime_error If the compilation fails (message contains the OpenGL info log).
		 */
		ShaderStage(GLenum type, const std::string& source);

		/**
		 * @brief Deletes the underlying shader object.
		 */
		~ShaderStage();

		ShaderStage(const ShaderStage&) = delete;
		ShaderStage& operator=(const ShaderStage&) = delete;
	};

public:
	/**
	 * @brief Compiles both stages and links them into a shader program.
	 * @param vertexSource GLSL source code of the vertex shader.
	 * @param fragmentSource GLSL source code of the fragment shader.
	 * @throws std::runtime_error If a stage fails to compile or if the program fails to link
	 *         (message contains the OpenGL info log).
	 */
	Shader(const std::string& vertexSource, const std::string& fragmentSource);

	Shader(const Shader&) = delete;

	/**
	 * @brief Deletes the OpenGL program object.
	 */
	~Shader();

	/**
	 * @brief Binds the program as the current rendering program (glUseProgram).
	 */
	void use() const;

	/**
	 * @brief Sets a mat4 uniform of the program.
	 *
	 * The program must be currently bound (see use()), since glUniform* targets the active program.
	 *
	 * @param name Name of the uniform in the GLSL source.
	 * @param value 4x4 matrix to upload (column-major, no transposition).
	 * @throws std::runtime_error If the uniform does not exist or has been optimized out by the GLSL compiler.
	 */
	void setMat4(const std::string& name, const glm::mat4& value) const;

	/**
	 * @brief Sets a vec3 uniform of the program.
	 *
	 * The program must be currently bound (see use()), since glUniform* targets the active program.
	 *
	 * @param name Name of the uniform in the GLSL source.
	 * @param value 3D vector to upload.
	 * @throws std::runtime_error If the uniform does not exist or has been optimized out by the GLSL compiler.
	 */
	void setVec3(const std::string& name, const glm::vec3& value) const;

	/**
	 * @brief Sets a int uniform of the program.
	 *
	 * The program must be currently bound (see use()), since glUniform* targets the active program.
	 *
	 * @param name Name of the uniform in the GLSL source.
	 * @param value int to upload.
	 * @throws std::runtime_error If the uniform does not exist or has been optimized out by the GLSL compiler.
	 */
	void setInt(const std::string& name, const int& value) const;

	Shader& operator=(const Shader&) = delete;
};