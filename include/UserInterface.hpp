/**
 * @file UserInterface.hpp
 * @brief Declaration of the UserInterface facade for the View layer.
 */

#pragma once
#include "ControlPanel.hpp"
#include "MapWindow.hpp"
#include "VideoWindow.hpp"

 /**
  * @class UserInterface
  * @brief Facade coordinating video display, 3D map rendering, and non-blocking user input.
  *
  * Aggregates `ControlPanel`, `MapWindow`, and `VideoWindow` so the controller can
  * drive rendering and poll user actions without coupling to OpenCV HighGUI or
  * GLFW/OpenGL details.
  */
class UserInterface {
private:
	ControlPanel controlPanel; ///< Handles application actions polled from OpenCV input.
	MapWindow mapWindow;       ///< Renders the 3D point cloud and camera pose via GLFW/OpenGL.
	VideoWindow videoWindow;   ///< Displays the current video frame and detected keypoints via OpenCV.

public:
	/**
	 * @brief Constructs the interface and initializes the video window, 3D map window, and control panel.
	 */
	UserInterface();

	/**
	 * @brief Displays the current frame in the video window.
	 * @param frame Frame data containing the image and keypoints to render.
	 */
	void showFrame(const FrameData& frame) const;

	/**
	 * @brief Renders the 3D map and camera pose in the map window.
	 * @param map3D 3D map points in the scene coordinate frame.
	 * @param cameraPose 4x4 camera pose matrix in the OpenCV coordinate frame.
	 */
	void showMap(const std::vector<cv::Point3f>& map3D, const std::vector<cv::Vec3b>& colors, const cv::Matx44f& cameraPose);

	/**
	 * @brief Polls window close state and user actions in a non-blocking manner.
	 * @return The detected `UserAction`, or `UserAction::NONE` if no action occurred.
	 */
	UserAction pollAction();

	/**
	 * @brief Closes the 3D map window and the video window.
	 */
	void close();
};