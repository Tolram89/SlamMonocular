#include "../include/UserInterface.hpp"

UserInterface::UserInterface()
	:controlPanel(ControlPanel()), mapWindow(MapWindow("mapWindow", 600, 600)),
	videoWindow(VideoWindow("videoWindow"))
{}

void UserInterface::showFrame(const FrameData& frame) const
{
	videoWindow.show(frame);
}

void UserInterface::showMap(const std::vector<cv::Point3f>& map3D, const std::vector<cv::Vec3b>& colors, const cv::Matx44f& cameraPose)
{
	mapWindow.render(map3D, colors, cameraPose);
}

UserAction UserInterface::pollAction()
{

#ifdef _WIN32
	// On Windows, the message queue is shared by every window of the thread.
	// cv::pollKey() (called in controlPanel.pollAction()) already pumps and
	// dispatches all pending messages, including those of the GLFW window.
	// Calling glfwPollEvents() here as well would let it consume the keyboard
	// messages of the OpenCV window before pollKey() can read them.	
#else
	//I need to verify but on other platforms, GLFW (X11/Wayland/Cocoa) and OpenCV highgui (GTK/Cocoa)
	// read events from separate sources, so they cannot steal each other's events.
	mapWindow.pollEvents();
#endif
	UserAction action = controlPanel.pollAction();

	if (glfwWindowShouldClose(mapWindow.getWindow()))
		return UserAction::QUIT;
	return action;
}

void UserInterface::close()
{
	mapWindow.close();
	videoWindow.close();
}