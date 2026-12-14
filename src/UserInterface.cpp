#include "../include/UserInterface.hpp"

UserInterface::UserInterface()
	:videoWindow(VideoWindow("videoWindow")), mapWindow(MapWindow("mapWindow", 600,600)),
	controlPanel(ControlPanel())
{}

void UserInterface::showFrame(const FrameData& frame) const
{
	videoWindow.show(frame);
}

void UserInterface::showMap(const std::vector<cv::Point3f>& map3D, const cv::Matx44f& cameraPose)
{
	mapWindow.render(map3D, cameraPose);
}

UserAction UserInterface::pollAction()
{
	UserAction action = controlPanel.pollAction();
	return action;
}

void UserInterface::close()
{
	mapWindow.close();
	videoWindow.close();
}
