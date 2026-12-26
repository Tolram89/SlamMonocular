#include "../include/Mapping.hpp"

Mapping::Mapping()
{
	//TODO
}

bool Mapping::update(DoubleFrameData& doubleFrameData)
{
	//TODO
	return false;
}

const std::vector<cv::Point3f>& Mapping::getMap() const
{
	// TODO: insérer une instruction return ici

	return map3D;
}
