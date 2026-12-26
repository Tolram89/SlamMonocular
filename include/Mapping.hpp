#pragma once
#include "DoubleFrameData.hpp"

class Mapping {
private:
	std::vector<cv::Point3f> map3D;
public:
	Mapping();

	bool update(DoubleFrameData& doubleFrameData);
	const std::vector<cv::Point3f>& getMap() const;

};