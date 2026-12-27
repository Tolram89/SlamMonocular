#pragma once
#include "DoubleFrameData.hpp"

class Mapping {
private:
	double kMinParallaxDeg = 1.0;
	double kMaxReprojectionError = 2.0;
	cv::Mat descriptors3D; 
	std::size_t kMinInitialPoints = 100;

	std::vector<cv::Point3f> map3D;

	double kMaxKnownDistance = 50.0; // distance de Hamming

	void triangulate(const DoubleFrameData& pair,
		std::vector<cv::Point3f>& points, cv::Mat& descriptors);
	bool isAlreadyMapped(const cv::Mat& descriptor) const;

	cv::Matx34d computeProjection(const FrameData& frame);

	cv::Point3d cameraCenter(const FrameData& frame);

	bool hasEnoughParallax(const cv::Point3d& point,
		const cv::Point3d& center1, const cv::Point3d& center2);

	bool isReprojectionValid(const cv::Point3d& point,
		const cv::Matx34d& projection, const cv::Point2d& pixel);

public:
	Mapping();

	int expand(const DoubleFrameData& pair);
	bool update(DoubleFrameData& doubleFrameData);

	bool isInitialized() const;

	const std::vector<cv::Point3f>& getMap() const;
	const cv::Mat& getDescriptors() const;
};