#pragma once
#include "DoubleFrameData.hpp"

class Mapping {
private:
	static constexpr double kMinParallaxDeg = 1.5;
	static constexpr double kMaxReprojectionError = 2.0; // pixels
	cv::Mat descriptors3D; 
	static constexpr std::size_t kMinInitialPoints = 50;

	std::vector<cv::Point3f> map3D;

	static constexpr double kMaxKnownDistance = 50.0; // distance de Hamming

	static void triangulate(const DoubleFrameData& pair,
		std::vector<cv::Point3f>& points, cv::Mat& descriptors);
	bool isAlreadyMapped(const cv::Mat& descriptor) const;

	static cv::Matx34d computeProjection(const FrameData& frame);

	static cv::Point3d cameraCenter(const FrameData& frame);

	static bool hasEnoughParallax(const cv::Point3d& point,
		const cv::Point3d& center1, const cv::Point3d& center2);

	static bool isReprojectionValid(const cv::Point3d& point,
		const cv::Matx34d& projection, const cv::Point2d& pixel);

public:
	Mapping();

	int expand(const DoubleFrameData& pair);
	bool update(DoubleFrameData& doubleFrameData);

	bool isInitialized() const;

	const std::vector<cv::Point3f>& getMap() const;
	const cv::Mat& getDescriptors() const;
};