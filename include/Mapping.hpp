#pragma once
#include "DoubleFrameData.hpp"
#include <unordered_set>


class Mapping {
private:
	static constexpr double kMinParallaxDeg = 3.0;
	static constexpr double kMinMedianParallaxDeg = 3.8;
	static constexpr double kMinDepthSpread = 1.2; // p90/p10 minimal des profondeurs initiales
	static constexpr double kMaxReprojectionError = 2.0;
	cv::Mat descriptors3D;
	std::size_t kMinInitialPoints = 50;

	std::vector<cv::Point3f> map3D;

	double kMaxKnownDistance = 50.0; // distance de Hamming
	struct PointStats { int visible = 0; int found = 0; };
	std::vector<PointStats> stats;
	static constexpr int kProbationViews = 10;
	static constexpr int kMinFound = 3;

	std::vector<cv::Vec3b> colors3D; // RGB

	void triangulate(const DoubleFrameData& pair,
		std::vector<cv::Point3f>& points, cv::Mat& descriptors,
		std::vector<cv::Vec3b>& colors,
		std::vector<double>& parallaxs);

	bool hasEnoughDepthSpread(const std::vector<cv::Point3f>& points,
		const FrameData& reference) const;

	bool isAlreadyMapped(const cv::Mat& descriptor) const;

	cv::Matx34d computeProjection(const FrameData& frame);

	cv::Point3d cameraCenter(const FrameData& frame);

	double computeParallax(const cv::Point3d& point,
		const cv::Point3d& center1, const cv::Point3d& center2);

	bool isReprojectionValid(const cv::Point3d& point,
		const cv::Matx34d& projection, const cv::Point2d& pixel);

public:
	Mapping();

	int expand(const DoubleFrameData& pair, const std::unordered_set<int>& alreadyTrackedIndices = {});

	bool initialized(DoubleFrameData& doubleFrameData);

	bool isInitialized() const;

	int cull(const FrameData& frame, const std::vector<int>& inlierMapIndices);
	const std::vector<cv::Point3f>& getMap() const;
	const cv::Mat& getDescriptors() const;

	const std::vector<cv::Vec3b>& getColors() const;
};