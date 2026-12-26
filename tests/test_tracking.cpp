#include <gtest/gtest.h>
#include <opencv2/opencv.hpp>
#include <memory>
#include <vector>
#include "../include/Tracking.hpp"

namespace {

	constexpr int kPointCount = 100;

	std::shared_ptr<Camera> makeCalibratedCamera()
	{
		auto camera = std::make_shared<Camera>();
		cv::Mat K = (cv::Mat_<double>(3, 3) <<
			500, 0, 320,
			0, 500, 240,
			0, 0, 1);
		camera->setIntrinsics(K, cv::Mat::zeros(1, 5, CV_64F));
		return camera;
	}

	std::shared_ptr<FrameData> makeEmptyFrame(int id, std::shared_ptr<const Camera> camera)
	{
		return std::make_shared<FrameData>(id, cv::Mat::zeros(480, 640, CV_8UC1), camera);
	}

	std::vector<cv::Point3d> makeScene()
	{
		cv::RNG rng(42);
		std::vector<cv::Point3d> points;
		for (int i = 0; i < kPointCount; ++i)
		{
			const double x = rng.uniform(-1.5, 1.5);
			const double y = rng.uniform(-1.0, 1.0);
			const double z = rng.uniform(3.0, 8.0);
			points.emplace_back(x, y, z);
		}
		return points;
	}

	cv::Mat makeDescriptors()
	{
		cv::Mat descriptors(kPointCount, 32, CV_8U);
		cv::RNG rng(7);
		rng.fill(descriptors, cv::RNG::UNIFORM, 0, 256);
		return descriptors;
	}

	std::shared_ptr<FrameData> makeFrame(int id, std::shared_ptr<const Camera> camera,
		const cv::Point3d& cameraPosition)
	{
		auto frame = makeEmptyFrame(id, camera);
		for (const auto& point : makeScene())
		{
			const cv::Point3d p = point - cameraPosition;
			const float u = static_cast<float>(500.0 * p.x / p.z + 320.0);
			const float v = static_cast<float>(500.0 * p.y / p.z + 240.0);
			frame->keypoints.emplace_back(cv::Point2f(u, v), 31.0f);
		}
		frame->descriptors = makeDescriptors();
		return frame;
	}

} 

TEST(TrackingTest, ReturnsFalseAndKeepsPoseWithoutDescriptors)
{
	auto camera = makeCalibratedCamera();
	auto previous = makeEmptyFrame(0, camera);
	auto current = makeEmptyFrame(1, camera);
	previous->globalPose.at<double>(0, 3) = 2.0; 

	DoubleFrameData pair(previous, current);
	Tracking tracking;

	EXPECT_FALSE(tracking.estimatePose(pair));
	EXPECT_TRUE(pair.matches.empty());
	ASSERT_EQ(current->globalPose.size(), cv::Size(4, 4));
	EXPECT_DOUBLE_EQ(cv::norm(current->globalPose, previous->globalPose, cv::NORM_INF), 0.0);
}

TEST(TrackingTest, ReturnsFalseAndKeepsPoseWhenCameraDoesNotMove)
{
	auto camera = makeCalibratedCamera();
	auto previous = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
	auto current = makeFrame(1, camera, { 0.0, 0.0, 0.0 });
	previous->globalPose.at<double>(0, 3) = 2.0;

	DoubleFrameData pair(previous, current);
	Tracking tracking;

	EXPECT_FALSE(tracking.estimatePose(pair));
	EXPECT_EQ(pair.matches.size(), kPointCount);
	EXPECT_DOUBLE_EQ(cv::norm(current->globalPose, previous->globalPose, cv::NORM_INF), 0.0);
}

TEST(TrackingTest, MovesPoseToTheRightWhenCameraMovesRight)
{
	auto camera = makeCalibratedCamera();
	auto previous = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
	auto current = makeFrame(1, camera, { 0.3, 0.0, 0.0 });

	DoubleFrameData pair(previous, current);
	Tracking tracking;

	ASSERT_TRUE(tracking.estimatePose(pair));
	EXPECT_NEAR(current->globalPose.at<double>(0, 3), 0.05, 0.005);
	EXPECT_NEAR(current->globalPose.at<double>(1, 3), 0.0, 0.005);
	EXPECT_NEAR(current->globalPose.at<double>(2, 3), 0.0, 0.005);
}

TEST(TrackingTest, RemovesOutlierMatches)
{
	auto camera = makeCalibratedCamera();
	auto previous = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
	auto current = makeFrame(1, camera, { 0.3, 0.0, 0.0 });

	for (int i = 0; i < 10; ++i)
	{
		current->keypoints[i].pt.y += 40;
	}
	DoubleFrameData pair(previous, current);
	Tracking tracking;

	EXPECT_TRUE(tracking.estimatePose(pair));

	for (auto match : pair.matches)
	{

		EXPECT_GE(match.trainIdx, 10);

	}
	EXPECT_GE(pair.matches.size(), 90);

}

TEST(TrackingTest, KeepsOnlyOneMatchPerCurrentKeypoint)
{
	auto camera = makeCalibratedCamera();
	auto previous = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
	auto current = makeFrame(1, camera, { 0.0, 0.0, 0.0 }); //same position so ransac is not launched

	cv::Mat line0 = previous->descriptors.row(0); // Vue sans copie de la ligne 0

	for (int r = 1; r <= 9; ++r)
	{
		line0.copyTo(previous->descriptors.row(r));
	}

	DoubleFrameData pair(previous, current);
	Tracking tracking;

	EXPECT_FALSE(tracking.estimatePose(pair));
	
	std::vector<bool> alreadySeen(current->keypoints.size(), 0);
	
	for (auto match : pair.matches)
	{
		EXPECT_FALSE(alreadySeen.at(match.trainIdx));
		alreadySeen.at(match.trainIdx) = 1;
	}
	EXPECT_GE(pair.matches.size(), 90);

}

TEST(TrackingTest, FindsPoseFromMap)
{
	auto camera = makeCalibratedCamera();
	std::vector<cv::Point3f> map;
	for (const auto& point : makeScene())
		map.emplace_back(point);
	auto frame = makeFrame(1, camera, { 0.3, 0.0, 0.0 });
	Tracking tracking;

	ASSERT_TRUE(tracking.estimatePoseFromMap(*frame, map, makeDescriptors()));
	EXPECT_NEAR(frame->globalPose.at<double>(0, 3), 0.3, 0.005);
	EXPECT_NEAR(frame->globalPose.at<double>(1, 3), 0.0, 0.005);
	EXPECT_NEAR(frame->globalPose.at<double>(2, 3), 0.0, 0.005);
}

TEST(TrackingTest, DoesNotFindPoseWithTooFewMapPoints)
{
	auto camera = makeCalibratedCamera();
	std::vector<cv::Point3f> map;
	for (const auto& point : makeScene())
		map.emplace_back(point);
	map.resize(20);
	auto frame = makeFrame(1, camera, { 0.3, 0.0, 0.0 });
	Tracking tracking;

	EXPECT_FALSE(tracking.estimatePoseFromMap(*frame, map, makeDescriptors().rowRange(0, 20)));
	EXPECT_DOUBLE_EQ(cv::norm(frame->globalPose, cv::Mat::eye(4, 4, CV_64F), cv::NORM_INF), 0.0);
}