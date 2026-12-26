#include <gtest/gtest.h>
#include "../include/Mapping.hpp"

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

TEST(MappingTest, MappingIsOkay)
{
	auto camera = makeCalibratedCamera();
	auto previous = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
	auto current = makeFrame(1, camera, { 0.3, 0.0, 0.0 });

	DoubleFrameData pair(previous, current);
	Mapping mapping;
	current->globalPose.at<double>(0, 3) = 0.3;
	for (int i = 0; i < kPointCount; ++i)
	{
		pair.matches.emplace_back(i, i, 0.0f); // queryIdx, trainIdx, distance
	}
	EXPECT_TRUE(mapping.update(pair));
	ASSERT_EQ(mapping.getMap().size(), kPointCount);
	auto scene = makeScene();
	auto map = mapping.getMap();
	for(size_t i = 0; i < map.size(); ++i)
	{
		EXPECT_LT( cv::norm(map[i] -  cv::Point3f(scene[i])),0.005);
	}
}

TEST(MappingTest, RejectsPointsWithoutParallax)
{
	auto camera = makeCalibratedCamera();
	auto previous = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
	auto current = makeFrame(1, camera, { 0.0, 0.0, 0.0 });

	DoubleFrameData pair(previous, current);
	Mapping mapping;
	for (int i = 0; i < kPointCount; ++i)
	{
		pair.matches.emplace_back(i, i, 0.0f); // queryIdx, trainIdx, distance
	}
	EXPECT_FALSE(mapping.update(pair));
	EXPECT_TRUE(mapping.getMap().empty());
}

TEST(MappingTest, RejectsPointsWithLargeReprojectionError)
{

	auto camera = makeCalibratedCamera();
	auto previous = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
	auto current = makeFrame(1, camera, { 0.3, 0.0, 0.0 });
	for (int i = 0; i < 10; ++i)
	{
		current->keypoints[i].pt.y += 40;
	}
	DoubleFrameData pair(previous, current);
	Mapping mapping;
	current->globalPose.at<double>(0, 3) = 0.3;
	for (int i = 0; i < kPointCount; ++i)
	{
		pair.matches.emplace_back(i, i, 0.0f); // queryIdx, trainIdx, distance
	}
	EXPECT_TRUE(mapping.update(pair));
	EXPECT_EQ(mapping.getMap().size(), kPointCount - 10);
}

TEST(MappingTest, StoresOneDescriptorPerPoint)
{
	auto camera = makeCalibratedCamera();
	auto previous = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
	auto current = makeFrame(1, camera, { 0.3, 0.0, 0.0 });
	current->globalPose.at<double>(0, 3) = 0.3;

	for (int i = 0; i < 10; ++i)
	{
		current->keypoints[i].pt.y += 40;
	}

	DoubleFrameData pair(previous, current);
	for (int i = 0; i < kPointCount; ++i)
	{
		pair.matches.emplace_back(i, i, 0.0f);
	}

	Mapping mapping;
	ASSERT_TRUE(mapping.update(pair));

	const cv::Mat& descriptors = mapping.getDescriptors();
	ASSERT_EQ(mapping.getMap().size(), kPointCount - 10);
	ASSERT_EQ(descriptors.rows, kPointCount - 10);

	for (int i = 0; i < descriptors.rows; ++i)
	{
		EXPECT_EQ(cv::norm(descriptors.row(i), current->descriptors.row(i + 10), cv::NORM_HAMMING), 0.0);
	}
}

TEST(MappingTest, DoesNotInitializeWithTooFewPoints)
{
	auto camera = makeCalibratedCamera();
	auto previous = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
	auto current = makeFrame(1, camera, { 0.3, 0.0, 0.0 });
	current->globalPose.at<double>(0, 3) = 0.3;

	DoubleFrameData pair(previous, current);
	for (int i = 0; i < 30; ++i)
		pair.matches.emplace_back(i, i, 0.0f);

	Mapping mapping;
	EXPECT_FALSE(mapping.update(pair));
	EXPECT_TRUE(mapping.getMap().empty());
	EXPECT_TRUE(mapping.getDescriptors().empty());
}

TEST(MappingTest, InitializesOnlyOnce)
{
	auto camera = makeCalibratedCamera();
	auto previous = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
	auto current = makeFrame(1, camera, { 0.3, 0.0, 0.0 });
	current->globalPose.at<double>(0, 3) = 0.3;

	DoubleFrameData pair(previous, current);
	for (int i = 0; i < kPointCount; ++i)
		pair.matches.emplace_back(i, i, 0.0f);

	Mapping mapping;
	ASSERT_TRUE(mapping.update(pair));
	EXPECT_FALSE(mapping.update(pair));
	EXPECT_EQ(mapping.getMap().size(), kPointCount);
	EXPECT_EQ(mapping.getDescriptors().rows, kPointCount);
}

TEST(MappingTest, ExpandAddsOnlyNewPoints)
{
	auto camera = makeCalibratedCamera();
	auto first = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
	auto second = makeFrame(1, camera, { 0.3, 0.0, 0.0 });
	auto third = makeFrame(2, camera, { 0.6, 0.0, 0.0 });
	second->globalPose.at<double>(0, 3) = 0.3;
	third->globalPose.at<double>(0, 3) = 0.6;

	DoubleFrameData initPair(first, second);
	for (int i = 0; i < 60; ++i)
		initPair.matches.emplace_back(i, i, 0.0f);
	DoubleFrameData nextPair(second, third);
	for (int i = 0; i < kPointCount; ++i)
		nextPair.matches.emplace_back(i, i, 0.0f);

	Mapping mapping;
	ASSERT_TRUE(mapping.update(initPair));
	EXPECT_EQ(mapping.expand(nextPair), 40);
	ASSERT_EQ(mapping.getMap().size(), kPointCount);
	EXPECT_EQ(mapping.getDescriptors().rows, kPointCount);

	const auto scene = makeScene();
	for (int i = 60; i < kPointCount; ++i)
		EXPECT_LT(cv::norm(mapping.getMap()[i] - cv::Point3f(scene[i])), 0.005);
}

TEST(MappingTest, ExpandDoesNothingBeforeInitialization)
{
	auto camera = makeCalibratedCamera();
	DoubleFrameData pair(makeFrame(0, camera, { 0.0, 0.0, 0.0 }),
		makeFrame(1, camera, { 0.3, 0.0, 0.0 }));
	Mapping mapping;
	EXPECT_EQ(mapping.expand(pair), 0);
	EXPECT_TRUE(mapping.getMap().empty());
}