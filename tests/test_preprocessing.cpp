#include <gtest/gtest.h>
#include <stdexcept>
#include <filesystem>
#include "../include/Preprocessing.hpp"

class PreprocessingFixture : public ::testing::Test {
protected:
	void SetUp() override {
		camera1.setIntrinsics(K, dist);
		if (!camera1.setIntrinsics(K, dist))
			std::cerr << "intrinsics not set" << std::endl;
	}
	void TearDown() override {
	}

	Camera camera1;
	cv::Mat K = (cv::Mat_<double>(3, 3) <<
		500, 0, 320,
		0, 500, 240,
		0, 0, 1);
	cv::Mat dist = cv::Mat::zeros(cv::Size(5, 1), CV_64F);
};

TEST_F(PreprocessingFixture, TestConstructorWithSizeAndCameraOk)
{
	EXPECT_NO_THROW(Preprocessing(camera1, cv::Size(4, 5)));
}

TEST(Preprocessing, TestConstructorWithIncorrectCamera)
{
	Camera c;
	EXPECT_THROW(Preprocessing(c, cv::Size(4, 5)), std::logic_error);
}

TEST_F(PreprocessingFixture, TestConstructorWithIncorrectSize)
{

	EXPECT_THROW(Preprocessing(camera1, cv::Size(-4, 5)), std::invalid_argument);
}

TEST_F(PreprocessingFixture, TestUndistortCorrectFrameSize)
{
	FrameData frame(1,cv::Mat(500, 500, CV_16SC2), std::make_shared<Camera>(camera1));
	
	Preprocessing prep(camera1, cv::Size(500, 500));
	EXPECT_NO_THROW(prep.undistort(frame));

}

TEST_F(PreprocessingFixture, TestUndistortInCorrectFrameSize)
{
	FrameData frame(1, cv::Mat(400, 500, CV_16SC2), std::make_shared<Camera>(camera1));

	Preprocessing prep(camera1, cv::Size(500, 500));
	EXPECT_THROW(prep.undistort(frame), std::invalid_argument);

}