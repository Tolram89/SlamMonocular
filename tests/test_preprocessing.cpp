#include <gtest/gtest.h>
#include "../include/Preprocessing.hpp"

TEST(Preprocessing, TestConstructorWithSizeAndCameraOk)
{
	Camera c;
	cv::Mat K = (cv::Mat_<double>(3, 3) <<
		500, 0, 320,
		0, 500, 240,
		0, 0, 1);
	cv::Mat dist = cv::Mat::zeros(cv::Size(5, 1), CV_64F);
	if (!c.setIntrinsics(K, dist))
		std::cerr << "intrinsics not set" << std::endl;

	EXPECT_NO_THROW(Preprocessing(c, cv::Size(4, 5)));
}

TEST(Preprocessing, TestConstructorWithIncorrectCamera)
{
	Camera c;
	EXPECT_THROW(Preprocessing(c, cv::Size(4, 5)), std::logic_error);
}

TEST(Preprocessing, TestConstructorWithIncorrectSize)
{
	Camera c;
	cv::Mat K = (cv::Mat_<double>(3, 3) <<
		500, 0, 320,
		0, 500, 240,
		0, 0, 1);
	cv::Mat dist = cv::Mat::zeros(cv::Size(5, 1), CV_64F);
	if (!c.setIntrinsics(K, dist))
		std::cerr << "intrinsics not set" << std::endl;
	EXPECT_THROW(Preprocessing(c, cv::Size(-4, 5)), std::invalid_argument);
}