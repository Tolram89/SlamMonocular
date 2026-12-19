#include <gtest/gtest.h>
#include <stdexcept>
#include "../include/Preprocessing.hpp"

namespace {

	cv::Mat makeCheckerboard(int size, int cellSize) {
		cv::Mat img(size, size, CV_8UC1, cv::Scalar(0));
		for (int y = 0; y < size; ++y) {
			for (int x = 0; x < size; ++x) {
				if (((x / cellSize) + (y / cellSize)) % 2 == 0) {
					img.at<uchar>(y, x) = 255;
				}
			}
		}
		return img;
	}

} // namespace

class PreprocessingFixture : public ::testing::Test {
protected:
	void SetUp() override {
		if (!camera.setIntrinsics(K, dist)) {
			FAIL() << "intrinsics not set";
		}
	}

	Camera camera;
	cv::Mat K = (cv::Mat_<double>(3, 3) <<
		500, 0, 320,
		0, 500, 240,
		0, 0, 1);
	cv::Mat dist = cv::Mat::zeros(cv::Size(5, 1), CV_64F);
};

TEST_F(PreprocessingFixture, ConstructorValid) {
	EXPECT_NO_THROW(Preprocessing(camera, cv::Size(200, 200)));
}

TEST(Preprocessing, ConstructorUncalibratedCameraThrows) {
	Camera uncalibrated;
	EXPECT_THROW(Preprocessing(uncalibrated, cv::Size(200, 200)), std::logic_error);
}

TEST_F(PreprocessingFixture, ConstructorInvalidSizeThrows) {
	EXPECT_THROW(Preprocessing(camera, cv::Size(-4, 5)), std::invalid_argument);
}

TEST_F(PreprocessingFixture, UndistortValidFrameDoesNotThrow) {
	Preprocessing prep(camera, cv::Size(200, 200));
	FrameData frame(1, cv::Mat(200, 200, CV_8UC1), std::make_shared<Camera>(camera));
	EXPECT_NO_THROW(prep.undistort(frame));
}

TEST_F(PreprocessingFixture, UndistortWrongSizeThrows) {
	Preprocessing prep(camera, cv::Size(200, 200));
	FrameData frame(1, cv::Mat(100, 200, CV_8UC1), std::make_shared<Camera>(camera));
	EXPECT_THROW(prep.undistort(frame), std::invalid_argument);
}

TEST_F(PreprocessingFixture, UndistortEmptyFrameThrows) {
	Preprocessing prep(camera, cv::Size(200, 200));
	FrameData frame(1, cv::Mat(200, 200, CV_8UC1), std::make_shared<Camera>(camera));
	frame.image.release();

	EXPECT_THROW(prep.undistort(frame), std::invalid_argument);
}

TEST_F(PreprocessingFixture, UndistortZeroDistortionPreservesGeometry) {
	const int size = 200;
	cv::Mat board = makeCheckerboard(size, 25);
	cv::Mat expected = board.clone();

	Preprocessing prep(camera, cv::Size(size, size));
	FrameData frame(1, board, std::make_shared<Camera>(camera));
	prep.undistort(frame);

	ASSERT_FALSE(frame.image.empty());
	EXPECT_EQ(frame.image.size(), expected.size());
	EXPECT_EQ(frame.image.type(), expected.type());
	EXPECT_EQ(cv::norm(frame.image, expected, cv::NORM_INF), 0.0);
}

TEST(Preprocessing, UndistortNonZeroDistortionChangesPixels) {
	const int size = 200;
	cv::Mat K = (cv::Mat_<double>(3, 3) <<
		200, 0, 100,
		0, 200, 100,
		0, 0, 1);
	cv::Mat dist = (cv::Mat_<double>(1, 5) << -0.4, 0.2, 0.0, 0.0, 0.0);

	Camera distortedCam;
	ASSERT_TRUE(distortedCam.setIntrinsics(K, dist));

	cv::Mat board = makeCheckerboard(size, 25);
	cv::Mat before = board.clone();

	Preprocessing prep(distortedCam, cv::Size(size, size));
	FrameData frame(1, board, std::make_shared<Camera>(distortedCam));
	prep.undistort(frame);

	cv::Mat diff;
	cv::absdiff(before, frame.image, diff);
	EXPECT_GT(cv::countNonZero(diff), 0);
}
