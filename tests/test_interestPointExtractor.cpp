#include <gtest/gtest.h>
#include <stdexcept>
#include "../include/InterestPointExtractor.hpp"

TEST(InterestPointExtractor, ConstructorInvalidParametersThrows)
{
    EXPECT_THROW(InterestPointExtractor(-2, 8, 6, 40), std::invalid_argument);
    EXPECT_THROW(InterestPointExtractor(0, 8, 6, 40), std::invalid_argument);
    EXPECT_THROW(InterestPointExtractor(500, 0, 6, 40), std::invalid_argument);
    EXPECT_THROW(InterestPointExtractor(500, 8, -1, 40), std::invalid_argument);
    EXPECT_THROW(InterestPointExtractor(500, 8, 6, 0), std::invalid_argument);
}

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

}

class InterestPointExtractorFixture : public ::testing::Test {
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

TEST_F(InterestPointExtractorFixture, ExtractEmptyFrameThrows)
{
    InterestPointExtractor point_extractor(500, 8, 6, 40);
    FrameData frame(1, cv::Mat(200, 200, CV_8UC1), std::make_shared<Camera>(camera));
    frame.image.release();
    EXPECT_THROW(point_extractor.extract(frame), std::invalid_argument);
}

TEST_F(InterestPointExtractorFixture, ExtractUniformImageReturnsFalse)
{
    cv::Mat flatGrayImage(480, 640, CV_8UC1, cv::Scalar(128));

    InterestPointExtractor point_extractor(500, 8, 6, 40);
    FrameData frame(1, flatGrayImage, std::make_shared<Camera>(camera));

    EXPECT_FALSE(point_extractor.extract(frame));
    EXPECT_TRUE(frame.keypoints.empty());
    EXPECT_TRUE(frame.descriptors.empty());
}

TEST_F(InterestPointExtractorFixture, ExtractCheckerboardPopulatesKeypointsAndDescriptors)
{
    InterestPointExtractor point_extractor(500, 8, 6, 40);
    FrameData frame(1, makeCheckerboard(600, 20), std::make_shared<Camera>(camera));

    EXPECT_TRUE(point_extractor.extract(frame));
    EXPECT_FALSE(frame.keypoints.empty());
    EXPECT_EQ(frame.descriptors.rows, static_cast<int>(frame.keypoints.size()));
    EXPECT_EQ(frame.descriptors.cols, 32); // ORB binary descriptor size (256 bits)
}

TEST_F(InterestPointExtractorFixture, ExtractRespectsMaxPerCellLimit)
{
    constexpr int gridCols = 4;
    constexpr int gridRows = 4;
    constexpr int maxPerCell = 2;

    InterestPointExtractor point_extractor(1000, gridCols, gridRows, maxPerCell);
    FrameData frame(1, makeCheckerboard(600, 20), std::make_shared<Camera>(camera));

    EXPECT_TRUE(point_extractor.extract(frame));
    EXPECT_LE(static_cast<int>(frame.keypoints.size()), gridCols * gridRows * maxPerCell);
    EXPECT_EQ(frame.descriptors.rows, static_cast<int>(frame.keypoints.size()));
}
