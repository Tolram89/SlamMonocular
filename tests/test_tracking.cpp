#include <gtest/gtest.h>
#include <opencv2/opencv.hpp>
#include <memory>
#include <unordered_set>
#include <vector>
#include "../include/Tracking.hpp"

namespace {

    constexpr int kPointCount = 100;
    // With f = 500 px and depths in [3, 8], the smallest displacement
    // is 37.5 px, above the 30 px initialization threshold.
    constexpr double kInitializationMotion = 0.6;
    // All expected matches are inside the 30 px projection search radius.
    constexpr double kProjectionMotion = 0.12;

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
            const double x = rng.uniform(-1.0, 1.0);
            const double y = rng.uniform(-1.0, 1.0);
            const double z = rng.uniform(3.0, 8.0);
            points.emplace_back(x, y, z);
        }
        return points;
    }

    std::vector<cv::Point3f> makeMap()
    {
        std::vector<cv::Point3f> map;
        for (const auto& point : makeScene())
            map.emplace_back(point);
        return map;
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
        // Keep globalPose at identity: Tracking must recover the true pose.
        return frame;
    }

    void expectTranslationX(const FrameData& frame, double x)
    {
        EXPECT_NEAR(frame.globalPose.at<double>(0, 3), x, 0.005);
        EXPECT_NEAR(frame.globalPose.at<double>(1, 3), 0.0, 0.005);
        EXPECT_NEAR(frame.globalPose.at<double>(2, 3), 0.0, 0.005);

        const cv::Mat rotation = frame.globalPose(cv::Rect(0, 0, 3, 3));
        EXPECT_LT(cv::norm(rotation, cv::Mat::eye(3, 3, CV_64F), cv::NORM_INF), 0.005);
    }

    void expectTrackedIndices(const Tracking& tracking, int expectedCount, int firstInlier = 0)
    {
        EXPECT_EQ(tracking.getTrackedCount(), expectedCount);
        const auto& keypointIndices = tracking.getTrackedKeypointIndices();
        const auto& mapIndices = tracking.getTrackedMapIndices();
        ASSERT_EQ(keypointIndices.size(), static_cast<std::size_t>(expectedCount));
        ASSERT_EQ(mapIndices.size(), static_cast<std::size_t>(expectedCount));

        // This fixture uses identical descriptor ordering in the map and frame.
        std::unordered_set<int> uniqueMapIndices;
        for (int index : mapIndices)
        {
            EXPECT_GE(index, firstInlier);
            EXPECT_LT(index, kPointCount);
            EXPECT_TRUE(uniqueMapIndices.insert(index).second);
            EXPECT_EQ(keypointIndices.count(index), 1u);
        }
    }

} // namespace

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
    auto previous = makeFrame(0, camera, { 0, 0, 0 });
    auto current = makeFrame(1, camera, { 0, 0, 0 });
    previous->globalPose.at<double>(0, 3) = 2.0;

    DoubleFrameData pair(previous, current);
    Tracking tracking;
    EXPECT_FALSE(tracking.estimatePose(pair));
    EXPECT_EQ(pair.matches.size(), static_cast<std::size_t>(kPointCount));
    EXPECT_DOUBLE_EQ(cv::norm(current->globalPose, previous->globalPose, cv::NORM_INF), 0.0);
}

TEST(TrackingTest, RejectsMotionBelowMinimumPixelDisplacement)
{
    auto camera = makeCalibratedCamera();
    auto previous = makeFrame(0, camera, { 0, 0, 0 });
    // The largest displacement is 500 * 0.1 / 3 < 30 px.
    auto current = makeFrame(1, camera, { 0.1, 0, 0 });
    previous->globalPose.at<double>(0, 3) = 2.0;

    DoubleFrameData pair(previous, current);
    Tracking tracking;
    EXPECT_FALSE(tracking.estimatePose(pair));
    EXPECT_EQ(pair.matches.size(), static_cast<std::size_t>(kPointCount));
    EXPECT_DOUBLE_EQ(cv::norm(current->globalPose, previous->globalPose, cv::NORM_INF), 0.0);
}

TEST(TrackingTest, MovesPoseToTheRightWhenCameraMovesRight)
{
    auto camera = makeCalibratedCamera();
    auto previous = makeFrame(0, camera, { 0, 0, 0 });
    auto current = makeFrame(1, camera, { kInitializationMotion, 0, 0 });

    DoubleFrameData pair(previous, current);
    Tracking tracking;
    ASSERT_TRUE(tracking.estimatePose(pair));

    // Monocular initialization fixes the translation norm to 0.05.
    // The actual synthetic displacement is not observable in metric units.
    expectTranslationX(*current, 0.05);
    const cv::Mat t = pair.relativePose(cv::Rect(3, 0, 1, 3));
    EXPECT_NEAR(cv::norm(t), 0.05, 0.0001);
}

TEST(TrackingTest, RemovesOutlierMatches)
{
    auto camera = makeCalibratedCamera();
    auto previous = makeFrame(0, camera, { 0, 0, 0 });
    auto current = makeFrame(1, camera, { kInitializationMotion, 0, 0 });

    for (int i = 0; i < 10; ++i)
        current->keypoints[i].pt.y += 40;

    DoubleFrameData pair(previous, current);
    Tracking tracking;
    ASSERT_TRUE(tracking.estimatePose(pair));
    EXPECT_GE(pair.matches.size(), 90u);
    for (const auto& match : pair.matches)
        EXPECT_GE(match.trainIdx, 10);
}

TEST(TrackingTest, KeepsOnlyOneMatchPerCurrentKeypoint)
{
    auto camera = makeCalibratedCamera();
    auto previous = makeFrame(0, camera, { 0, 0, 0 });
    auto current = makeFrame(1, camera, { 0, 0, 0 });

    const cv::Mat line0 = previous->descriptors.row(0);
    for (int r = 1; r <= 9; ++r)
        line0.copyTo(previous->descriptors.row(r));

    DoubleFrameData pair(previous, current);
    Tracking tracking;

    // The matching behavior can now be tested without estimating motion.
    tracking.matchFeatures(pair);
    ASSERT_EQ(pair.matches.size(), 90u);

    std::unordered_set<int> seen;
    for (const auto& match : pair.matches)
    {
        EXPECT_TRUE(seen.insert(match.trainIdx).second);
        EXPECT_GE(match.queryIdx, 10);
        EXPECT_EQ(match.queryIdx, match.trainIdx);
    }
}

TEST(TrackingTest, FindsPoseFromMap)
{
    auto camera = makeCalibratedCamera();
    const auto map = makeMap();
    auto frame = makeFrame(1, camera, { kProjectionMotion, 0, 0 });
    Tracking tracking;

    ASSERT_TRUE(tracking.estimatePoseFromMap(*frame, map, makeDescriptors()));
    expectTranslationX(*frame, kProjectionMotion);
    expectTrackedIndices(tracking, kPointCount);
}

TEST(TrackingTest, FindsPoseFromMapWithDescriptorFallback)
{
    auto camera = makeCalibratedCamera();
    const auto map = makeMap();
    // The corresponding observations are all outside the projection
    // search radius, so descriptor-only matching must recover the pose.
    auto frame = makeFrame(1, camera, { kInitializationMotion, 0, 0 });
    Tracking tracking;

    ASSERT_TRUE(tracking.estimatePoseFromMap(*frame, map, makeDescriptors()));
    expectTranslationX(*frame, kInitializationMotion);
    expectTrackedIndices(tracking, kPointCount);
}

TEST(TrackingTest, ReportsOnlyPnPInliers)
{
    auto camera = makeCalibratedCamera();
    const auto map = makeMap();
    auto frame = makeFrame(1, camera, { kInitializationMotion, 0, 0 });

    // Correct descriptors, incorrect geometric observations.
    for (int i = 0; i < 10; ++i)
        frame->keypoints[i].pt.y += 40;

    Tracking tracking;
    ASSERT_TRUE(tracking.estimatePoseFromMap(*frame, map, makeDescriptors()));
    expectTranslationX(*frame, kInitializationMotion);
    expectTrackedIndices(tracking, kPointCount - 10, 10);
}

TEST(TrackingTest, DoesNotFindPoseWithTooFewMapPoints)
{
    auto camera = makeCalibratedCamera();
    auto map = makeMap();
    map.resize(10);
    auto frame = makeFrame(1, camera, { kProjectionMotion, 0, 0 });
    Tracking tracking;

    // Preserve the one-descriptor-per-map-point invariant.
    const cv::Mat descriptors = makeDescriptors().rowRange(0, 10).clone();
    EXPECT_FALSE(tracking.estimatePoseFromMap(*frame, map, descriptors));
    EXPECT_DOUBLE_EQ(cv::norm(frame->globalPose, cv::Mat::eye(4, 4, CV_64F),
        cv::NORM_INF), 0.0);
    EXPECT_EQ(tracking.getTrackedCount(), 0);
    EXPECT_TRUE(tracking.getTrackedMapIndices().empty());
    EXPECT_TRUE(tracking.getTrackedKeypointIndices().empty());
}
