#include <gtest/gtest.h>
#include <opencv2/opencv.hpp>
#include <algorithm>
#include <cmath>
#include <memory>
#include <unordered_set>
#include <vector>
#include "../include/Mapping.hpp"

namespace {

    constexpr int kPointCount = 100;
    constexpr double kBaseline = 0.12;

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

    // The scene uses arbitrary map units, not meters. Its depths lie inside
    // Mapping's accepted interval (0.01, 2.0] by default.
    std::vector<cv::Point3d> makeScene(double minDepth = 0.7, double maxDepth = 1.4)
    {
        cv::RNG rng(42);
        std::vector<cv::Point3d> points;
        for (int i = 0; i < kPointCount; ++i)
        {
            const double x = rng.uniform(-0.12, 0.22);
            const double y = rng.uniform(-0.18, 0.18);
            // Stratified depths ensure the p90/p10 ratio is reproducible.
            const double z = minDepth + (maxDepth - minDepth) * i / (kPointCount - 1);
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
        const cv::Point3d& cameraPosition,
        const std::vector<cv::Point3d>& scene = makeScene())
    {
        auto frame = makeEmptyFrame(id, camera);
        // globalPose is T_wc; it must agree with the synthetic observations.
        frame->globalPose.at<double>(0, 3) = cameraPosition.x;
        frame->globalPose.at<double>(1, 3) = cameraPosition.y;
        frame->globalPose.at<double>(2, 3) = cameraPosition.z;

        for (const auto& point : scene)
        {
            const cv::Point3d p = point - cameraPosition;
            const float u = static_cast<float>(500.0 * p.x / p.z + 320.0);
            const float v = static_cast<float>(500.0 * p.y / p.z + 240.0);
            frame->keypoints.emplace_back(cv::Point2f(u, v), 31.0f);
        }
        frame->descriptors = makeDescriptors();
        return frame;
    }

    void addMatches(DoubleFrameData& pair, int count = kPointCount)
    {
        for (int i = 0; i < count; ++i)
            pair.matches.emplace_back(i, i, 0.0f);
    }

    void makeColorImage(FrameData& frame)
    {
        frame.image = cv::Mat(frame.image.size(), CV_8UC3);
        for (int y = 0; y < frame.image.rows; ++y)
            for (int x = 0; x < frame.image.cols; ++x)
                frame.image.at<cv::Vec3b>(y, x) = cv::Vec3b(
                    static_cast<uchar>((x + y) % 256),
                    static_cast<uchar>(x % 256),
                    static_cast<uchar>(y % 256));
    }

    cv::Vec3b expectedColor(const FrameData& frame, int keypointIndex)
    {
        const cv::Point2f p = frame.keypoints.at(keypointIndex).pt;
        const auto bgr = frame.image.at<cv::Vec3b>(cvRound(p.y), cvRound(p.x));
        return cv::Vec3b(bgr[2], bgr[1], bgr[0]);
    }

    void expectConsistentMap(const Mapping& mapping, int expectedCount)
    {
        EXPECT_EQ(mapping.getMap().size(), static_cast<std::size_t>(expectedCount));
        EXPECT_EQ(mapping.getDescriptors().rows, expectedCount);
        EXPECT_EQ(mapping.getColors().size(), static_cast<std::size_t>(expectedCount));
    }

} // namespace

TEST(MappingTest, MappingIsOkay)
{
    auto camera = makeCalibratedCamera();
    auto previous = makeFrame(0, camera, { 0.0, 0.0, 0.0 });
    auto current = makeFrame(1, camera, { kBaseline, 0.0, 0.0 });
    DoubleFrameData pair(previous, current);
    addMatches(pair);

    Mapping mapping;
    EXPECT_FALSE(mapping.isInitialized());
    ASSERT_TRUE(mapping.initialized(pair));
    EXPECT_TRUE(mapping.isInitialized());
    expectConsistentMap(mapping, kPointCount);

    const auto scene = makeScene();
    const auto& map = mapping.getMap();
    ASSERT_EQ(map.size(), scene.size());
    for (std::size_t i = 0; i < map.size(); ++i)
        EXPECT_LT(cv::norm(map[i] - cv::Point3f(scene[i])), 0.005);
}

TEST(MappingTest, RejectsPointsWithoutParallax)
{
    auto camera = makeCalibratedCamera();
    DoubleFrameData pair(makeFrame(0, camera, { 0, 0, 0 }),
        makeFrame(1, camera, { 0, 0, 0 }));
    addMatches(pair);
    Mapping mapping;

    EXPECT_FALSE(mapping.initialized(pair));
    EXPECT_FALSE(mapping.isInitialized());
    expectConsistentMap(mapping, 0);
}

TEST(MappingTest, RejectsPointsWithInsufficientParallax)
{
    auto camera = makeCalibratedCamera();
    // Even the nearest point has less than three degrees of parallax.
    DoubleFrameData pair(makeFrame(0, camera, { 0, 0, 0 }),
        makeFrame(1, camera, { 0.02, 0, 0 }));
    addMatches(pair);
    Mapping mapping;

    EXPECT_FALSE(mapping.initialized(pair));
    expectConsistentMap(mapping, 0);
}

TEST(MappingTest, RejectsInitializationWithInsufficientMedianParallax)
{
    auto camera = makeCalibratedCamera();
    const auto scene = makeScene(0.85, 1.10);
    const cv::Point3d center(0.062, 0, 0);
    // Verify that the synthetic scene isolates the median criterion:
    // all individual angles exceed 3 degrees, but the median is below 3.8.
    std::vector<double> angles;
    for (const auto& point : scene)
    {
        const cv::Point3d ray = point - center;
        const double cosine = point.dot(ray) / (cv::norm(point) * cv::norm(ray));
        const double angle = std::acos(std::clamp(cosine, -1.0, 1.0)) * 180.0 / CV_PI;
        ASSERT_GT(angle, 3.0);
        angles.push_back(angle);
    }
    std::sort(angles.begin(), angles.end());
    ASSERT_LT(angles[angles.size() / 2], 3.8);
    ASSERT_GE(scene[90].z / scene[10].z, 1.2);

    DoubleFrameData pair(makeFrame(0, camera, { 0, 0, 0 }, scene),
        makeFrame(1, camera, center, scene));
    addMatches(pair);
    Mapping mapping;
    EXPECT_FALSE(mapping.initialized(pair));
    expectConsistentMap(mapping, 0);
}

TEST(MappingTest, RejectsInitializationWithInsufficientDepthSpread)
{
    auto camera = makeCalibratedCamera();
    // High parallax, good reprojection, but p90 / p10 < 1.2.
    const auto scene = makeScene(1.0, 1.05);
    DoubleFrameData pair(makeFrame(0, camera, { 0, 0, 0 }, scene),
        makeFrame(1, camera, { kBaseline, 0, 0 }, scene));
    addMatches(pair);
    Mapping mapping;

    EXPECT_FALSE(mapping.initialized(pair));
    expectConsistentMap(mapping, 0);
}

TEST(MappingTest, RejectsPointsBeyondMaximumDepth)
{
    auto camera = makeCalibratedCamera();
    // Parallax and depth spread are sufficient, but every depth exceeds 2.
    const auto scene = makeScene(2.2, 3.0);
    DoubleFrameData pair(makeFrame(0, camera, { 0, 0, 0 }, scene),
        makeFrame(1, camera, { 0.3, 0, 0 }, scene));
    addMatches(pair);
    Mapping mapping;

    EXPECT_FALSE(mapping.initialized(pair));
    expectConsistentMap(mapping, 0);
}

TEST(MappingTest, RejectsPointsWithLargeReprojectionError)
{
    auto camera = makeCalibratedCamera();
    auto previous = makeFrame(0, camera, { 0, 0, 0 });
    auto current = makeFrame(1, camera, { kBaseline, 0, 0 });
    for (int i = 0; i < 10; ++i)
        current->keypoints[i].pt.y += 40;

    DoubleFrameData pair(previous, current);
    addMatches(pair);
    Mapping mapping;
    ASSERT_TRUE(mapping.initialized(pair));
    expectConsistentMap(mapping, kPointCount - 10);
}

TEST(MappingTest, StoresOneDescriptorPerPoint)
{
    auto camera = makeCalibratedCamera();
    auto previous = makeFrame(0, camera, { 0, 0, 0 });
    auto current = makeFrame(1, camera, { kBaseline, 0, 0 });
    makeColorImage(*current);

    for (int i = 0; i < 10; ++i)
        current->keypoints[i].pt.y += 40;

    DoubleFrameData pair(previous, current);
    addMatches(pair);
    Mapping mapping;
    ASSERT_TRUE(mapping.initialized(pair));

    expectConsistentMap(mapping, kPointCount - 10);
    const auto& descriptors = mapping.getDescriptors();
    const auto& colors = mapping.getColors();
    ASSERT_EQ(descriptors.rows, kPointCount - 10);
    ASSERT_EQ(colors.size(), static_cast<std::size_t>(descriptors.rows));
    const auto scene = makeScene();

    // Rejected points must not shift descriptor or color association.
    ASSERT_EQ(mapping.getMap().size(), static_cast<std::size_t>(descriptors.rows));
    for (int i = 0; i < descriptors.rows; ++i)
    {
        EXPECT_LT(cv::norm(mapping.getMap()[i] - cv::Point3f(scene[i + 10])), 0.005);
        EXPECT_DOUBLE_EQ(cv::norm(descriptors.row(i), current->descriptors.row(i + 10),
            cv::NORM_HAMMING), 0.0);
        const auto expected = expectedColor(*current, i + 10);
        for (int channel = 0; channel < 3; ++channel)
            EXPECT_EQ(colors[i][channel], expected[channel]);
    }
}

TEST(MappingTest, UsesWhiteColorForGrayscaleImages)
{
    auto camera = makeCalibratedCamera();
    DoubleFrameData pair(makeFrame(0, camera, { 0, 0, 0 }),
        makeFrame(1, camera, { kBaseline, 0, 0 }));
    addMatches(pair);
    Mapping mapping;
    ASSERT_TRUE(mapping.initialized(pair));
    ASSERT_EQ(mapping.getColors().size(), static_cast<std::size_t>(kPointCount));
    for (const auto& color : mapping.getColors())
        for (int channel = 0; channel < 3; ++channel)
            EXPECT_EQ(color[channel], 255);
}

TEST(MappingTest, DoesNotInitializeWithTooFewPoints)
{
    auto camera = makeCalibratedCamera();
    DoubleFrameData pair(makeFrame(0, camera, { 0, 0, 0 }),
        makeFrame(1, camera, { kBaseline, 0, 0 }));
    // Sample the whole scene rather than only the closest points.
    for (int i = 0; i < kPointCount; i += 3)
        pair.matches.emplace_back(i, i, 0.0f);
    Mapping mapping;
    EXPECT_FALSE(mapping.initialized(pair));
    EXPECT_FALSE(mapping.isInitialized());
    expectConsistentMap(mapping, 0);
}

TEST(MappingTest, InitializesOnlyOnce)
{
    auto camera = makeCalibratedCamera();
    DoubleFrameData pair(makeFrame(0, camera, { 0, 0, 0 }),
        makeFrame(1, camera, { kBaseline, 0, 0 }));
    addMatches(pair);
    Mapping mapping;
    ASSERT_TRUE(mapping.initialized(pair));
    EXPECT_FALSE(mapping.initialized(pair));
    expectConsistentMap(mapping, kPointCount);
}

TEST(MappingTest, ExpandAddsOnlyNewPoints)
{
    auto camera = makeCalibratedCamera();
    auto first = makeFrame(0, camera, { 0, 0, 0 });
    auto second = makeFrame(1, camera, { kBaseline, 0, 0 });
    auto third = makeFrame(2, camera, { 2 * kBaseline, 0, 0 });
    DoubleFrameData initPair(first, second);
    addMatches(initPair, 60);
    DoubleFrameData nextPair(second, third);
    addMatches(nextPair);

    Mapping mapping;
    ASSERT_TRUE(mapping.initialized(initPair));
    EXPECT_EQ(mapping.expand(nextPair), 40);
    expectConsistentMap(mapping, kPointCount);
    EXPECT_EQ(mapping.expand(nextPair), 0);
    ASSERT_EQ(mapping.getMap().size(), static_cast<std::size_t>(kPointCount));

    const auto scene = makeScene();
    for (int i = 60; i < kPointCount; ++i)
        EXPECT_LT(cv::norm(mapping.getMap()[i] - cv::Point3f(scene[i])), 0.005);
}

TEST(MappingTest, ExpandSkipsAlreadyTrackedKeypoints)
{
    auto camera = makeCalibratedCamera();
    auto first = makeFrame(0, camera, { 0, 0, 0 });
    auto second = makeFrame(1, camera, { kBaseline, 0, 0 });
    auto third = makeFrame(2, camera, { 2 * kBaseline, 0, 0 });
    DoubleFrameData initPair(first, second);
    addMatches(initPair, 60);

    // Reverse the current frame's feature order so queryIdx and trainIdx differ.
    // The test will fail if expand accidentally filters queryIdx instead of trainIdx.
    std::reverse(third->keypoints.begin(), third->keypoints.end());
    cv::Mat reversedDescriptors;
    cv::flip(third->descriptors, reversedDescriptors, 0);
    third->descriptors = reversedDescriptors;

    DoubleFrameData nextPair(second, third);
    for (int i = 0; i < kPointCount; ++i)
        nextPair.matches.emplace_back(i, kPointCount - 1 - i, 0.0f);

    std::unordered_set<int> alreadyTracked;
    // These are current-frame keypoint indices (trainIdx), not map indices.
    for (int i = 60; i < 70; ++i)
        alreadyTracked.insert(kPointCount - 1 - i);

    Mapping mapping;
    ASSERT_TRUE(mapping.initialized(initPair));
    EXPECT_EQ(mapping.expand(nextPair, alreadyTracked), 30);
    expectConsistentMap(mapping, 90);
    ASSERT_EQ(mapping.getDescriptors().rows, 90);
    for (int i = 60; i < 90; ++i)
        EXPECT_DOUBLE_EQ(cv::norm(mapping.getDescriptors().row(i),
            third->descriptors.row(kPointCount - 1 - (i + 10)), cv::NORM_HAMMING), 0.0);
}

TEST(MappingTest, ExpandDoesNothingBeforeInitialization)
{
    auto camera = makeCalibratedCamera();
    DoubleFrameData pair(makeFrame(0, camera, { 0, 0, 0 }),
        makeFrame(1, camera, { kBaseline, 0, 0 }));
    addMatches(pair); // Nonempty matches: failure must be due to initialization.
    Mapping mapping;
    EXPECT_EQ(mapping.expand(pair), 0);
    expectConsistentMap(mapping, 0);
}

TEST(MappingTest, CullRemovesUnreliablePointsAndPreservesAssociations)
{
    auto camera = makeCalibratedCamera();
    auto first = makeFrame(0, camera, { 0, 0, 0 });
    auto second = makeFrame(1, camera, { kBaseline, 0, 0 });
    auto third = makeFrame(2, camera, { 2 * kBaseline, 0, 0 });
    makeColorImage(*second);
    makeColorImage(*third);

    DoubleFrameData initPair(first, second);
    addMatches(initPair, 60);
    DoubleFrameData nextPair(second, third);
    addMatches(nextPair);

    Mapping mapping;
    ASSERT_TRUE(mapping.initialized(initPair));
    ASSERT_EQ(mapping.expand(nextPair), 40);
    ASSERT_EQ(mapping.getMap().size(), static_cast<std::size_t>(kPointCount));
    ASSERT_EQ(mapping.getDescriptors().rows, kPointCount);
    ASSERT_EQ(mapping.getColors().size(), static_cast<std::size_t>(kPointCount));

    const auto oldPoints = mapping.getMap();
    const auto oldDescriptors = mapping.getDescriptors().clone();
    const auto oldColors = mapping.getColors();

    // An off-screen point must not count as a visible observation.
    auto offscreen = makeEmptyFrame(3, camera);
    offscreen->globalPose.at<double>(0, 3) = 10.0;
    for (int view = 0; view < 10; ++view)
    {
        offscreen->id = 3 + view;
        ASSERT_EQ(mapping.cull(*offscreen, {}), 0);
    }
    auto visible = makeEmptyFrame(13, camera);
    visible->globalPose = third->globalPose.clone();

    // Every odd new point is found in exactly three of ten visible views.
    // Even new points are never found, and must be removed after view 10.
    std::vector<int> reliable;
    for (int i = 61; i < kPointCount; i += 2)
        reliable.push_back(i);

    for (int view = 0; view < 9; ++view)
    {
        const std::vector<int> inliers = view < 3 ? reliable : std::vector<int>{};
        visible->id = 13 + view;
        ASSERT_EQ(mapping.cull(*visible, inliers), 0);
    }
    visible->id = 22;
    ASSERT_EQ(mapping.cull(*visible, {}), 20);
    ASSERT_EQ(mapping.getMap().size(), 80u);
    ASSERT_EQ(mapping.getDescriptors().rows, 80);
    ASSERT_EQ(mapping.getColors().size(), 80u);

    // Use the pre-culling indices to verify every surviving association.
    int newIndex = 0;
    for (int oldIndex = 0; oldIndex < kPointCount; ++oldIndex)
    {
        if (oldIndex >= 60 && oldIndex % 2 == 0)
            continue;
        EXPECT_LT(cv::norm(mapping.getMap()[newIndex] - oldPoints[oldIndex]), 1e-6);
        EXPECT_DOUBLE_EQ(cv::norm(mapping.getDescriptors().row(newIndex),
            oldDescriptors.row(oldIndex), cv::NORM_HAMMING), 0.0);
        for (int channel = 0; channel < 3; ++channel)
            EXPECT_EQ(mapping.getColors()[newIndex][channel], oldColors[oldIndex][channel]);
        ++newIndex;
    }
    // Reliable points stay mapped after the indices have been compacted.
    visible->id = 23;
    EXPECT_EQ(mapping.cull(*visible, {}), 0);
    expectConsistentMap(mapping, 80);
}
