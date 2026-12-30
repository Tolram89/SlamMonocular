#include <gtest/gtest.h>
#include <stdexcept>
#include "../include/FreeCamera.hpp"

namespace {
    constexpr float kInitialZ = 5.0f;
    constexpr float kMovementSpeed = 2.5f;
    constexpr float kTolerance = 1e-3f;

    void expectProjection(const FreeCamera& camera,
        const glm::vec4& worldPoint, const glm::vec4& expected)
    {
        const glm::vec4 projected = camera.getViewMatrix() * worldPoint;
        EXPECT_NEAR(projected.x, expected.x, kTolerance);
        EXPECT_NEAR(projected.y, expected.y, kTolerance);
        EXPECT_NEAR(projected.z, expected.z, kTolerance);
        EXPECT_NEAR(projected.w, expected.w, kTolerance);
    }
} // namespace

TEST(FreeCamera, TestConstructor)
{
    EXPECT_NO_THROW(FreeCamera free(10, -45));
    EXPECT_THROW(FreeCamera notfree(-5, -45), std::invalid_argument);
    EXPECT_THROW(FreeCamera notfree(0, -45), std::invalid_argument);
}

TEST(FreeCamera, TestInitialProjection)
{
    FreeCamera free(10, -30);
    expectProjection(free, glm::vec4(0, 10.0f, kInitialZ, 1),
        glm::vec4(0, 0, 0, 1));
}

TEST(FreeCamera, TestFrontProjection)
{
    FreeCamera free(10, -30);
    const glm::vec4 frontPoint(0, 10.0f + glm::sin(glm::radians(-30.0f)),
        kInitialZ - glm::cos(glm::radians(-30.0f)), 1.0f);
    expectProjection(free, frontPoint, glm::vec4(0, 0, -1, 1));
}

TEST(FreeCamera, TestMoveForwardProjection)
{
    FreeCamera free(10, -30);
    free.moveForward(5);
    const float distance = kMovementSpeed * 5.0f;

    expectProjection(free, glm::vec4(0, 10.0f, kInitialZ - distance, 1),
        glm::vec4(0, 0, 0, 1));
}

TEST(FreeCamera, TestMoveRightProjection)
{
    FreeCamera free(10, -30);
    free.moveRight(5);
    const float distance = kMovementSpeed * 5.0f;

    expectProjection(free, glm::vec4(distance, 10.0f, kInitialZ, 1),
        glm::vec4(0, 0, 0, 1));
}

TEST(FreeCamera, Test360RotationProjection)
{
    FreeCamera free(10, -30);
    free.rotate(360);

    expectProjection(free, glm::vec4(0, 10.0f, kInitialZ, 1),
        glm::vec4(0, 0, 0, 1));
}

TEST(FreeCamera, TestRotationAndMoveProjection)
{
    FreeCamera free(10, -30);
    const float distance = kMovementSpeed * 5.0f;
    free.rotate(-90);
    free.moveForward(5);

    expectProjection(free, glm::vec4(-distance, 10.0f, kInitialZ, 1),
        glm::vec4(0, 0, 0, 1));
}
