#include <iostream>
#include <filesystem>
#include <opencv2/opencv.hpp>
#include "../include/VideoStream.hpp"
#include "../include/UserInterface.hpp"
#include "../include/Calibration.hpp"
#include "../include/Preprocessing.hpp"
#include "../include/InterestPointExtractor.hpp"
#include "../include/Tracking.hpp"
#include "../include/Mapping.hpp"

#include <chrono>

int main() {
    try
    {

        UserInterface userInterface;
        std::vector<cv::Point3f> pts;

        // 1. Grille au sol (Y = +1.0m, X de -2m à +2m, Z de 1m à 5m)
        for (float x = -2.0f; x <= 2.0f; x += 0.25f) {
            for (float z = 1.0f; z <= 5.0f; z += 0.25f) {
                pts.emplace_back(x, 1.0f, z);
            }
        }

        // 2. Mur du fond (Z = 5.0m, Y de -1.5m à +1.0m)
        for (float x = -2.0f; x <= 2.0f; x += 0.25f) {
            for (float y = -1.5f; y <= 1.0f; y += 0.25f) {
                pts.emplace_back(x, y, 5.0f);
            }
        }

        // 3. Murs gauche (X = -2.0m) et droit (X = +2.0m)
        for (float z = 1.0f; z <= 5.0f; z += 0.25f) {
            for (float y = -1.5f; y <= 1.0f; y += 0.25f) {
                pts.emplace_back(-2.0f, y, z);
                pts.emplace_back(2.0f, y, z);
            }
        }

        // 4. Une "table" au centre (plateau à Y = +0.3m, Z de 2.5m à 3.5m)
        for (float x = -0.6f; x <= 0.6f; x += 0.1f) {
            for (float z = 2.5f; z <= 3.5f; z += 0.1f) {
                pts.emplace_back(x, 0.3f, z);
            }
        }
        // 4 pieds de la table (de Y = 0.3m jusqu'au sol Y = 1.0m)
        for (float y = 0.3f; y <= 1.0f; y += 0.1f) {
            pts.emplace_back(-0.6f, y, 2.5f);
            pts.emplace_back(0.6f, y, 2.5f);
            pts.emplace_back(-0.6f, y, 3.5f);
            pts.emplace_back(0.6f, y, 3.5f);
        }

        constexpr float yaw = glm::radians(-35.0f);   // rotation autour de Y (OpenCV)
        constexpr float pitch = glm::radians(-30.0f);  // rotation autour de X (OpenCV)

        // R = Ry(yaw) * Rx(pitch)
        const float cy = std::cos(yaw), sy = std::sin(yaw);
        const float cx = std::cos(pitch), sx = std::sin(pitch);

        // 3e colonne de R = direction de l'axe Z local (avant du frustum)
        cv::Matx44f poseCV(
            cy, sy * sx, sy * cx, 1.3f,
            0.0f, cx, -sx, -1.0f,
            -sy, cy * sx, cy * cx, 1.5f,
            0.0f, 0.0f, 0.0f, 1.0f
        );
        cv::Mat frame;
        VideoStream videoStream(0);
        Camera camera;
        const std::filesystem::path configDir{ SLAM_CONFIG_DIR };
        const std::filesystem::path calibPath = configDir / "calibration.yaml";
        if(camera.loadIntrinsics(calibPath.string()))
            std::cout << "calibré";
        bool is_opened = true;

        Preprocessing pre(camera, videoStream.getFrameSize());
        InterestPointExtractor interest(3000, 8, 6, 40);

        using clock = std::chrono::steady_clock;
        auto lastFpsTime = clock::now();
        int frameCount = 0;
        double fps = 0.0;
        FrameData previousFrame(1, cv::Mat::eye(3, 3, CV_64F), std::make_shared<Camera>(camera));
        previousFrame.image.release();

        Tracking tracking;
        int resultEstimatePose = 0;
        int echecEstimatePose = 0;
        bool isEstimate = false;
        Mapping mapping;
        while (is_opened)
        {
            int matches = 0;
            videoStream.read(frame);
            FrameData frameData(1, frame, std::make_shared<Camera>(camera));
            
            pre.undistort(frameData);
            interest.extract(frameData);
            if (!previousFrame.image.empty())
            {
                DoubleFrameData doubleFrameData(
                    std::make_shared<FrameData>(previousFrame), 
                    std::make_shared<FrameData>(frameData));
                isEstimate = tracking.estimatePose(doubleFrameData);
                if (isEstimate)
                {
                    resultEstimatePose++;
                    echecEstimatePose = 0;
                }
                else
                    echecEstimatePose++;
                frameData.globalPose = doubleFrameData.current->globalPose;

                for (const auto& match : doubleFrameData.matches)
                {
                    cv::line(frameData.image,
                        doubleFrameData.previous->keypoints[match.queryIdx].pt,
                        doubleFrameData.current->keypoints[match.trainIdx].pt,
                        cv::Scalar(0, 255, 0));
                }
                matches = doubleFrameData.matches.size();
                mapping.update(doubleFrameData);

            }
            
            userInterface.showMap(mapping.getMap(), frameData.globalPose);
            userInterface.showFrame(frameData);
            if (isEstimate || previousFrame.image.empty() || echecEstimatePose > 30)
            {
                previousFrame = frameData;
                echecEstimatePose = 0;
            }
            ++frameCount;
            const auto now = clock::now();
            const double elapsedSec = std::chrono::duration<double>(now - lastFpsTime).count();
            if (elapsedSec >= 1.0) {
                fps = frameCount / elapsedSec;
                frameCount = 0;
                lastFpsTime = now;
                std::cout << "\r\033[A\033[A\033[Akeypoints: " << frameData.keypoints.size() << "    \n"
                    << "\rmatches: "<< matches << "     \n"
                    << "\rresult estimate Pose: " << resultEstimatePose << "     \n"
                    << "\rFPS: " << fps << "    " << std::flush;
                resultEstimatePose = 0;
            }

            UserAction action = userInterface.pollAction();
            if (action == UserAction::QUIT)
                is_opened = false;
            else if (action == UserAction::CALIBRATE)
            {
                Calibration calibration(0.02f, cv::Size(9, 6));

                using namespace std::chrono_literals;
                using clock = std::chrono::steady_clock;

                auto last_run = clock::now() - 1s;

                while (calibration.getFrameCount()<20)
                {
                    videoStream.read(frame);
                    FrameData frameData(1, frame, std::make_shared<Camera>(camera));
                    userInterface.showMap(pts, poseCV);
                    const auto now = clock::now();
                    if (now - last_run >= 1s) {
                        calibration.addFrame(frameData);;
                        last_run = now; // Réinitialise le délai à partir de maintenant
                    }
                    userInterface.showFrame(frameData);
                    UserAction action = userInterface.pollAction();
                    if (action == UserAction::QUIT)
                    {
                        is_opened = false;
                        break;
                    }
                }


                if (calibration.calibrate(camera)) {
                    std::filesystem::create_directories(configDir);
                    camera.saveIntrinsics(calibPath.string());
                }

            }
        }
        userInterface.close();
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
    }

    return 0;
}
