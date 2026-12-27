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

        cv::Mat frame;
        const std::filesystem::path configDir{ SLAM_CONFIG_DIR };
        const std::filesystem::path videoPath = configDir / "freiburg1_xyz.mp4";
        VideoStream videoStream(videoPath.string());
        Camera camera;
        const std::filesystem::path calibPath = configDir / "calibration.yaml";
        if(camera.loadIntrinsics(calibPath.string()))
            std::cout << "calibre";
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

        cv::Mat lastPose = cv::Mat::eye(4, 4, CV_64F);
        std::shared_ptr<const FrameData> keyFrame;

        int frameIndex = 0;
        int previousFrameIndex = 0;
        for (int i = 0; i < 217; ++i)
            videoStream.read(frame);
        frameIndex = 217;
        while (is_opened)
        {
            int matches = 0;
            videoStream.read(frame);
            if (frame.empty())
                break;
            ++frameIndex;
            FrameData frameData(1, frame, std::make_shared<Camera>(camera));
            
            pre.undistort(frameData);
            interest.extract(frameData);
            if (mapping.isInitialized())
            {
                frameData.globalPose = lastPose.clone();

                if (tracking.estimatePoseFromMap(frameData, mapping.getMap(), mapping.getDescriptors()))
                {
                    lastPose = frameData.globalPose.clone();
                    resultEstimatePose++;
                    matches = tracking.getTrackedCount();
                    mapping.cull(frameData, tracking.getTrackedMapIndices());
                    if (matches < 200)
                    {
                        auto current = std::make_shared<FrameData>(frameData);
                        DoubleFrameData keyPair(keyFrame, current);
                        tracking.matchFeatures(keyPair);
                        const int added = mapping.expand(keyPair, tracking.getTrackedKeypointIndices());

                        std::cout << "\nsuivis: " << matches << " | avec ref: " << keyPair.matches.size()
                            << " | ajoutes: " << added << " | carte: " << mapping.getMap().size() << "\n\n\n\n";

                        if (keyPair.matches.size() < 150 && (added >= 10 || keyPair.matches.size() < 60))
                        {
                            keyFrame = current;
                        }
                    }

                }
                else
                    frameData.globalPose = lastPose.clone();
            }
            else if (!previousFrame.image.empty())
            {
                DoubleFrameData doubleFrameData(
                    std::make_shared<FrameData>(previousFrame), 
                    std::make_shared<FrameData>(frameData));
                isEstimate = tracking.estimatePose(doubleFrameData);
                if (isEstimate)
                {
                    resultEstimatePose++;
                    echecEstimatePose = 0;
                    if (mapping.update(doubleFrameData))
                    {
                        keyFrame = doubleFrameData.current;

                        // Profondeur des points dans le repère de la première caméra de la paire
                        const cv::Mat inverse = doubleFrameData.previous->globalPose.inv();
                        const cv::Matx44d worldToCamera = inverse;

                        std::vector<double> depths;
                        for (const auto& point : mapping.getMap())
                        {
                            const cv::Vec4d p = worldToCamera * cv::Vec4d(point.x, point.y, point.z, 1.0);
                            depths.push_back(p[2]);
                        }
                        std::sort(depths.begin(), depths.end());

                        const double p10 = depths[depths.size() / 10];
                        const double median = depths[depths.size() / 2];
                        const double p90 = depths[depths.size() * 9 / 10];

                        std::cout << "\nINIT | points: " << depths.size()
                            << " | p10: " << p10
                            << " | mediane: " << median
                            << " | p90: " << p90
                            << " | p90/p10: " << p90 / p10
                            << "\n\n\n\n\n";
                        const cv::Mat R = doubleFrameData.relativePose(cv::Rect(0, 0, 3, 3));
                        cv::Mat rvec;
                        cv::Rodrigues(R, rvec);
                        const double angleDeg = cv::norm(rvec) * 180.0 / CV_PI;

                        const cv::Mat t = doubleFrameData.relativePose(cv::Rect(3, 0, 1, 3));

                        std::cout << "POSE | rotation (deg): " << angleDeg
                            << " | t: " << t.t()
                            << "\n\n\n\n\n";
                        std::cout << "IMAGES | previous: " << previousFrameIndex
                            << " | current: " << frameIndex
                            << "\n\n\n\n\n";
                        cv::Mat debug;
                        cv::drawMatches(
                            doubleFrameData.previous->image, doubleFrameData.previous->keypoints,
                            doubleFrameData.current->image, doubleFrameData.current->keypoints,
                            doubleFrameData.matches, debug);
                        cv::imwrite("init_matches.png", debug);
                    }
                }
                else
                    echecEstimatePose++;
                frameData.globalPose = doubleFrameData.current->globalPose;
                lastPose = frameData.globalPose.clone();

                for (const auto& match : doubleFrameData.matches)
                {
                    cv::line(frameData.image,
                        doubleFrameData.previous->keypoints[match.queryIdx].pt,
                        doubleFrameData.current->keypoints[match.trainIdx].pt,
                        cv::Scalar(0, 255, 0));
                }
                matches = doubleFrameData.matches.size();


            }
            
            userInterface.showMap(mapping.getMap(), mapping.getColors(), frameData.globalPose);
            userInterface.showFrame(frameData);

            if (!mapping.isInitialized() && (previousFrame.image.empty() || echecEstimatePose > 30))
            {
                previousFrame = frameData;
                previousFrameIndex = frameIndex;
                previousFrame.image = frameData.image.clone();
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
                    userInterface.showMap(mapping.getMap(), mapping.getColors(), frameData.globalPose);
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
        while(true)
        {
            userInterface.showMap(mapping.getMap(), mapping.getColors(), lastPose);
            UserAction action = userInterface.pollAction();
            if (action == UserAction::QUIT)
            {
                userInterface.close();
                break;
            }
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << e.what() << std::endl;
        
    }

    return 0;
}
