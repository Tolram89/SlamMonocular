#include "../include/Tracking.hpp"
#include <opencv2/calib3d.hpp>


std::vector<cv::DMatch> Tracking::matchByProjection(const FrameData& frame,
	const std::vector<cv::Point3f>& map, const cv::Mat& mapDescriptors) const
{
	const cv::Mat inverse = frame.globalPose.inv();
	const cv::Matx44d worldToCamera = inverse;
	const cv::Matx33d K = frame.camera->getCameraMatrix();

	// Grille : évite de comparer chaque point à tous les keypoints
	const int cols = static_cast<int>(frame.image.cols / kSearchRadius) + 1;
	const int rows = static_cast<int>(frame.image.rows / kSearchRadius) + 1;
	std::vector<std::vector<int>> grid(cols * rows);
	for (int k = 0; k < static_cast<int>(frame.keypoints.size()); ++k)
	{
		const cv::Point2f& p = frame.keypoints[k].pt;
		const int col = std::clamp(static_cast<int>(p.x / kSearchRadius), 0, cols - 1);
		const int row = std::clamp(static_cast<int>(p.y / kSearchRadius), 0, rows - 1);
		grid[row * cols + col].push_back(k);
	}

	const float none = std::numeric_limits<float>::max();
	std::vector<cv::DMatch> bestPerKeypoint(frame.keypoints.size(), cv::DMatch(-1, -1, none));

	for (int i = 0; i < static_cast<int>(map.size()); ++i)
	{
		const cv::Vec4d p = worldToCamera * cv::Vec4d(map[i].x, map[i].y, map[i].z, 1.0);
		if (p[2] <= 0.0)
			continue;
		const float u = static_cast<float>(K(0, 0) * p[0] / p[2] + K(0, 2));
		const float v = static_cast<float>(K(1, 1) * p[1] / p[2] + K(1, 2));
		if (u < 0 || v < 0 || u >= frame.image.cols || v >= frame.image.rows)
			continue;

		float best = none, second = none;
		int bestIndex = -1;
		const int col = static_cast<int>(u / kSearchRadius);
		const int row = static_cast<int>(v / kSearchRadius);
		for (int y = std::max(row - 1, 0); y <= std::min(row + 1, rows - 1); ++y)
		{
			for (int x = std::max(col - 1, 0); x <= std::min(col + 1, cols - 1); ++x)
			{
				for (int k : grid[y * cols + x])
				{
					if (cv::norm(frame.keypoints[k].pt - cv::Point2f(u, v)) > kSearchRadius)
						continue;
					const float distance = static_cast<float>(cv::norm(
						mapDescriptors.row(i), frame.descriptors.row(k), cv::NORM_HAMMING));
					if (distance < best)
					{
						second = best;
						best = distance;
						bestIndex = k;
					}
					else if (distance < second)
						second = distance;
				}
			}
		}

		// Un keypoint ne garde que son meilleur point de carte
		if (bestIndex >= 0 && best <= kMaxHamming && best < 0.8f * second
			&& best < bestPerKeypoint[bestIndex].distance)
			bestPerKeypoint[bestIndex] = cv::DMatch(i, bestIndex, best);
	}

	std::vector<cv::DMatch> result;
	for (const auto& match : bestPerKeypoint)
		if (match.queryIdx >= 0)
			result.push_back(match);
	return result;
}

bool Tracking::solvePose(FrameData& frame, const std::vector<cv::Point3f>& map,
	const std::vector<cv::DMatch>& matches)
{
	if (matches.size() < 20)
		return false;

	std::vector<cv::Point3f> points3D;
	std::vector<cv::Point2f> points2D;
	for (const auto& match : matches)
	{
		points3D.push_back(map[match.queryIdx]);
		points2D.push_back(frame.keypoints[match.trainIdx].pt);
	}

	cv::Mat rvec, tvec;
	std::vector<int> inliers;
	const bool found = cv::solvePnPRansac(points3D, points2D,
		frame.camera->getCameraMatrix(), cv::noArray(),
		rvec, tvec, false, 100, 2.0f, 0.99, inliers);
	if (!found || inliers.size() < 20)
		return false;

	trackedKeypointIndices.clear();
	trackedMapIndices.clear();
	for (int idx : inliers)
	{
		trackedKeypointIndices.insert(matches[idx].trainIdx);
		trackedMapIndices.push_back(matches[idx].queryIdx);
	}

	cv::Mat R;
	cv::Rodrigues(rvec, R);
	cv::Mat worldToCamera = cv::Mat::eye(4, 4, CV_64F);
	R.copyTo(worldToCamera(cv::Rect(0, 0, 3, 3)));
	tvec.copyTo(worldToCamera(cv::Rect(3, 0, 1, 3)));

	cv::Mat pose = worldToCamera.inv();
	frame.globalPose = pose;
	trackedCount = static_cast<int>(inliers.size());
	return true;
}

bool Tracking::estimatePoseFromMap(FrameData& frame, const std::vector<cv::Point3f>& map,
	const cv::Mat& mapDescriptors)
{
	if (!frame.camera->isCalibrated())
		return false;

	if (solvePose(frame, map, matchByProjection(frame, map, mapDescriptors)))
		return true;

	// Perdu : on cherche dans toute l'image
	return solvePose(frame, map, matchDescriptors(mapDescriptors, frame.descriptors));
}

void Tracking::matchFeatures(DoubleFrameData& doubleFrameData)
{
	doubleFrameData.matches = matchDescriptors(
		doubleFrameData.previous->descriptors, doubleFrameData.current->descriptors);
}

bool Tracking::estimateMotion(DoubleFrameData& doubleFrameData)
{
	std::vector<cv::Point2f> pointsPrevious;
	std::vector<cv::Point2f> pointsCurrent;
	for (const auto& match : doubleFrameData.matches)
	{
		pointsPrevious.push_back(doubleFrameData.previous->keypoints[match.queryIdx].pt);
		pointsCurrent.push_back(doubleFrameData.current->keypoints[match.trainIdx].pt);
	}

	if (pointsCurrent.size() < 30)
		return false;

	if (!isMotionValid(pointsPrevious, pointsCurrent))
		return false;

	cv::Mat mask;
	cv::Mat E = cv::findEssentialMat(pointsPrevious,
		pointsCurrent,
		doubleFrameData.current->camera->getCameraMatrix(),
		cv::RANSAC, 0.999, 1.0,
		mask);

	if (E.rows != 3 || E.cols != 3)
		return false;

	cv::Mat R, t;
	int inlierNumber = cv::recoverPose(E,
		pointsPrevious,
		pointsCurrent,
		doubleFrameData.current->camera->getCameraMatrix(),
		R,
		t,
		1000.0,
		mask);

	std::vector<cv::DMatch> temporaryMatches;
	for (std::size_t i = 0; i < doubleFrameData.matches.size(); ++i)
	{
		if (mask.at<uchar>(i) != 0)
		{
			temporaryMatches.push_back(doubleFrameData.matches.at(i));
		}
	}
	doubleFrameData.matches = std::move(temporaryMatches);

	if (inlierNumber < 30)
		return false;

	doubleFrameData.relativePose = cv::Mat::eye(4, 4, R.type());

	R.copyTo(doubleFrameData.relativePose(cv::Rect(0, 0, 3, 3)));
	t *= 0.05;
	t.copyTo(doubleFrameData.relativePose(cv::Rect(3, 0, 1, 3)));

	return true;
}

bool Tracking::isMotionValid(const std::vector<cv::Point2f>& pointsPrevious, const std::vector<cv::Point2f>& pointsCurrent)
{
	if (pointsCurrent.empty() || pointsPrevious.empty())
		return false;
	std::vector<float> distances;
	for (int i = 0; i < pointsCurrent.size(); ++i)
	{
		float distance = cv::norm(pointsCurrent[i] - pointsPrevious[i]);
		distances.push_back(distance);
	}
	auto mediane = distances.begin() + distances.size() / 2;
	std::nth_element(distances.begin(), mediane,  distances.end());
	if (*mediane > 30)
		return true;
	
	return false;
}

std::vector<cv::DMatch> Tracking::matchDescriptors(const cv::Mat& query, const cv::Mat& train)
{
	std::vector<cv::DMatch> result;
	if (query.empty() || train.empty())
		return result;

	const auto passesRatioTest = [](const std::vector<cv::DMatch>& pair)
		{
			return pair.size() >= 2 && pair[0].distance < 0.70f * pair[1].distance;
		};

	std::vector<std::vector<cv::DMatch>> forward, backward;
	matcher->knnMatch(query, train, forward, 2);

	std::vector<cv::DMatch> candidates;
	cv::Mat candidateDesc;
	for (const auto& pair : forward)
	{
		if (passesRatioTest(pair))
		{
			candidates.push_back(pair[0]);
			candidateDesc.push_back(train.row(pair[0].trainIdx));
		}
	}
	if (candidates.empty())
		return result;

	matcher->knnMatch(candidateDesc, query, backward, 2);
	for (const auto& pair : backward)
	{
		if (passesRatioTest(pair) && pair[0].trainIdx == candidates[pair[0].queryIdx].queryIdx)
			result.push_back(candidates[pair[0].queryIdx]);
	}
	return result;
}

Tracking::Tracking()
{
	matcher = cv::BFMatcher::create(cv::NORM_HAMMING);
}

bool Tracking::estimatePose(DoubleFrameData& doubleFrameData)
{
	doubleFrameData.current->globalPose = doubleFrameData.previous->globalPose.clone();
	if (!doubleFrameData.current->camera->isCalibrated())
		return false;
	matchFeatures(doubleFrameData);
	if (!estimateMotion(doubleFrameData))
		return false;

	doubleFrameData.current->globalPose = doubleFrameData.previous->globalPose * doubleFrameData.relativePose.inv();

	return true;
}


int Tracking::getTrackedCount() const
{
	return trackedCount;
}

const std::vector<int>& Tracking::getTrackedMapIndices() const
{
	return trackedMapIndices;
}

const std::unordered_set<int>& Tracking::getTrackedKeypointIndices() const
{
	return trackedKeypointIndices;
}
