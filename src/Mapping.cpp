#include "../include/Mapping.hpp"
#include <algorithm>

#include "fstream"

Mapping::Mapping()
{}

void Mapping::triangulate(const DoubleFrameData& pair,
	std::vector<cv::Point3f>& points, cv::Mat& descriptors,
	std::vector<cv::Vec3b>& colors)
{
	if (pair.matches.empty()) return;

	const FrameData& previous = *pair.previous;
	const FrameData& current = *pair.current;

	std::vector<cv::Point2f> pointsPrevious;
	std::vector<cv::Point2f> pointsCurrent;
	for (const auto& match : pair.matches)
	{
		pointsPrevious.push_back(previous.keypoints[match.queryIdx].pt);
		pointsCurrent.push_back(current.keypoints[match.trainIdx].pt);
	}

	const cv::Matx34d projectionPrevious = computeProjection(previous);
	const cv::Matx34d projectionCurrent = computeProjection(current);
	const cv::Point3d centerPrevious = cameraCenter(previous);
	const cv::Point3d centerCurrent = cameraCenter(current);

	cv::Mat points4D;
	cv::triangulatePoints(projectionPrevious, projectionCurrent,
		pointsPrevious, pointsCurrent, points4D);

	std::ofstream fichier("donnees.csv");

	if (!fichier.is_open()) {
		std::cerr << "Erreur lors de l'ouverture du fichier." << std::endl;
	}
	fichier << std::fixed << std::setprecision(6);
	fichier << "u1;v1;u2;v2;x;y;z\n";
	for (int c = 0; c < points4D.cols; ++c)
	{
		const double w = points4D.at<float>(3, c);
		if (std::abs(w) < 1e-6)
			continue;

		const cv::Point3d point(
			points4D.at<float>(0, c) / w,
			points4D.at<float>(1, c) / w,
			points4D.at<float>(2, c) / w);

		if (hasEnoughParallax(point, centerPrevious, centerCurrent)
			&& isReprojectionValid(point, projectionPrevious, cv::Point2d(pointsPrevious[c]))
			&& isReprojectionValid(point, projectionCurrent, cv::Point2d(pointsCurrent[c])))
		{


			fichier << pointsPrevious[c].x << "," << pointsPrevious[c].y << ";"
				<< pointsCurrent[c].x << "," << pointsCurrent[c].y << ";"
				<< point.x << "," << point.y << "," << point.z << "\n";

			points.emplace_back(point);
			descriptors.push_back(current.descriptors.row(pair.matches[c].trainIdx));
			cv::Vec3b color(255, 255, 255);
			if (current.image.type() == CV_8UC3)
			{
				const cv::Point2f p = pointsCurrent[c];
				const int x = std::clamp(cvRound(p.x), 0, current.image.cols - 1);
				const int y = std::clamp(cvRound(p.y), 0, current.image.rows - 1);
				const cv::Vec3b bgr = current.image.at<cv::Vec3b>(y, x);
				color = cv::Vec3b(bgr[2], bgr[1], bgr[0]);
			}
			colors.push_back(color);
		}
	}
	fichier.close();


}

bool Mapping::hasEnoughDepthSpread(const std::vector<cv::Point3f>& points,
	const FrameData& reference) const
{
	if (points.empty())
		return false;

	const cv::Mat inverse = reference.globalPose.inv();
	const cv::Matx44d worldToCamera = inverse;

	std::vector<double> depths;
	for (const auto& point : points)
		depths.push_back((worldToCamera * cv::Vec4d(point.x, point.y, point.z, 1.0))[2]);
	std::sort(depths.begin(), depths.end());

	const double p10 = depths[depths.size() / 10];
	const double p90 = depths[depths.size() * 9 / 10];
	return p90 >= kMinDepthSpread * p10;
}

bool Mapping::isAlreadyMapped(const cv::Mat& descriptor) const
{
	for (int i = 0; i < descriptors3D.rows; ++i)
	{
		if (cv::norm(descriptor, descriptors3D.row(i), cv::NORM_HAMMING) <= kMaxKnownDistance)
			return true;
	}
	return false;
}

cv::Matx34d Mapping::computeProjection(const FrameData& frame)
{
	const cv::Mat worldToCamera = frame.globalPose.inv();
	const cv::Mat projection = frame.camera->getCameraMatrix() * worldToCamera.rowRange(0, 3);
	const cv::Matx34d result = projection;
	return result;
}

cv::Point3d Mapping::cameraCenter(const FrameData& frame)
{
	return { frame.globalPose.at<double>(0, 3),
		frame.globalPose.at<double>(1, 3),
		frame.globalPose.at<double>(2, 3) };
}

double Mapping::computeParallax(const cv::Point3d& point,
	const cv::Point3d& center1, const cv::Point3d& center2)
{
	const cv::Point3d ray1 = point - center1;
	const cv::Point3d ray2 = point - center2;
	const double norms = cv::norm(ray1) * cv::norm(ray2);
	if (norms < 1e-12)
		return 0.0;
	double parallaxCosinus = std::clamp(ray1.dot(ray2) / norms, -1.0, 1.0);
	double parallax = std::acos(parallaxCosinus);
	return parallax;
}

bool Mapping::isReprojectionValid(const cv::Point3d& point,
	const cv::Matx34d& projection, const cv::Point2d& pixel)
{
	const cv::Vec3d projected = projection * cv::Vec4d(point.x, point.y, point.z, 1.0);

	if (projected[2] <= 0.01 || projected[2] > 2.0)
		return false;

	const cv::Point2d reprojected(projected[0] / projected[2], projected[1] / projected[2]);
	return cv::norm(reprojected - pixel) <= kMaxReprojectionError;
}

int Mapping::expand(const DoubleFrameData& pair, const std::unordered_set<int>& alreadyTrackedIndices)
{
	if (!isInitialized())
		return 0;

	// On crée une copie de pair contenant uniquement les nouveaux candidats
	DoubleFrameData filteredPair = pair;
	filteredPair.matches.clear();
	for (const auto& match : pair.matches)
	{
		if (alreadyTrackedIndices.find(match.trainIdx) == alreadyTrackedIndices.end())
		{
			filteredPair.matches.push_back(match);
		}
	}

	std::vector<cv::Point3f> points;
	cv::Mat descriptors;
	std::vector<cv::Vec3b> colors;
	triangulate(filteredPair, points, descriptors, colors);

	int added = 0;
	for (int i = 0; i < static_cast<int>(points.size()); ++i)
	{
		if (isAlreadyMapped(descriptors.row(i)))
			continue;
		map3D.push_back(points[i]);
		colors3D.push_back(colors[i]);
		stats.push_back(PointStats{});
		descriptors3D.push_back(descriptors.row(i));
		++added;
	}
	return added;
}


bool Mapping::update(DoubleFrameData& doubleFrameData)
{
	if (isInitialized())
		return false;

	std::vector<cv::Point3f> points;
	cv::Mat descriptors;
	std::vector<cv::Vec3b> colors;
	triangulate(doubleFrameData, points, descriptors, colors);
	std::cout << "taille du vecteur points :" << points.size() << std::endl;
	if (points.size() < kMinInitialPoints
		|| !hasEnoughDepthSpread(points, *doubleFrameData.previous))
		return false;
	colors3D = std::move(colors);
	map3D = std::move(points);
	descriptors3D = descriptors;
	stats.assign(map3D.size(), PointStats{ kProbationViews, kMinFound });
	return true;
}




bool Mapping::isInitialized() const
{
	return !map3D.empty();
}

int Mapping::cull(const FrameData& frame, const std::vector<int>& inlierMapIndices)
{
	for (int i : inlierMapIndices)
		++stats[i].found;

	const cv::Matx34d projection = computeProjection(frame);
	std::vector<cv::Point3f> keptPoints;
	cv::Mat keptDescriptors;
	std::vector<PointStats> keptStats;
	std::vector<cv::Vec3b> keptColors;

	for (int i = 0; i < static_cast<int>(map3D.size()); ++i)
	{
		const cv::Vec3d p = projection * cv::Vec4d(map3D[i].x, map3D[i].y, map3D[i].z, 1.0);
		if (p[2] > 0.0)
		{
			const double u = p[0] / p[2];
			const double v = p[1] / p[2];
			if (u >= 0 && v >= 0 && u < frame.image.cols && v < frame.image.rows)
				++stats[i].visible;
		}

		if (stats[i].visible >= kProbationViews && stats[i].found < kMinFound)
			continue;

		keptPoints.push_back(map3D[i]);
		keptDescriptors.push_back(descriptors3D.row(i));
		keptStats.push_back(stats[i]);
		keptColors.push_back(colors3D[i]);
	}
	colors3D = std::move(keptColors);

	const int removed = static_cast<int>(map3D.size() - keptPoints.size());
	map3D = std::move(keptPoints);
	descriptors3D = keptDescriptors;
	stats = std::move(keptStats);
	return removed;
}

const std::vector<cv::Point3f>& Mapping::getMap() const
{
	return map3D;
}

const cv::Mat& Mapping::getDescriptors() const
{
	return descriptors3D;
}

const std::vector<cv::Vec3b>& Mapping::getColors() const
{
	return colors3D;
}