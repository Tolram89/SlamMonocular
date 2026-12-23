#include "../include/InterestPointExtractor.hpp"

InterestPointExtractor::InterestPointExtractor(int nfeatures, int gridCols, int gridRows, int maxPerCell)
	:gridCols(gridCols), gridRows(gridRows), maxPerCell(maxPerCell)
{
	if (nfeatures <= 0)
		throw std::invalid_argument("nfeature has to be positive");
	if(gridCols<=0)
		throw std::invalid_argument("gridCols has to be positive");
	if (gridRows <= 0)
		throw std::invalid_argument("gridRows has to be positive");
	if (maxPerCell <= 0)
		throw std::invalid_argument("maxPerCell has to be positive");
	orb = cv::ORB::create(nfeatures);

	orb->setFastThreshold(10);
}

bool InterestPointExtractor::extract(FrameData& frame)
{
	if (frame.image.empty())
		throw std::invalid_argument("the frame is empty");

	orb->detect(frame.image, frame.keypoints);
	filterByGrid(frame.keypoints, frame.image.size());
	orb->compute(frame.image, frame.keypoints, frame.descriptors);

	return !frame.keypoints.empty();
}

void InterestPointExtractor::filterByGrid(std::vector<cv::KeyPoint>& keypoints, cv::Size imageSize)
{
	const float cellWidth = static_cast<float>(imageSize.width) / gridCols;
	const float cellHeight = static_cast<float>(imageSize.height) / gridRows;

	std::vector<std::vector<cv::KeyPoint>> grid(gridCols * gridRows);

	for (const auto& keypoint : keypoints)
	{
		const int col = std::min(static_cast<int>(keypoint.pt.x / cellWidth), gridCols - 1);
		const int row = std::min(static_cast<int>(keypoint.pt.y / cellHeight), gridRows - 1);
		grid[row * gridCols + col].push_back(keypoint);
	}

	keypoints.clear();

	for (auto& cell : grid)
	{
		std::sort(cell.begin(), cell.end(),
			[](const cv::KeyPoint& a, const cv::KeyPoint& b) { return a.response > b.response; });

		const int kept = std::min(static_cast<int>(cell.size()), maxPerCell);
		keypoints.insert(keypoints.end(), cell.begin(), cell.begin() + kept);
	}

}
