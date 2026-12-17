#include "../include/DoubleFrameData.hpp"

DoubleFrameData::DoubleFrameData(std::shared_ptr<const FrameData> previous, std::shared_ptr<FrameData> current)
	: previous(previous), current(current)
{
	if (this->previous == nullptr)
		throw std::runtime_error("Previous can't be nullptr");
	if (this->current == nullptr)
		throw std::runtime_error("Current can't be nullptr");
	if (this->current == this->previous)
		throw std::runtime_error("Current and previous can't be the same");
}
