#pragma once
#include "VideoStream.hpp"
#include "Preprocessing.hpp"
#include "InterestPointExtractor.hpp"
#include "Calibration.hpp"
#include "UserInterface.hpp"
#include "Tracking.hpp"
#include "Mapping.hpp"

class SlamSystem {
private:
	VideoStream& videoStream;
	Camera& camera;
	Preprocessing& preprocessing;
	InterestPointExtractor& interestPointExtractor;
	Calibration& calibration;
	std::shared_ptr<FrameData> previousFrame;
	UserInterface& ui;
	Tracking& tracking;
	Mapping mapping;

public:
	SlamSystem();
	bool init();
	void run();
	void step();
};