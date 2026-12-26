find_package(GTest CONFIG REQUIRED)
include(GoogleTest)


#test pour Camera
add_executable(camera_tests test_camera.cpp)
target_link_libraries(camera_tests PRIVATE slam_core GTest::gtest_main)
gtest_discover_tests(camera_tests)

#test pour VideoStream
add_executable(videoStream_tests test_videoStream.cpp)
target_link_libraries(videoStream_tests PRIVATE slam_core GTest::gtest_main)
gtest_discover_tests(videoStream_tests)

#test pour Calibration
add_executable(calibration_tests test_calibration.cpp)
target_link_libraries(calibration_tests PRIVATE slam_core GTest::gtest_main)
gtest_discover_tests(calibration_tests)
target_compile_definitions(calibration_tests PRIVATE TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data/")

#test pour ControlPanel
add_executable(controlPanel_tests test_controlPanel.cpp)
target_link_libraries(controlPanel_tests PRIVATE slam_core ${OpenCV_LIBS} GTest::gtest_main)
gtest_discover_tests(controlPanel_tests)

#test pour FreeCamera
add_executable(freeCamera_tests test_freeCamera.cpp)
target_link_libraries(freeCamera_tests PRIVATE slam_core ${OpenCV_LIBS} GTest::gtest_main)
gtest_discover_tests(freeCamera_tests)

#test pour Shader
add_executable(shader_tests test_shader.cpp )
target_link_libraries(shader_tests PRIVATE slam_core ${OpenCV_LIBS} GTest::gtest_main)
gtest_discover_tests(shader_tests)
target_compile_definitions(shader_tests PRIVATE TEST_SHADER_DIR="${CMAKE_CURRENT_SOURCE_DIR}/")

#test pour Preprocessing
add_executable(preprocessing_tests test_preprocessing.cpp)
target_link_libraries(preprocessing_tests PRIVATE slam_core GTest::gtest_main)
gtest_discover_tests(preprocessing_tests)

#test pour InterestPointExtractor
add_executable(interestPointExtractor_tests test_interestPointExtractor.cpp)
target_link_libraries(interestPointExtractor_tests PRIVATE slam_core GTest::gtest_main)
gtest_discover_tests(interestPointExtractor_tests)

#test pour Tracking
add_executable(tracking_tests test_tracking.cpp)
target_link_libraries(tracking_tests PRIVATE slam_core GTest::gtest_main)
gtest_discover_tests(tracking_tests)

#test pour Mapping
add_executable(mapping_tests test_mapping.cpp)
target_link_libraries(mapping_tests PRIVATE slam_core GTest::gtest_main)
gtest_discover_tests(mapping_tests)