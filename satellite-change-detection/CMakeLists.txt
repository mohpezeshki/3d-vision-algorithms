cmake_minimum_required(VERSION 3.12)
project(change_detection CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(OpenCV REQUIRED
    core imgcodecs imgproc highgui features2d calib3d flann)

find_package(Threads REQUIRED)

include_directories(${OpenCV_INCLUDE_DIRS})

add_executable(change_detection
    src/main.cpp
    src/image_utils.cpp
    src/feature_matching.cpp
    src/change_detection.cpp
    src/evaluation.cpp
)

target_include_directories(change_detection
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${OpenCV_INCLUDE_DIRS}
)


target_link_libraries(change_detection PRIVATE
    ${OpenCV_LIBS}
    Threads::Threads
)