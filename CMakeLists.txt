cmake_minimum_required(VERSION 3.1)
PROJECT(LidarVisu)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11")

#Include directories
include_directories(
     ${CMAKE_SOURCE_DIR}
)
add_executable(${PROJECT_NAME} src/main.cpp src/YLidar_x4.cpp src/VisualizationHandler.cpp)
find_package(ydlidar_sdk REQUIRED)
#Include directories
include_directories(
  ${YDLIDAR_SDK_INCLUDE_DIRS}
)
#link library directories
link_directories(${YDLIDAR_SDK_LIBRARY_DIRS})
#Link your project to ydlidar_sdk library.
target_link_libraries(${PROJECT_NAME} PUBLIC ${YDLIDAR_SDK_LIBRARIES})
############## YDLIDAR SDK END#####################################
############## PCL START ##########################################
find_package(PCL 1.2 REQUIRED)
include_directories(${PCL_INCLUDE_DIRS})
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})
list(REMOVE_ITEM PCL_LIBRARIES "vtkproj4")
target_link_libraries(${PROJECT_NAME} PUBLIC ${PCL_LIBRARIES})
############## PCL END##########################################
