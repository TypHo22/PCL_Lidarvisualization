//STL
#include <iostream>
//PCL
#include <pcl/point_types.h>
#include <pcl/visualization/cloud_viewer.h>
#include "src/YLidar_x4.h"


int main()
{
    std::unique_ptr<sensor::YLidar_x4> sensor = std::make_unique<sensor::YLidar_x4>();

    sensor->getSettings();
    sensor->initSensor();
    sensor->scan();
    return (0);
}
