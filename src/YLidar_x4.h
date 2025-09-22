#include "CYdLidar.h"
#include "VisualizationHandler.h"
//PCL
#include <pcl/point_types.h>
#include <pcl/visualization/cloud_viewer.h>


namespace sensor
{
class YLidar_x4
{
public:
    YLidar_x4();
    void getSettings();
    void initSensor();
    void scan();
    void processScan();
    void showScan();

private:
    //settings
    std::string port_;
    int baudrate_;
    bool isSingleChannel_;
    float frequency_;

    //runtime
    CYdLidar laser_;
    LaserScan scan_;
    int errCycle_;
    bool initSuccessfull_;

    //pcl
    pcl::PointCloud<pcl::PointXYZ>::Ptr scanCloud_;
    visualization::VisualizationHandler visu_;

    
};
}

