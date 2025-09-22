#include <pcl/visualization/cloud_viewer.h>
#include <pcl/visualization/range_image_visualizer.h>
namespace visualization
{
class VisualizationHandler
{
public:
    enum struct visuMode
    {
        NONE,
        CLOUDVIEWER,
        PCLVISUALIZER,
        INTENSITY,
        RANGE
    };

    void initVisualizationHandler(visuMode visuMode, std::string name);

    void initCloudViewer(std::string name);
    void renderCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr& pclData);
    void renderPCLIntensity(pcl::PointCloud<pcl::PointXYZI>::Ptr& pclData);

    void initPCLViewer(std::string name);
    void renderPCL(pcl::PointCloud<pcl::PointXYZ>::Ptr& pclData);
    void renderPCLRGBA(pcl::PointCloud<pcl::PointXYZRGBA>::Ptr& pclData);

private:
    std::unique_ptr<pcl::visualization::CloudViewer> cloudViewer_;
    std::unique_ptr<pcl::visualization::RangeImageVisualizer> rangeViewer_;
    std::unique_ptr<pcl::visualization::PCLVisualizer> pclViewer_;

    int cloudCount = 0;
};
}
