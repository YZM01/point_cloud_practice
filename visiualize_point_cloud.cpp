#include <pcl/visualization/pcl_visualizer.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <iostream>

#include"visualize_point_cloud.h"

void VisualizePointCloud::visualize_point_cloud() {
    if (!cloud_ || cloud_->empty()) {
        std::cerr << "Point cloud is empty\n";
        return;
    }

    pcl::visualization::PCLVisualizer::Ptr viewer(
        new pcl::visualization::PCLVisualizer("Point Cloud Viewer")
    );

    viewer->setBackgroundColor(0, 0, 0);
    viewer->addPointCloud<pcl::PointXYZ>(cloud_, "cloud");
    viewer->setPointCloudRenderingProperties(
        pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "cloud"
    );
    viewer->addCoordinateSystem(1.0);
    viewer->initCameraParameters();

    viewer->spin();
}