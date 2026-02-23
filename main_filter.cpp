#include <iostream>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <memory>

#include"point_cloud_all.h"

void main() {
    std::string read_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022202";
    std::string write_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022202";
    std::string read_file_name = read_file_path + "\\point_cloud.pcd";
    std::string write_file_name = write_file_path + "\\result.pcd";

    PointAll cloud_1;
    
    cloud_1.ReadAndWritePointCloud.read_file_name_ = read_file_name;
    cloud_1.ReadAndWritePointCloud.read_file();

    //// 统计滤波
    //cloud_1.FilterPointCloud.statistics_filter_point_num_threshold_ = 50;
    //cloud_1.FilterPointCloud.statistics_filter_tolerance_ = 1;
    //cloud_1.FilterPointCloud.statistics_filter();

    //// 平面滤波
    //cloud_1.FilterPointCloud.filter_point_center_ = pcl::PointXYZ(0, 0, 0);
    //cloud_1.FilterPointCloud.plane_filter_XOY_thickness_ = 2;
    //cloud_1.FilterPointCloud.plane_filter_XOY();
    
    // 空间滤波，采用正方体
    cloud_1.FilterPointCloud.filter_point_center_ = pcl::PointXYZ(0, 0, 0);
    cloud_1.FilterPointCloud.space_filter_cube_X_length_ = 10;
    cloud_1.FilterPointCloud.space_filter_cube_Y_length_ = 10;
    cloud_1.FilterPointCloud.space_filter_cube_Z_length_ = 10;
    cloud_1.FilterPointCloud.space_filter_cube();

    cloud_1.ReadAndWritePointCloud.write_file_name_ = write_file_name;
    cloud_1.ReadAndWritePointCloud.write_file();
}