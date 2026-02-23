#include <iostream>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>


#include"point_cloud_all.h"

void main() {
    // 创建一个指向点云对象的智能指针
    std::string read_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022202";
    std::string write_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022202";
    std::string write_file_name_1 = write_file_path + "\\point_cloud.pcd";
    std::string write_file_name_2 = write_file_path + "\\ball_2.pcd";

    PointAll cloud_1;
    
    cloud_1.CreateAndProcessPointCloud.create_point_num_ = 10000;
    cloud_1.CreateAndProcessPointCloud.create_center_point_ = pcl::PointXYZ(0, 0, 0);
    cloud_1.CreateAndProcessPointCloud.create_ball_radius_ = 10;
    cloud_1.CreateAndProcessPointCloud.create_ball_surface_point_cloud();

    cloud_1.CreateAndProcessPointCloud.create_point_num_ = 200;
    cloud_1.CreateAndProcessPointCloud.create_ray_length_ = 50;
    cloud_1.CreateAndProcessPointCloud.create_ray_direction_vector_ = Eigen::Vector3f(1, 1, 1);
    cloud_1.CreateAndProcessPointCloud.create_ray_point_cloud();

    cloud_1.ReadAndWritePointCloud.write_file_name_ = write_file_name_1;
    cloud_1.ReadAndWritePointCloud.write_file();

}