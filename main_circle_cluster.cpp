#include <iostream>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <memory>

#include"point_cloud_all.h"

void main() {

    std::string read_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022201";
    std::string write_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022201";
    std::string write_file_name_1 = write_file_path + "\\result_ball_";
    std::string write_file_name = write_file_path + "\\result_ball_all.pcd";

    PointAll cloud_1;

    cloud_1.ReadAndWritePointCloud.read_file_path_ = read_file_path;
    cloud_1.ReadAndWritePointCloud.read_file_all();

    cloud_1.ReadAndWritePointCloud.write_file_name_ = write_file_name;
    cloud_1.ReadAndWritePointCloud.write_file();

    cloud_1.SeparateAndFitPointCloud.separate_KD_Tree_cluster_min_point_num_ = 10;
    cloud_1.SeparateAndFitPointCloud.separate_KD_Tree_cluster_tolerance_ = 5;
    cloud_1.SeparateAndFitPointCloud.separate_KD_Tree();

    for (int i = 0;i < cloud_1.SeparateAndFitPointCloud.separate_KD_Tree_cluster_ptr_vector_.size();i++) {
        PointAll cloud_temp;
        cloud_temp.cloud_ = cloud_1.SeparateAndFitPointCloud.separate_KD_Tree_cluster_ptr_vector_[i];
        cloud_temp.ReadAndWritePointCloud.write_file_name_ = write_file_name_1 + std::to_string(i + 1) + ".pcd";
        cloud_temp.ReadAndWritePointCloud.write_file();
    }

}