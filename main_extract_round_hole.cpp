#include <iostream>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <memory>

#include"point_cloud_all.h"


void main() {

	std::string read_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022201";
	std::string write_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022201";
	std::string read_file_name = read_file_path + "\\rectangle_2.pcd";
	std::string write_file_name = write_file_path + "\\boundary_2";
	std::string write_file_name_1 = write_file_path + "\\boundary.pcd";

	PointAll cloud_1;

	cloud_1.ReadAndWritePointCloud.read_file_name_ = read_file_name;
	cloud_1.ReadAndWritePointCloud.read_file();

	// AC检测边界
	cloud_1.SeparateAndFitPointCloud.edge_detect_AC_k_point_num_ = 30;
	cloud_1.SeparateAndFitPointCloud.edge_detect_AC_normal_vector_radius_ = 5;
	cloud_1.SeparateAndFitPointCloud.edge_detect_AC_angle_threshold_ = M_PI * 0.8;
	cloud_1.SeparateAndFitPointCloud.edge_detect_AC();

	//KD-Tree分离边界
	cloud_1.SeparateAndFitPointCloud.separate_KD_Tree_cluster_min_point_num_ = 10;
	cloud_1.SeparateAndFitPointCloud.separate_KD_Tree_cluster_tolerance_ = 5;
	cloud_1.SeparateAndFitPointCloud.separate_KD_Tree();

	// 分别输出所有的边界点云
	for (int i = 0;i < cloud_1.SeparateAndFitPointCloud.separate_KD_Tree_cluster_ptr_vector_.size();i++) {
		PointAll cloud_2;
		cloud_2.cloud_ = cloud_1.SeparateAndFitPointCloud.separate_KD_Tree_cluster_ptr_vector_[i];
		cloud_2.ReadAndWritePointCloud.write_file_name_ = write_file_name + std::to_string(i) + ".pcd";
		cloud_2.ReadAndWritePointCloud.write_file();
	}

	// 输出整个边界点云
	cloud_1.ReadAndWritePointCloud.write_file_name_ = write_file_name_1;
	cloud_1.ReadAndWritePointCloud.write_file();

}