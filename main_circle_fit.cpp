#include <iostream>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <memory>

#include"point_cloud_all.h"

void main() {

	std::string read_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022101";
	std::string write_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022101";
	std::string read_file_name = read_file_path + "\\boundary_21.pcd";
	std::string write_file_name = write_file_path + "\\boundary_2";
	std::string write_file_name_1 = write_file_path + "\\circle.pcd";

	PointAll cloud_1;

	cloud_1.ReadAndWritePointCloud.read_file_name_ = read_file_name;
	cloud_1.ReadAndWritePointCloud.read_file();

	cloud_1.SeparateAndFitPointCloud.fit_3D_circle_RANSAC();
	cloud_1.SeparateAndFitPointCloud.fit_3D_circle_least_square();

	//PointAll cloud_2;
	//
	//cloud_2.cloud_ = cloud_1.ProcessPointCloud.process_3D_circle_cloud_;
	//
	//cloud_2.ReadAndWritePointCloud.write_file_name_ = write_file_name_1;
	//cloud_2.ReadAndWritePointCloud.write_file();

}