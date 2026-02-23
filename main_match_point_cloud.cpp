#include <iostream>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <memory>

#include"point_cloud_all.h"

void main() {

	std::string read_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022203";
	std::string write_file_path = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\26022203";
	std::string read_file_name_1 = read_file_path + "\\rabbit_1.pcd";
	std::string read_file_name_2 = read_file_path + "\\rabbit_2.pcd";
	std::string read_file_name_3 = read_file_path + "\\rabbit_3.pcd";
	std::string write_file_name_1= write_file_path + "\\boundary_2";
	std::string write_file_name_2 = write_file_path + "\\circle.pcd";

	PointAll cloud_1, cloud_2;

	cloud_1.ReadAndWritePointCloud.read_file_name_ = read_file_name_1;
	cloud_1.ReadAndWritePointCloud.read_file();

	cloud_2.ReadAndWritePointCloud.read_file_name_ = read_file_name_3;
	cloud_2.ReadAndWritePointCloud.read_file();

	cloud_1.MatchPointCloud.match_target_cloud_ = cloud_2.cloud_;
	cloud_1.MatchPointCloud.match_ICP();


}