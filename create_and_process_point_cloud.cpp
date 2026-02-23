#include <iostream>
#include <pcl/point_cloud.h>
#include <cmath>  
#include <random> 
#include <vector>
#include <pcl/kdtree/kdtree_flann.h>

#include "create_and_process_point_cloud.h"

// 函数--------------------------------------------------------
// 生成函数----------------------------------------
/*
名称：creat_ball_surface_point_cloud
作用：创建一个球状点云，所有的点都在球的表面
*/
void CreateAndProcessPointCloud::create_ball_surface_point_cloud() {
	// 设置初始值
	const float ball_radius = create_ball_radius_;
	const int point_num = create_point_num_;
	const pcl::PointXYZ center_point = create_center_point_;
	// 点云设置，预分配内存
	cloud_->points.resize(point_num);
	cloud_->width = static_cast<uint32_t>(point_num);
	cloud_->height = 1;
	cloud_->is_dense = true; // 声明该点云不包含无效点

	// 生成随机点云位置
	// 1. 创建随机设备（用于种子）
	std::random_device rd;
	// 2. 创建梅森旋转引擎（高质量伪随机数生成器）
	std::mt19937 gen(rd());
	// 3. 定义均匀分布
	std::uniform_real_distribution<float> dis1(0, M_PI);
	std::uniform_real_distribution<float> dis2(0, 2 * M_PI);
	for (int i = 0; i < point_num; i++) {
		float theta = dis1(gen);
		float phi = dis2(gen);

		float x = ball_radius * sin(theta) * cos(phi);
		float y = ball_radius * sin(theta) * sin(phi);
		float z = ball_radius * cos(theta);

		cloud_->points[i].x = center_point.x + x;
		cloud_->points[i].y = center_point.y + y;
		cloud_->points[i].z = center_point.z + z;
	}


	std::cout << "表面球点云创建成功！"
		<< "    点数：        " << cloud_->size() << std::endl
		<< "    半径：        " << ball_radius << std::endl
		<< "    中心点坐标：  " << "(" << center_point.x << "," << center_point.y << "," << center_point.z << ")"
		<< std::endl;
}

/*
名称：creat_ball_entity_point_cloud
作用：创建一个球状点云，点分布在球的内部和表面
注释：这个函数生成的点云的点应该会导致大部分点在球的内部，表面点分布过少，后续需要优化
*/
void CreateAndProcessPointCloud::create_ball_entity_point_cloud(){
	// 设置初始值
	const float ball_radius = create_ball_radius_;
	const int point_num = create_point_num_;
	const pcl::PointXYZ center_point = create_center_point_;
	// 点云设置，预分配内存
	cloud_->points.resize(point_num);
	cloud_->width = static_cast<uint32_t>(point_num);
	cloud_->height = 1;
	cloud_->is_dense = true; // 声明该点云不包含无效点

	// 生成随机点云位置
	// 1. 创建随机设备（用于种子）
	std::random_device rd;
	// 2. 创建梅森旋转引擎（高质量伪随机数生成器）
	std::mt19937 gen(rd());
	// 3. 定义均匀分布
	std::uniform_real_distribution<float> dis1(0, M_PI);
	std::uniform_real_distribution<float> dis2(0, 2 * M_PI);
	std::uniform_real_distribution<float> dis3(0, ball_radius);

	for (int i = 0; i < point_num; i++) {
		float theta = dis1(gen);
		float phi = dis2(gen);
		float one_point_radius = dis3(gen);

		float x = one_point_radius * sin(theta) * cos(phi);
		float y = one_point_radius * sin(theta) * sin(phi);
		float z = one_point_radius * cos(theta);

		cloud_->points[i].x = center_point.x + x;
		cloud_->points[i].y = center_point.y + y;
		cloud_->points[i].z = center_point.z + z;
	}


	std::cout << "\n实心球点云创建成功！"
		<< "    点数：       " << cloud_->size()
		<< "    半径：       " << ball_radius
		<< "    中心点坐标： " << "(" << center_point.x << "," << center_point.y << "," << center_point.z << ")"
		<< std::endl;
}

/*
名称：creat_rectangle_point_cloud
作用：创建一个矩形点云，z方向有+-thickness_variation / 2 mm的厚度波动
注释：后续会添加一个角度变化值，使这个平面可以在各个方向倾斜
*/
void CreateAndProcessPointCloud::create_rectangle_point_cloud() {
	// 定义参数
	const pcl::PointXYZ center_point = create_center_point_;
	const float create_rectangle_X_length = create_rectangle_X_length_;
	const float create_rectangle_Y_length = create_rectangle_Y_length_;
	const float create_rectangle_Z_length = create_rectangle_Z_length_;
	const int point_num = create_point_num_;

	// 点云设置，预分配内存
	cloud_->points.resize(point_num);
	cloud_->width = static_cast<uint32_t>(point_num);
	cloud_->height = 1;
	cloud_->is_dense = true; // 声明该点云不包含无效点

	// 生成随机点云位置
	// 1. 创建随机设备（用于种子）
	std::random_device rd;
	// 2. 创建梅森旋转引擎（高质量伪随机数生成器）
	std::mt19937 gen(rd());
	// 3. 定义均匀分布
	std::uniform_real_distribution<float> dis1(-create_rectangle_X_length / 2, create_rectangle_X_length / 2);
	std::uniform_real_distribution<float> dis2(-create_rectangle_Y_length / 2, create_rectangle_Y_length / 2);
	std::uniform_real_distribution<float> dis3(-create_rectangle_Z_length / 2, create_rectangle_Z_length / 2);

	for (int i = 0; i < point_num; i++) {
		float x = dis1(gen);
		float y = dis2(gen);
		float z = dis3(gen);

		cloud_->points[i].x = center_point.x + x;
		cloud_->points[i].y = center_point.y + y;
		cloud_->points[i].z = center_point.z + z;
	}

	std::cout << "\n创建矩形点云成功" << std::endl
		<< "    点数：   " << cloud_->size() << std::endl
		<< "    X长度：  " << create_rectangle_X_length << std::endl
		<< "    Y长度：  " << create_rectangle_Y_length << std::endl
		<< "    Z长度：  " << create_rectangle_Z_length << std::endl
		<< "    Z长度：  " << "(" << center_point.x << ", " << center_point.y << ", " << center_point.z << ")"
		<< std::endl;
}

// 创建一个射线点云
// 中心点就是射线点云的起点
void CreateAndProcessPointCloud::create_ray_point_cloud() {
	const float ray_length = create_ray_length_;
	const Eigen::Vector3f ray_direction_vector = create_ray_direction_vector_.normalized();
	const pcl::PointXYZ center_point = create_center_point_;
	const int point_num = create_point_num_;

	float step_distance = ray_length / point_num;

	for (int i = 0;i < point_num; i++) {
		pcl::PointXYZ temp_point;
		temp_point.x = center_point.x + ray_direction_vector.x() * step_distance * i;
		temp_point.y = center_point.y + ray_direction_vector.y() * step_distance * i;
		temp_point.z = center_point.z + ray_direction_vector.z() * step_distance * i;
		cloud_->push_back(temp_point);
	}

	std::cout << "\n创建射线点云成功\n" 
		<< "	点云数量： " << point_num << "\n"
		<< "	射线起点： " << "(" << center_point.x << ", " << center_point.y << ", " << center_point.z << ")\n"
		<< "	方向向量： " << "(" << ray_direction_vector.x() << ", " << ray_direction_vector.y() << ", " << ray_direction_vector.z() << ")"
		<< std::endl;
}

void CreateAndProcessPointCloud::add_point_cloud() {
	
	const pcl::PointCloud<pcl::PointXYZ>::Ptr add_cloud = add_cloud_;

	cloud_->reserve(cloud_->size() + add_cloud_->size());
	cloud_->insert(cloud_->end(), add_cloud_->begin(), add_cloud_->end());
	
	std::cout << "\n添加点云成功！" << std::endl
		<< "    添加：" << add_cloud->size() << "个点" << std::endl
		<< "    共有：" << cloud_->size() << "个点" << std::endl;
}

// 这个是AI写的，没有进行优化
void CreateAndProcessPointCloud::delete_point_cloud() {
	if (!cloud_ || cloud_->empty()) return;
	if (!delete_cloud_ || delete_cloud_->empty()) return;

	pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
	kdtree.setInputCloud(cloud_);

	std::vector<int> indices;
	std::vector<float> sqr_distances;

	pcl::PointCloud<pcl::PointXYZ>::Ptr remaining(new pcl::PointCloud<pcl::PointXYZ>);

	for (const auto& pt : *cloud_) {
		if (kdtree.nearestKSearch(pt, 1, indices, sqr_distances) > 0) {
			float min_dist = std::sqrt(sqr_distances[0]);
			bool found = false;
			for (const auto& del_pt : *delete_cloud_) {
				float dx = pt.x - del_pt.x;
				float dy = pt.y - del_pt.y;
				float dz = pt.z - del_pt.z;
				if (std::sqrt(dx * dx + dy * dy + dz * dz) < 1e-6) {  // 阈值可调
					found = true;
					break;
				}
			}
			if (!found) remaining->push_back(pt);
		}
	}

	*cloud_ = *remaining;
	std::cout << "\n删除完成，剩余点数:  " << cloud_->size() << std::endl;
}

// 处理函数-----------------------------------------------------
// 用于给点云进行额外处理
// 圆柱形挖孔函数
void CreateAndProcessPointCloud::process_cylinder_hole() {
	const float process_cylinder_radius = process_cylinder_radius_;
	const float process_culinder_height = process_cylinder_height_;
	const pcl::PointXYZ process_center_point = process_center_point_;
	const std::string process_cylinder_direction = process_cylinder_direction_;
	int retain_point_num = 0;

	// 测圆柱的方向输入是否正确
	if (process_cylinder_direction.size() != 1) {
		std::cerr << "\n输入方向错误，输入长度错误，必须是X，Y，Z或x，y，z中的一个！" << std::endl;
	}

	auto temp_cloud = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);// 创建一个独立的点云文件，用于覆盖

	// 判断这个点是否在圆柱内
	// 处理X方向
	if (process_cylinder_direction == "x" || process_cylinder_direction == "X") {
		for (int i = 0;i < cloud_->points.size();i++) {
			float temp_point_x = cloud_->points[i].x;
			float temp_point_y = cloud_->points[i].y;
			float temp_point_z = cloud_->points[i].z;

			float temp_x = temp_point_x - process_center_point.x;
			float temp_y = temp_point_y - process_center_point.y;
			float temp_z = temp_point_z - process_center_point.z;

			float judge_radius = sqrt(pow(temp_y, 2) + pow(temp_z, 2));
			float judge_height = abs(temp_x);

			if (judge_radius > process_cylinder_radius || judge_height > (process_culinder_height / 2)) {
				temp_cloud->push_back(cloud_->points[i]);
				retain_point_num++;
			}
		}
	}
	// 处理Y方向
	else if (process_cylinder_direction == "y" || process_cylinder_direction == "Y") {
		for (int i = 0;i < cloud_->points.size();i++) {
			float temp_point_x = cloud_->points[i].x;
			float temp_point_y = cloud_->points[i].y;
			float temp_point_z = cloud_->points[i].z;

			float temp_x = temp_point_x - process_center_point.x;
			float temp_y = temp_point_y - process_center_point.y;
			float temp_z = temp_point_z - process_center_point.z;

			float judge_radius = sqrt(pow(temp_x, 2) + pow(temp_z, 2));
			float judge_height = abs(temp_y);

			if (judge_radius > process_cylinder_radius || judge_height > (process_culinder_height / 2)) {
				temp_cloud->push_back(cloud_->points[i]);
				retain_point_num++;
			}
		}
	}
	// 处理Z方向
	else if (process_cylinder_direction == "z" || process_cylinder_direction == "Z") {
		for (int i = 0;i < cloud_->points.size();i++) {
			float temp_point_x = cloud_->points[i].x;
			float temp_point_y = cloud_->points[i].y;
			float temp_point_z = cloud_->points[i].z;

			float temp_x = temp_point_x - process_center_point.x;
			float temp_y = temp_point_y - process_center_point.y;
			float temp_z = temp_point_z - process_center_point.z;

			float judge_radius = sqrt(pow(temp_x, 2) + pow(temp_y, 2));
			float judge_height = abs(temp_z);

			if (judge_radius > process_cylinder_radius || judge_height > (process_culinder_height / 2)) {
				temp_cloud->push_back(cloud_->points[i]);
				retain_point_num++;
			}
		}
	}
	// 方向输入错误
	else {
		std::cerr << "\n输入方向错误，系统无法识别，必须是X，Y，Z或x，y，z中的一个！" << std::endl;
	}

	cloud_->swap(*temp_cloud);
	std::cout << "\n处理成功，共保留： " << retain_point_num << " 个点" << std::endl;
}