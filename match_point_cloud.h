#pragma once

#include <pcl/point_cloud.h>


struct MatchPointCloud {
	pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_;
	pcl::PointCloud<pcl::PointXYZ>::Ptr match_target_cloud_; // 目标点云

	// ICP匹配算法
	int match_ICP_iteration_threshold_; // ICP迭代次数，默认为100
	float match_ICP_distance_threshold_; // 两点云之间的最大距离，默认为30

	MatchPointCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
	: cloud_(cloud)
	{
		match_target_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
		match_ICP_iteration_threshold_ = 100;
		match_ICP_distance_threshold_ = 30;
	}

	// 匹配算法
	void match_ICP();

};