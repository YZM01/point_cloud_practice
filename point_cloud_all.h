#pragma once

#include <pcl/point_cloud.h>

#include"create_and_process_point_cloud.h"
#include"read_and_write_point_cloud.h"
#include"filter_point_cloud.h"
#include"match_point_cloud.h"
#include"separate_and_fit_point_cloud.h"
#include"visualize_point_cloud.h"

struct PointAll {

	pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_; // 点云容器

	// CreatePointCloud用于创建各种点云，以及对点云进行额外处理
	// 主要分为1、创造点云。 2、添加或删除点云。 3、对点云进行额外处理
	CreateAndProcessPointCloud  CreateAndProcessPointCloud;

	// ReadAndWritePointCloud用于读取和输出点云文件
	ReadAndWritePointCloud ReadAndWritePointCloud;

	// FilterPointCloud用于对点云进行滤波
	FilterPointCloud FilterPointCloud;

	// SeparateAndFitPointCloud用于对点云进行分离和拟合
	SeparateAndFitPointCloud SeparateAndFitPointCloud;

	// VisualizePointCloud用于对点云进行可视化，后续可能添加为不同点云上色的函数
	VisualizePointCloud VisualizePointCloud;

	// MatchPointCloud用于对不同点云进行配准
	MatchPointCloud MatchPointCloud;


	// 参数值初始化
	PointAll()
		: cloud_(std::make_shared<pcl::PointCloud<pcl::PointXYZ>>()),
		CreateAndProcessPointCloud(cloud_),
		ReadAndWritePointCloud(cloud_),
		FilterPointCloud(cloud_),
		SeparateAndFitPointCloud(cloud_),
		VisualizePointCloud(cloud_),
		MatchPointCloud(cloud_)
	{

	}


};