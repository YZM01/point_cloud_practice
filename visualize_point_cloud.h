#pragma once

#include <pcl/point_cloud.h>

struct VisualizePointCloud {
	pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_;

	VisualizePointCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
		: cloud_(cloud)
	{

	}

	void visualize_point_cloud();
};