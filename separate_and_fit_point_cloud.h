#pragma once

#include <pcl/point_cloud.h>

struct SeparateAndFitPointCloud {
	pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_;

    // AC边界检测
    float edge_detect_AC_normal_vector_radius_; // AC方法中法向量半径，越大计算时间越长，对平面点云结果基本没有影响，默认10
    int edge_detect_AC_k_point_num_; // AC方法中最少聚类点的数量，越大条件越苛刻，计算结果越少，默认30
    float edge_detect_AC_angle_threshold_; // AC方法中检测边缘角度阈值，越大条件越苛刻，计算结果越少，默认M_PI * 0.8
    // KD-Tree聚类
    float separate_KD_Tree_cluster_tolerance_; // KD-Tree方法中聚类距离，距离越大越容易聚类，默认5
    int separate_KD_Tree_cluster_min_point_num_; // KD-Tree方法中聚类最小点数，点数越大越难聚类，默认10
    std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> separate_KD_Tree_cluster_ptr_vector_; // KD-Tree分离后的点云簇指针容器
    // RANSAC拟合3D圆
    int fit_3D_circle_RANSAC_iteration_count_; // RANSAC拟合3D圆迭代次数，默认100
    float fit_3D_circle_RANSAC_distance_threshold_; // RANSAC拟合3D圆距离阈值，默认0.05
    pcl::PointCloud<pcl::PointXYZ>::Ptr fit_3D_circle_RANSAC_cloud_; // RANSAC拟合3D圆点云容器，作为输出使用
    // RANSAC拟合平面
    float fit_plane_RANSAC_distance_threshold_; // RANSAC拟合平面距离阈值，默认0.01
    int fit_plane_RANSAC_iteration_count_; // RANSAC拟合平面最大迭代次数，默认为100
    pcl::PointCloud<pcl::PointXYZ>::Ptr fit_plane_RANSAC_cloud_; // RANSAC拟合平面点云容器，作为输出使用

	SeparateAndFitPointCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
		: cloud_(cloud)
	{
        edge_detect_AC_normal_vector_radius_ = 20;
        edge_detect_AC_k_point_num_ = 20;
        edge_detect_AC_angle_threshold_ = M_PI * 0.6;
        separate_KD_Tree_cluster_tolerance_ = 5;
        separate_KD_Tree_cluster_min_point_num_ = 10;
        fit_3D_circle_RANSAC_iteration_count_ = 100;
        fit_3D_circle_RANSAC_distance_threshold_ = 0.05;
        fit_3D_circle_RANSAC_cloud_ = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        fit_plane_RANSAC_distance_threshold_ = 0.01;
        fit_plane_RANSAC_iteration_count_ = 100;
	}

    // 边缘检测，采用AC方法，尚未实现圆孔提取
    void edge_detect_AC();

    // 对点云进行聚类
    void separate_KD_Tree();

    // 通过RANSAC算法拟合3D圆
    void fit_3D_circle_RANSAC();

    // 通过最小二乘法拟合3D圆
    void fit_3D_circle_least_square();

    // 通过RANSAC算法拟合平面
    void fit_plane_RANSAC();

    // 通过最小二乘法拟合平面
    void fit_plane_least_square();
};