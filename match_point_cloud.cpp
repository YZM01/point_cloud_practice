#include <pcl/registration/icp.h>

#include"match_point_cloud.h"



void MatchPointCloud::match_ICP() {

    const int match_ICP_iteration_threshold = match_ICP_iteration_threshold_;
    const float match_ICP_distance_threshold = match_ICP_distance_threshold_;

    if (!cloud_ || cloud_->empty()) {
        std::cerr << "Source cloud empty\n";
        return;
    }
    if (!match_target_cloud_ || match_target_cloud_->empty()) {
        std::cerr << "Target cloud empty\n";
        return;
    }

    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    icp.setInputSource(cloud_);
    icp.setInputTarget(match_target_cloud_);
    icp.setMaximumIterations(match_ICP_iteration_threshold);
    icp.setTransformationEpsilon(1e-9);
    icp.setEuclideanFitnessEpsilon(1e-6);
    icp.setMaxCorrespondenceDistance(match_ICP_distance_threshold);

    pcl::PointCloud<pcl::PointXYZ> Final;
    icp.align(Final);

    if (icp.hasConverged()) {
        std::cout << "\n匹配成功！" << std::endl
            << "    误差评分（越小越好）：   " << icp.getFitnessScore() << "\n"
            << "    转换矩阵：\n" << icp.getFinalTransformation() << "\n";
    }
    else {
        std::cout << "\n合并失败！\n";
    }
}