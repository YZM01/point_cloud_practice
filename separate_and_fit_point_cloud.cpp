#include <iostream>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/features/normal_3d.h>
#include <pcl/features/boundary.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/common/centroid.h>
#include <vector>
#include <cmath>
#include <memory>
#include <pcl/sample_consensus/ransac.h>
#include <pcl/sample_consensus/sac_model_circle3D.h> // 拟合3D圆
#include <pcl/point_cloud.h>
#include <Eigen/SVD>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/common/impl/io.hpp>

#include"separate_and_fit_point_cloud.h"

// 边缘检测，采用AC 方法，并未实现圆孔提取，需要进一步通过KD-Tree分离
// AC 方法的原理详见 https://blog.csdn.net/weixin_39354845/article/details/134382732
// 这个代码来自于文章中，未进行优化
void SeparateAndFitPointCloud::edge_detect_AC() {
	const int edge_detect_AC_k_point_num = edge_detect_AC_k_point_num_;
	const int edge_detect_AC_angle_threshold = edge_detect_AC_angle_threshold_;
	const double edge_detect_AC_normal_vector_radius = edge_detect_AC_normal_vector_radius_;


	// 1 计算法向量
	pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
	pcl::PointCloud<pcl::Normal>::Ptr  normals(new  pcl::PointCloud<pcl::Normal>);
	pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> normalEstimation;
	normalEstimation.setInputCloud(cloud_);
	normalEstimation.setSearchMethod(tree);
	normalEstimation.setRadiusSearch(edge_detect_AC_normal_vector_radius);  // 法向量的半径
	normalEstimation.compute(*normals);

	/*pcl计算边界*/
	pcl::PointCloud<pcl::Boundary>::Ptr boundaries(new pcl::PointCloud<pcl::Boundary>); //声明一个boundary类指针，作为返回值
	boundaries->points.resize(cloud_->size()); //初始化大小
	pcl::BoundaryEstimation<pcl::PointXYZ, pcl::Normal, pcl::Boundary> boundary_estimation; //声明一个BoundaryEstimation类
	boundary_estimation.setInputCloud(cloud_); //设置输入点云
	boundary_estimation.setInputNormals(normals); //设置输入法线
	pcl::search::KdTree<pcl::PointXYZ>::Ptr kdtree_ptr(new pcl::search::KdTree<pcl::PointXYZ>);
	boundary_estimation.setSearchMethod(kdtree_ptr); //设置搜寻k近邻的方式
	boundary_estimation.setKSearch(edge_detect_AC_k_point_num); //设置k近邻数量
	boundary_estimation.setAngleThreshold(edge_detect_AC_angle_threshold); //设置角度阈值，大于阈值为边界
	boundary_estimation.compute(*boundaries); //计算点云边界，结果保存在boundaries中

	pcl::PointCloud<pcl::PointXYZ>::Ptr temp_cloud(new pcl::PointCloud<pcl::PointXYZ>);
	for (size_t i = 0; i < boundaries->points.size(); i++) {
		if (boundaries->points[i].boundary_point != 0) {
			temp_cloud->push_back(cloud_->points[i]);
		}
	}
	cloud_ = temp_cloud;

	std::cout << "边界提取成功，边界点云的点数：" << cloud_->size() << std::endl;
}

// KD-Tree算法，实现聚类分离
void SeparateAndFitPointCloud::separate_KD_Tree() {
	const float separate_KD_Tree_cluster_tolerance = separate_KD_Tree_cluster_tolerance_;
	const int separate_KD_Tree_cluster_min_point_num = separate_KD_Tree_cluster_min_point_num_;
	pcl::search::KdTree<pcl::PointXYZ>::Ptr kd_tree(new pcl::search::KdTree<pcl::PointXYZ>); //创建kdtree

	kd_tree->setInputCloud(cloud_);
	std::vector<pcl::PointIndices>cluster_indices;//点索引
	pcl::EuclideanClusterExtraction<pcl::PointXYZ>ec;//创建欧式聚类
	ec.setClusterTolerance(separate_KD_Tree_cluster_tolerance);//聚类容忍度
	ec.setMinClusterSize(separate_KD_Tree_cluster_min_point_num);//最小聚类点数量
	ec.setMaxClusterSize(cloud_->size());//最大聚类点数量
	ec.setSearchMethod(kd_tree);//搜索方式
	ec.setInputCloud(cloud_);
	ec.extract(cluster_indices);

	if (cluster_indices.size() == 0) {
		std::cout << "分离失败，点云数据读取错误！" << std::endl;
	}
	else if (cluster_indices.size() == 0) {
		std::cout << "分离失败，点云仍被认为是一个整体！" << std::endl;
	}
	else {
		std::cout << "\n分离成功，输出了" << cluster_indices.size() << "个点云\n" << std::endl;

		// 只有在认为是多个点云簇的时候才会输出
		for (size_t i = 0; i < cluster_indices.size(); ++i) {
			// 创建新的点云保存当前聚类
			pcl::PointCloud<pcl::PointXYZ>::Ptr cluster_cloud(new pcl::PointCloud<pcl::PointXYZ>);

			// 提取当前聚类的点
			for (int idx : cluster_indices[i].indices) {
				cluster_cloud->push_back(cloud_->points[idx]);
			}
			separate_KD_Tree_cluster_ptr_vector_.push_back(cluster_cloud);
		}
	}
}

void SeparateAndFitPointCloud::fit_3D_circle_RANSAC() {

	const int fit_3D_circle_RANSAC_iteration_count = fit_3D_circle_RANSAC_iteration_count_;
	const float fit_3D_circle_RANSAC_distance_threshold = fit_3D_circle_RANSAC_distance_threshold_;

	pcl::SampleConsensusModelCircle3D<pcl::PointXYZ>::Ptr model_circle3D(new pcl::SampleConsensusModelCircle3D<pcl::PointXYZ>(cloud_));
	pcl::RandomSampleConsensus<pcl::PointXYZ> ransac(model_circle3D);
	ransac.setDistanceThreshold(fit_3D_circle_RANSAC_distance_threshold);	        // 距离阈值，与模型距离小于0.05的点作为内点
	ransac.setMaxIterations(fit_3D_circle_RANSAC_iteration_count);		        // 最大迭代次数
	ransac.computeModel();				        // 拟合3D圆
	pcl::IndicesPtr inliers(new std::vector <int>());// 存储内点索引的向量
	ransac.getInliers(*inliers);			    // 提取内点对应的索引

	//----------------根据索引提取圆上的点-------------------------

	pcl::copyPointCloud<pcl::PointXYZ>(*cloud_, *inliers, *fit_3D_circle_RANSAC_cloud_);

	Eigen::VectorXf coeff;
	ransac.getModelCoefficients(coeff);

	std::cout << "\nRANSAC 拟合3D圆" << std::endl
		<< " 圆心坐标  ：(" << coeff[0] << ", " << coeff[1] << ", " << coeff[2] << ")" << std::endl
		<< " 半径      ：" << coeff[3] << std::endl
		<< " 法向量    ：(" << coeff[4] << ", " << coeff[5] << ", " << coeff[6] << ")" << std::endl;


}

/*
最小二乘拟合3D圆
先拟合一个平面，再将所有的点投影到这个平面上去，在拟合出在这个平面下的圆的方程
*/
void SeparateAndFitPointCloud::fit_3D_circle_least_square() {

	Eigen::Vector3f center;
	float radius;
	Eigen::Vector3f normal;

	// 计算三维质心
	Eigen::Vector4f centroid_4d;
	pcl::compute3DCentroid(*cloud_, centroid_4d);
	Eigen::Vector3f c = centroid_4d.head<3>();

	// 2. 中心化 + 构建协方差矩阵
	Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
	for (const auto& pt : cloud_->points) {
		Eigen::Vector3f q(pt.x - c.x(), pt.y - c.y(), pt.z - c.z());
		cov += q * q.transpose();
	}
	cov /= static_cast<float>(cloud_->size());

	// 3. SVD 求平面法向量（最小奇异值对应的向量）
	Eigen::JacobiSVD<Eigen::Matrix3f> svd(cov, Eigen::ComputeFullV);
	normal = svd.matrixV().col(2);          // 最后一列 → 法向量
	normal.normalize();                     // 确保单位向量

	// 4. 构建平面上的两个正交基向量 u, v
	Eigen::Vector3f arbitrary = (std::abs(normal.z()) < 0.9f)
		? Eigen::Vector3f(0, 0, 1)
		: Eigen::Vector3f(0, 1, 0);
	Eigen::Vector3f u = normal.cross(arbitrary).normalized();
	Eigen::Vector3f v = normal.cross(u).normalized();

	// 5. 投影到 2D 平面坐标
	std::vector<Eigen::Vector2f> pts2d;
	pts2d.reserve(cloud_->size());
	for (const auto& pt : cloud_->points) {
		Eigen::Vector3f q(pt.x - c.x(), pt.y - c.y(), pt.z - c.z());
		float x2 = q.dot(u);
		float y2 = q.dot(v);
		pts2d.emplace_back(x2, y2);
	}

	// 6. 2D 线性最小二乘圆拟合 (x² + y² + D x + E y + F = 0)
	const size_t n = pts2d.size();
	Eigen::MatrixXf A(n, 3);
	Eigen::VectorXf b(n);

	for (size_t i = 0; i < n; ++i) {
		float x = pts2d[i].x();
		float y = pts2d[i].y();
		A(i, 0) = x;
		A(i, 1) = y;
		A(i, 2) = 1.0f;
		b(i) = -(x * x + y * y);
	}

	// 最小二乘解 [D, E, F]^T
	Eigen::Vector3f sol = A.colPivHouseholderQr().solve(b);
	float D = sol(0);
	float E = sol(1);
	float F = sol(2);

	// 7. 计算圆心（在2D平面坐标下）和半径
	float cx_2d = -D / 2.0f;
	float cy_2d = -E / 2.0f;
	float r_sq = cx_2d * cx_2d + cy_2d * cy_2d - F;

	if (r_sq <= 0.0f) {
		std::cerr << "计算得到的半径平方 <= 0，可能点几乎共线或数据异常\n";
	}

	radius = std::sqrt(r_sq);

	// 8. 转回 3D 坐标
	center = c + cx_2d * u + cy_2d * v;

	std::cout << "\n最小二乘法 拟合3D圆\n";
	std::cout << "  圆心     : (" << center.x() << ", " << center.y() << ", " << center.z() << ")\n";
	std::cout << "  半径     : " << radius << "\n";
	std::cout << "  法向量   : (" << normal.x() << ", " << normal.y() << ", " << normal.z() << ")\n";

}

void SeparateAndFitPointCloud::fit_plane_RANSAC() {

	const float fit_plane_RANSAC_distance_threshold = fit_plane_RANSAC_distance_threshold_;
	const int fit_plane_RANSAC_iteration_count = fit_plane_RANSAC_iteration_count_;

	// 创建 RANSAC 分割器
	pcl::SACSegmentation<pcl::PointXYZ> seg;
	seg.setOptimizeCoefficients(true);  // 优化系数
	seg.setModelType(pcl::SACMODEL_PLANE);  // 模型为平面
	seg.setMethodType(pcl::SAC_RANSAC);  // 方法为 RANSAC
	seg.setDistanceThreshold(fit_plane_RANSAC_distance_threshold);  // 内点阈值（根据点云噪声调整，例如 1cm）
	seg.setMaxIterations(fit_plane_RANSAC_iteration_count);

	// 输入点云
	seg.setInputCloud(cloud_);

	// 输出：模型系数和内点索引
	pcl::ModelCoefficients::Ptr coefficients(new pcl::ModelCoefficients);
	pcl::PointIndices::Ptr inliers(new pcl::PointIndices);
	seg.segment(*inliers, *coefficients);

	// 检查是否成功拟合（coefficients 应有 4 个值：A, B, C, D）
	if (coefficients->values.size() == 4) {
		float A = coefficients->values[0];
		float B = coefficients->values[1];
		float C = coefficients->values[2];
		float D = coefficients->values[3];

		// 输出到控制台（平面方程: A x + B y + C z + D = 0）
		std::cout << "\nRANSAC法 拟合平面\n"
			<< "  A = " << A
			<< "\n  B = " << B
			<< "\n  C = " << C
			<< "\n  D = " << D
			<< std::endl;

		pcl::copyPointCloud(*cloud_, *inliers, *fit_plane_RANSAC_cloud_);
	}
	else {
		std::cout << "Failed to fit plane using RANSAC." << std::endl;
	}
}

void SeparateAndFitPointCloud::fit_plane_least_square()
{
	if (!cloud_ || cloud_->empty())
	{
		std::cout << "点云输入错误，无法拟合平面" << std::endl;
		return;
	}

	// 步骤 1: 计算质心（centroid）
	Eigen::Vector4f centroid_4d;
	pcl::compute3DCentroid(*cloud_, centroid_4d);
	Eigen::Vector3f centroid = centroid_4d.head<3>();

	// 步骤 2: 计算中心化后的协方差矩阵
	Eigen::Matrix3f covariance;
	pcl::computeCovarianceMatrixNormalized(*cloud_, centroid_4d, covariance);

	// 步骤 3: 特征分解，得到法向量（对应最小特征值的特征向量）
	Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eigen_solver(covariance, Eigen::ComputeEigenvectors);
	if (eigen_solver.info() != Eigen::Success)
	{
		std::cout << "Eigen decomposition failed." << std::endl;
		return;
	}

	// 最小特征值对应的特征向量就是平面法向量（因为点到平面的距离平方和最小）
	Eigen::Vector3f normal = eigen_solver.eigenvectors().col(0);  // 第0列是最小特征值对应的向量

	// 步骤 4: 计算 D（平面方程：Ax + By + Cz + D = 0）
	// 因为点 (x,y,z) 满足 normal · (point - centroid) = 0
	// 所以 normal · point = normal · centroid
	// 即 A x + B y + C z = -D，其中 D = - normal · centroid
	float D = -normal.dot(centroid);

	// 可选：归一化法向量（让 ||normal|| = 1）
	normal.normalize();

	// 步骤 5: 输出结果
	std::cout << "\n最小二乘法 拟合平面\n"
		<< "  A = " << normal.x() << "\n"
		<< "  B = " << normal.y() << "\n"
		<< "  C = " << normal.z() << "\n"
		<< "  D = " << D << "\n"
		<< std::endl;
}