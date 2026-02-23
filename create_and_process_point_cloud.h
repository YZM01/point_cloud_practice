#pragma once

//#include <pcl/point_cloud.h>

// 定义结构体
struct CreateAndProcessPointCloud {
    // 生成函数--------------------------------------------
    pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_; // 点云容器
    pcl::PointXYZ create_center_point_; // 生成点云中心点，默认为(0.0, 0.0, 0.0)
    int create_point_num_; // 生成点云点数，默认为10000
    // 生成球
    float create_ball_radius_; // 生成球半径，默认为5.0
    // 生成矩形点云
    float create_rectangle_X_length_; // 生成矩形点云长度，默认为100.0
    float create_rectangle_Y_length_; // 生成矩形点云宽度，默认为100.0
    float create_rectangle_Z_length_; // 生成矩形点云厚度，默认为2.0
    // 生成射线
    float create_ray_length_; // 射线长度，默认为50.0
    Eigen::Vector3f create_ray_direction_vector_; // 射线方向，输入后会进行归一化，默认为(1.0, 1.0, 1.0)

    // 添加和删除点云函数----------------------------------
    pcl::PointCloud<pcl::PointXYZ>::Ptr add_cloud_; // 需要添加的点云
    pcl::PointCloud<pcl::PointXYZ>::Ptr delete_cloud_; // 需要删除的点云

    // 处理函数--------------------------------------------
    pcl::PointXYZ process_center_point_; // 对点云任何处理所需的中心点，默认为(0.0, 0.0, 0.0)

    // 圆柱挖孔
    float process_cylinder_radius_; // 对点云挖孔所需的圆柱的半径，默认为10.0
    float process_cylinder_height_; // 对点云挖孔所需的圆孔的高度，默认为10.0
    std::string process_cylinder_direction_;

    // 构造函数
    CreateAndProcessPointCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
        :cloud_(cloud)
    {
        create_center_point_ = pcl::PointXYZ(0.0f, 0.0f, 0.0f);
        create_point_num_ = 10000;
        
        create_ball_radius_ = 5;
        create_rectangle_X_length_ = 100;
        create_rectangle_Y_length_ = 100;
        create_rectangle_Z_length_ = 2;
        create_ray_length_ = 50;
        create_ray_direction_vector_ = Eigen::Vector3f(1, 1, 1);

        process_center_point_ = pcl::PointXYZ(0.0f, 0.0f, 0.0f);
        process_cylinder_radius_ = 10;
        process_cylinder_height_ = 10;
        process_cylinder_direction_ = "z";
    }

    // 成员函数声明
    // 生成函数----------------------------------------
    // 生成球表面点云
    void create_ball_surface_point_cloud();

    // 生成球内部点云
    void create_ball_entity_point_cloud();

    // 生成矩形点云
    void create_rectangle_point_cloud();

    // 生成射线点云
    void create_ray_point_cloud();

    // 添加函数和删除函数------------------------------
    // 添加一个点云
    void add_point_cloud();

    // 删除相同的点云
    void delete_point_cloud();

    // 处理函数----------------------------------------
    // 给点云挖圆柱形的孔
    void process_cylinder_hole();
};

