#pragma once

#include <pcl/point_cloud.h>

struct ReadAndWritePointCloud {
    // 设置参数
    pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud_; // 点云容器
    std::string write_file_path_; // 输出文件路径
    std::string read_file_path_; // 读取文件路径
    std::string write_file_name_; // 输出文件名称
    std::string read_file_name_; // 读取文件名称
    

    // 构造函数，初始化参数
    ReadAndWritePointCloud(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud)
        : cloud_(cloud)
    {
        write_file_path_ = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\default";
        read_file_path_ = "C:\\Users\\13516\\Desktop\\Project\\CProject\\Point_cloud_process_practice\\sample\\default";
        write_file_name_ = write_file_path_ + "\\point_cloud.txt";
        read_file_name_ = read_file_path_ + "\\point_cloud.txt";

    }

    // 输出点云-----------------------------------
    // 将点云输出为txt格式
    bool write_file_txt();
    // 将点云输出为bin格式
    bool write_file_bin();
    // 将点云输出为ply格式
    bool write_file_ply();
    // 将点云输出为pcd格式
    bool write_file_pcd();
    // 将点云输出为任意格式，依据文件名称末位决定
    bool write_file();

    // 输入点云-----------------------------------
    // 输入txt格式的点云
    bool read_file_txt();
    // 输入bin格式的点云
    bool read_file_bin();
    // 输入ply格式的点云
    bool read_file_ply();
    // 输入pcd格式的点云
    bool read_file_pcd();
    // 输入任意格式的点云，依据文件名称末位决定
    bool read_file();

    // 批量输入点云-------------------------------
    // 批量读取txt格式的点云
    bool read_file_all_txt();
    // 批量读取bin格式的点云
    bool read_file_all_bin();
    // 批量读取ply格式的点云
    bool read_file_all_ply();
    // 批量读取pcd格式的点云
    bool read_file_all_pcd();
    // 批量读取任意格式的点云
    bool read_file_all();
};