#include <iostream>
#include <pcl/point_cloud.h>
#include <fstream>
#include <string>
#include <vector>
#include <filesystem>
#include <pcl/io/pcd_io.h>

#include "read_and_write_point_cloud.h"
// 函数-------------------------------------------------------------
// 输出文件---------------------------------------------------------
// 应该整合一个函数，依据输入的write_file_name_的后缀名，输出对应的文件类型

// 输出为txt文件
bool ReadAndWritePointCloud::write_file_txt() {
    // 保证点云数据存在
    if (!cloud_) {
        std::cerr << "\n点云数据为空" << std::endl;
        return false;
    }
    const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud = cloud_;
    const std::string file_name = write_file_name_;

    // 获取文件路径，如果不存在的话，创建一个
    std::filesystem::path path(file_name);
    std::filesystem::path dir = path.parent_path();

    // 如果目录非空且不存在，则创建
    std::error_code ec;
    if (!dir.empty() && !std::filesystem::exists(dir)) {
        if (!std::filesystem::create_directories(dir, ec)) {
            std::cerr << "\n无法创建目录: " << dir << std::endl;
            return false;
        }
    }
    // 打开文件
    std::ofstream file(file_name);
    if (!file.is_open()) {
        std::cerr << "\n无法打开或创建文件: " << file_name << std::endl;
        return false;
    }

    // 将点云信息输出
    for (const auto& point : cloud->points) {
        float x = point.x;
        float y = point.y;
        float z = point.z;
        file << x << " " << y << " " << z << "\n";
    }
    file.close();

    std::cout << "\n输出成功！文件成功保存至：" << file_name << std::endl;

    return true;
}

// 输出为bin文件
// 输出为bin文件没有做剩余的维护，可能存在问题
bool ReadAndWritePointCloud::write_file_bin() {
    if (!cloud_) {
        std::cerr << "\n点云数据为空" << std::endl;
        return false;
    }
    const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud = cloud_;
    const std::string file_name = write_file_name_;

    // 确保目录存在
    std::filesystem::path path(file_name);
    std::filesystem::path dir = path.parent_path();

    if (!dir.empty() && !std::filesystem::exists(dir)) {
        std::error_code ec;
        if (!std::filesystem::create_directories(dir, ec)) {
            std::cerr << "\n无法创建目录: " << dir << " 错误: " << ec.message() << std::endl;
            return false;
        }
    }

    // 打开二进制文件
    std::ofstream file(file_name, std::ios::binary);
    if (!file.is_open()) {
        std::cerr << "\n无法打开或创建二进制文件: " << file_name << std::endl;
        return false;
    }

    uint32_t num_points = static_cast<uint32_t>(cloud->size());
    file.write(reinterpret_cast<const char*>(&num_points), sizeof(uint32_t));

    // 写入点云数据（每个点3个float）
    for (const auto& point : cloud->points) {
        float coordinates[3] = { point.x, point.y, point.z };
        file.write(reinterpret_cast<const char*>(coordinates), 3 * sizeof(float));
    }

    file.close();
    std::cout << "\n输出成功！文件成功保存至：" << file_name << std::endl;
    return true;
}

// 输出为ply文件
bool ReadAndWritePointCloud::write_file_ply() {
    if (!cloud_) {
        std::cerr << "\n点云数据为空" << std::endl;
        return false;
    }
    const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud = cloud_;
    const std::string file_name = write_file_name_;
    std::filesystem::path path(file_name);
    std::filesystem::path dir = path.parent_path();

    std::error_code ec;
    if (!dir.empty() && !std::filesystem::exists(dir, ec)) {
        if (!std::filesystem::create_directories(dir, ec)) {
            std::cerr << "\n无法创建目录: " << dir << std::endl;
            return false;
        }
    }

    std::ofstream file(file_name);
    if (!file.is_open()) {
        std::cerr << "\n无法打开文件: " << file_name << std::endl;
        return false;
    }

    size_t num_points = cloud->size();

    // PLY 头部
    file << "ply\n";
    file << "format ascii 1.0\n";
    file << "element vertex " << num_points << "\n";
    file << "property float x\n";
    file << "property float y\n";
    file << "property float z\n";
    file << "end_header\n";

    // 点数据
    for (const auto& point : cloud->points) {
        file << point.x << " " << point.y << " " << point.z << "\n";
    }
    return true;

    std::cout << "\n输出成功！文件成功保存至：" << file_name << std::endl;
}


// 输出为pcd文件
bool ReadAndWritePointCloud::write_file_pcd() {
    if (!cloud_) {
        std::cerr << "\n点云数据为空" << std::endl;
        return false;
    }
    const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud = cloud_;
    const std::string file_name = write_file_name_;

    // 创建目录（同上）
    std::filesystem::path path(file_name);
    std::filesystem::path dir = path.parent_path();
    std::error_code ec;
    if (!dir.empty() && !std::filesystem::exists(dir, ec)) {
        if (!std::filesystem::create_directories(dir, ec)) {
            std::cerr << "\n无法创建目录: " << dir << std::endl;
            return false;
        }
    }

    // 使用 PCL 写入（默认 binary compressed）
    if (pcl::io::savePCDFile(file_name, *cloud) == -1) {
        std::cerr << "\n无法保存 PCD 文件: " << file_name << std::endl;
        return false;
    }

    std::cout << "\n输出成功！文件成功保存至：" << file_name << std::endl;

    return true;
}

// 将点云输出为任意格式，依据文件名称末位决定
bool ReadAndWritePointCloud::write_file() {

    // 初始化，检测点云数据和存储路径是否存在
    if (!cloud_) {
        std::cerr << "\n点云数据为空" << std::endl;
        return false;
    }
    const pcl::PointCloud<pcl::PointXYZ>::Ptr cloud = cloud_;
    const std::string file_name = write_file_name_;
    // 创建目录
    std::filesystem::path path(file_name);
    std::filesystem::path dir = path.parent_path();
    std::error_code ec;
    if (!dir.empty() && !std::filesystem::exists(dir, ec)) {
        if (!std::filesystem::create_directories(dir, ec)) {
            std::cerr << "\n无法创建目录: " << dir << std::endl;
            return false;
        }
    }

    // 检测输入路径末位是什么
    std::string ext = path.extension().string();
    // 转为小写（兼容 .TXT、.Bin 等）
    std::transform(ext.begin(), ext.end(), ext.begin(),
        [](unsigned char c) { return std::tolower(c); });

    if (ext == ".txt") {
        return write_file_txt();
    }
    else if (ext == ".bin") {
        return write_file_bin();
    }
    else if (ext == ".ply") {
        return write_file_ply();
    }
    else if (ext == ".pcd") {
        return write_file_pcd();
    }
    else {
        std::cerr << "\n文件后缀错误，不支持" << ext << "格式！" << std::endl;
        return 0;
    }
    
}

// 输出文件结束------------------------------------------------------


// 输入文件----------------------------------------------------------
// 输入txt格式的点云文件
bool ReadAndWritePointCloud::read_file_txt() {
    const std::string file_name = read_file_name_;

    // 打开文件
    std::ifstream file(file_name);
    if (!file.is_open()) {
        std::cerr << "\n无法打开 TXT 文件: " << file_name << std::endl;
        return false;
    }

    //// 初始化点云（确保 cloud_ 是有效的指针）
    //if (!cloud_) {
    //    cloud_ = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    //}
    //else {
    //    cloud_->clear();
    //}

    std::string line;
    size_t line_number = 0;

    while (std::getline(file, line)) {
        ++line_number;
        // 跳过空行
        if (line.empty()) {
            continue;
        }

        std::istringstream iss(line);
        float x, y, z;
        if (!(iss >> x >> y >> z)) {
            std::cerr << "\n警告：第 " << line_number << " 行格式无效，跳过。内容: \"" << line << "\"" << std::endl;
            continue;
        }

        cloud_->push_back(pcl::PointXYZ(x, y, z));
    }

    std::filesystem::path file_path(file_name);
    std::string filename = file_path.filename().string();

    file.close();

    std::cout << "\nTXT 文件已加载: " << filename << " 点数: " << cloud_->size() << std::endl;
    return true;
}

// 输入bin格式的点云文件
bool ReadAndWritePointCloud::read_file_bin() {
    const std::string file_name = read_file_name_; // 假设你有一个成员变量 read_file_name_

    // 打开二进制文件
    std::ifstream file(file_name, std::ios::binary);
    if (!file.is_open()) {
        std::cerr << "\n无法打开 Bin 文件: " << file_name << std::endl;
        return false;
    }

    // 读取点数
    uint32_t num_points = 0;
    file.read(reinterpret_cast<char*>(&num_points), sizeof(uint32_t));
    if (file.gcount() != sizeof(uint32_t)) {
        std::cerr << "\n读取点数失败: 文件可能损坏或为空" << std::endl;
        file.close();
        return false;
    }

    //// 初始化点云（确保 cloud_ 是有效的指针）
    //if (!cloud_) {
    //    cloud_ = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    //}
    //else {
    //    cloud_->clear();
    //}
    cloud_->points.resize(num_points);
    cloud_->width = static_cast<uint32_t>(num_points);
    cloud_->height = 1;
    cloud_->is_dense = true; // 假设无 NaN，若后续有无效点可设为 false

    // 逐点读取 x, y, z
    for (size_t i = 0; i < num_points; ++i) {
        float coordinates[3];
        file.read(reinterpret_cast<char*>(coordinates), 3 * sizeof(float));
        if (file.gcount() != 3 * sizeof(float)) {
            std::cerr << "\n读取点数据不完整，期望 " << 3 * sizeof(float)
                << "\n 字节，实际读取 " << file.gcount() << " 字节" << std::endl;
            file.close();
            cloud_.reset(); // 清理不完整的点云
            return false;
        }
        cloud_->points[i].x = coordinates[0];
        cloud_->points[i].y = coordinates[1];
        cloud_->points[i].z = coordinates[2];
    }

    std::filesystem::path file_path(file_name);
    std::string filename = file_path.filename().string();

    file.close();
    std::cout << "\nBIN 文件已加载: " << filename << " 点数: " << cloud_->size() << std::endl;
    return true;
}

// 输入ply格式的点云文件
bool ReadAndWritePointCloud::read_file_ply() {
    const std::string file_name = read_file_name_;

    std::ifstream file(file_name);
    if (!file.is_open()) {
        std::cerr << "\n无法打开 PLY 文件: " << file_name << std::endl;
        return false;
    }

    std::string line;
    size_t num_points = 0;
    bool found_vertex_element = false;
    bool header_end = false;

    // 解析 PLY 头部
    while (std::getline(file, line)) {
        // 跳过空行和注释
        if (line.empty() || line[0] == '#') continue;

        std::istringstream iss(line);
        std::string token;
        iss >> token;

        if (token == "element") {
            std::string elem_type;
            size_t count;
            iss >> elem_type >> count;
            if (elem_type == "vertex") {
                num_points = count;
                found_vertex_element = true;
            }
        }
        else if (token == "end_header") {
            header_end = true;
            break;
        }
        // 忽略其他头部字段（如 property）
    }

    if (!header_end || !found_vertex_element || num_points == 0) {
        std::cerr << "\n无效的 PLY 文件头: " << file_name << std::endl;
        return false;
    }

    //// 初始化点云（确保 cloud_ 是有效的指针）
    //if (!cloud_) {
    //    cloud_ = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    //}
    //else {
    //    cloud_->clear();
    //}
    // 分配点云内存
    cloud_->points.resize(num_points);
    cloud_->width = static_cast<uint32_t>(num_points);
    cloud_->height = 1;
    cloud_->is_dense = true;

    // 读取点数据
    for (size_t i = 0; i < num_points; ++i) {
        if (!std::getline(file, line) || line.empty()) {
            std::cerr << "\nPLY 文件数据不足，期望 " << num_points << " 行，实际到第 " << i << " 行中断\n";
            cloud_.reset();
            return false;
        }

        std::istringstream iss(line);
        float x, y, z;
        if (!(iss >> x >> y >> z)) {
            std::cerr << "\nPLY 第 " << (i + 1) << " 行格式错误: \"" << line << "\"\n";
            cloud_.reset();
            return false;
        }
        cloud_->points[i].x = x;
        cloud_->points[i].y = y;
        cloud_->points[i].z = z;
    }

    std::filesystem::path file_path(file_name);
    std::string filename = file_path.filename().string();

    file.close();
    std::cout << "\nPLY 文件已加载: " << filename << std::endl
        << "     点数: " << cloud_->size() << std::endl;

    return true;
}

// 输入pcd格式的点云文件
bool ReadAndWritePointCloud::read_file_pcd() {
    const std::string file_name = read_file_name_; // 假设类中有 read_file_name_ 成员

    // 检查文件是否存在
    if (!std::filesystem::exists(file_name)) {
        std::cerr << "\nPCD 文件不存在: " << file_name << std::endl;
        return false;
    }

    //// 初始化点云（确保 cloud_ 是有效的指针）
    //if (!cloud_) {
    //    cloud_ = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    //}
    //else {
    //    cloud_->clear();
    //}

    // 使用 PCL 原生加载
    if (pcl::io::loadPCDFile(file_name, *cloud_) == -1) {
        std::cerr << "\n无法加载 PCD 文件: " << file_name << std::endl;
        cloud_.reset(); // 清理无效点云
        return false;
    }

    std::filesystem::path file_path(file_name);
    std::string filename = file_path.filename().string();

    std::cout << "\nPCD 文件加载成功: " << filename << std::endl
        << "     点数: " << cloud_->size() << std::endl;
    
    return true;
}

bool ReadAndWritePointCloud::read_file() {
    const std::string file_name = read_file_name_; // 假设类中有 read_file_name_ 成员

    // 检查文件是否存在
    if (!std::filesystem::exists(file_name)) {
        std::cerr << "\n文件不存在: " << file_name << std::endl;
        return false;
    }

    // 检测输入路径末位是什么
    std::filesystem::path path(file_name);
    std::string ext = path.extension().string();
    // 转为小写（兼容 .TXT、.Bin 等）
    std::transform(ext.begin(), ext.end(), ext.begin(),
        [](unsigned char c) { return std::tolower(c); });

    if (ext == ".txt") {
        return read_file_txt();
    }
    else if (ext == ".bin") {
        return read_file_bin();
    }
    else if (ext == ".ply") {
        return read_file_ply();
    }
    else if (ext == ".pcd") {
        return read_file_pcd();
    }
    else {
        std::cerr << "\n文件后缀错误，不支持" << ext << "格式" << std::endl;
        return 0;
    }
}

// 批量输入点云数据-----------------------------------------------------
// 想到两种方法
// 1.读取文件夹中所有的点云数据
// 2.以追加方式读取每一个点云文件的数据
// 先做第一种方法吧

// 批量读取txt格式的点云
bool ReadAndWritePointCloud::read_file_all_txt() {
    const std::string file_path = read_file_path_;

    // 检查路径是否存在
    if (!std::filesystem::exists(file_path) || !std::filesystem::is_directory(file_path)) {
        std::cerr << "\n错误：路径不存在或不是目录: " << file_path << std::endl;
        return false;
    }

    std::vector<std::string> txt_files;

    // 遍历文件夹中的所有 .txt 文件
    for (const auto& entry : std::filesystem::directory_iterator(file_path)) {
        if (entry.is_regular_file()) {
            std::string ext = entry.path().extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(),
                [](unsigned char c) { return std::tolower(c); });
            if (ext == ".txt") {
                txt_files.push_back(entry.path().string());
            }
        }
    }

    if (txt_files.empty()) {
        std::cout << "\n警告：在 " << file_path << " 中未找到任何 .txt 文件。\n";
        cloud_ = nullptr;
        return true;
    }

    //// 初始化点云
    //if (!cloud_) {
    //    cloud_ = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    //}
    //else {
    //    cloud_->clear();
    //}

    int total_points = 0;
    std::cout << "\n找到 " << txt_files.size() << " 个 TXT 文件，开始合并...\n";

    for (const auto& file_path : txt_files) {
        std::ifstream file(file_path);

        if (!file.is_open()) {
            std::cerr << "    无法打开文件: " << file_path << std::endl;
            continue;
        }

        std::string line;
        size_t line_number = 0;
        int file_points = 0;

        while (std::getline(file, line)) {
            ++line_number;

            if (line.empty()) {
                continue;
            }

            std::istringstream iss(line);
            float x, y, z;
            if (!(iss >> x >> y >> z)) {
                std::cerr << "    警告：文件 " << file_path
                    << "     第 " << line_number << " 行格式无效，跳过。内容: \""
                    << line << "\"" << std::endl;
                continue;
            }

            cloud_->push_back(pcl::PointXYZ(x, y, z));
            file_points++;
        }

        file.close();  // 正确：关闭文件流
        total_points += file_points;

        std::cout << "    已加载: " << file_path << " (" << file_points << " 点)\n";
    }

    cloud_->width = static_cast<uint32_t>(cloud_->points.size());
    cloud_->height = 1;
    cloud_->is_dense = false;

    std::cout << "    合并完成！总点数: " << total_points << std::endl;
    return true;
}

// 批量读取bin格式的点云
// bin文件读取代码没有优化，也没有测试能否使用
bool ReadAndWritePointCloud::read_file_all_bin() {
    const std::string file_path = read_file_path_;

    // 检查路径是否存在
    if (!std::filesystem::exists(file_path) || !std::filesystem::is_directory(file_path)) {
        std::cerr << "\n错误：路径不存在或不是目录: " << file_path << std::endl;
        return false;
    }

    std::vector<std::string> bin_files;

    // 遍历文件夹中的所有 .bin 文件
    for (const auto& entry : std::filesystem::directory_iterator(file_path)) {
        if (entry.is_regular_file()) {
            std::string ext = entry.path().extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(),
                [](unsigned char c) { return std::tolower(c); });
            if (ext == ".bin") {
                bin_files.push_back(entry.path().string());
            }
        }
    }

    if (bin_files.empty()) {
        std::cout << "\n警告：在 " << file_path << " 中未找到任何 .bin 文件。\n";
        cloud_ = nullptr;
        return true; // 视为成功（空结果）
    }

    //// 初始化点云
    //if (!cloud_) {
    //    cloud_ = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    //}
    //else {
    //    cloud_->clear();
    //}

    size_t total_points = 0;
    std::cout << "\n找到 " << bin_files.size() << " 个 BIN 文件，开始合并...\n";

    for (const auto& bin_file_path : bin_files) {
        // 打开二进制文件
        std::ifstream file(bin_file_path, std::ios::binary);
        if (!file.is_open()) {
            std::cerr << "    无法打开 Bin 文件: " << bin_file_path << std::endl;
            continue;
        }

        // 读取点数
        uint32_t num_points = 0;
        file.read(reinterpret_cast<char*>(&num_points), sizeof(uint32_t));
        if (file.gcount() != sizeof(uint32_t)) {
            std::cerr << "    读取点数失败，文件可能损坏: " << bin_file_path << std::endl;
            file.close();
            continue;
        }

        // 记录当前点云的起始大小
        size_t start_idx = cloud_->points.size();

        // 调整点云大小以容纳新点
        cloud_->points.resize(start_idx + num_points);

        // 逐点读取 x, y, z
        size_t points_read = 0;
        bool read_success = true;

        for (size_t i = 0; i < num_points; ++i) {
            float coordinates[3];
            file.read(reinterpret_cast<char*>(coordinates), 3 * sizeof(float));

            if (file.gcount() != 3 * sizeof(float)) {
                std::cerr << "    读取点数据不完整，文件: " << bin_file_path
                    << "，期望读取点 " << num_points
                    << "，在第 " << i << " 个点时失败" << std::endl;
                read_success = false;
                break;
            }

            cloud_->points[start_idx + i].x = coordinates[0];
            cloud_->points[start_idx + i].y = coordinates[1];
            cloud_->points[start_idx + i].z = coordinates[2];
            points_read++;
        }

        file.close();

        if (!read_success) {
            // 如果读取失败，回退已分配的空间
            cloud_->points.resize(start_idx);
            std::cerr << "    跳过损坏的文件: " << bin_file_path << std::endl;
            continue;
        }

        total_points += points_read;
        std::cout << "    已加载: " << bin_file_path << " (" << points_read << " 点)\n";
    }

    // 更新点云属性
    cloud_->width = static_cast<uint32_t>(cloud_->points.size());
    cloud_->height = 1;
    cloud_->is_dense = false; // 合并多个文件，设为非密集更安全

    std::cout << "    合并完成！总点数: " << cloud_->size() << std::endl;
    return true;
}

// 批量读取ply格式的点云
bool ReadAndWritePointCloud::read_file_all_ply() {
    const std::string file_path = read_file_path_;

    // 检查路径是否存在
    if (!std::filesystem::exists(file_path) || !std::filesystem::is_directory(file_path)) {
        std::cerr << "\n错误：路径不存在或不是目录: " << file_path << std::endl;
        return false;
    }

    std::vector<std::string> ply_files;

    // 遍历文件夹中的所有 .ply 文件
    for (const auto& entry : std::filesystem::directory_iterator(file_path)) {
        if (entry.is_regular_file()) {
            std::string ext = entry.path().extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(),
                [](unsigned char c) { return std::tolower(c); });
            if (ext == ".ply") {
                ply_files.push_back(entry.path().string());
            }
        }
    }

    if (ply_files.empty()) {
        std::cout << "\n警告：在 " << file_path << " 中未找到任何 .ply 文件。\n";
        cloud_ = nullptr;
        return true; // 视为成功（空结果）
    }

    //// 初始化点云
    //if (!cloud_) {
    //    cloud_ = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    //}
    //else {
    //    cloud_->clear();
    //}

    size_t total_points = 0;
    std::cout << "\n找到 " << ply_files.size() << " 个 PLY 文件，开始合并...\n";

    for (const auto& ply_file_path : ply_files) {
        std::ifstream file(ply_file_path);
        if (!file.is_open()) {
            std::cerr << "    无法打开 PLY 文件: " << ply_file_path << std::endl;
            continue;
        }

        std::string line;
        bool header_ended = false;
        size_t num_points = 0;
        size_t points_read = 0;

        // 记录当前点云的起始大小
        size_t start_idx = cloud_->points.size();

        // 解析 PLY 头部
        while (std::getline(file, line)) {
            if (line == "end_header") {
                header_ended = true;
                break;
            }

            // 解析顶点数量
            if (line.find("element vertex") == 0) {
                std::istringstream iss(line);
                std::string token;
                iss >> token >> token >> num_points; // "element vertex 123"
            }

            // 可以在这里解析其他属性，但为了简化，我们只读 xyz
        }

        if (!header_ended) {
            std::cerr << "    PLY 文件格式错误，找不到 end_header: " << ply_file_path << std::endl;
            file.close();
            continue;
        }

        if (num_points == 0) {
            std::cerr << "    PLY 文件中点数为 0: " << ply_file_path << std::endl;
            file.close();
            continue;
        }

        // 调整点云大小以容纳新点
        cloud_->points.resize(start_idx + num_points);

        // 读取点数据
        for (size_t i = 0; i < num_points; ++i) {
            if (!std::getline(file, line)) {
                std::cerr << "    PLY 文件点数据不完整: " << ply_file_path << std::endl;
                break;
            }

            std::istringstream iss(line);
            float x, y, z;
            if (iss >> x >> y >> z) {
                cloud_->points[start_idx + points_read].x = x;
                cloud_->points[start_idx + points_read].y = y;
                cloud_->points[start_idx + points_read].z = z;
                points_read++;
            }
        }

        file.close();

        if (points_read < num_points) {
            // 如果读取不完整，回退已分配的空间
            cloud_->points.resize(start_idx);
            std::cerr << "    跳过损坏的文件: " << ply_file_path
                << " (期望 " << num_points << " 点，实际读取 " << points_read << " 点)" << std::endl;
            continue;
        }

        total_points += points_read;
        std::cout << "    已加载: " << ply_file_path << " (" << points_read << " 点)\n";
    }

    // 更新点云属性
    cloud_->width = static_cast<uint32_t>(cloud_->points.size());
    cloud_->height = 1;
    cloud_->is_dense = false; // 合并多个文件，设为非密集更安全

    std::cout << "    合并完成！总点数: " << cloud_->size() << std::endl;
    return true;
}

// 批量读取pcd格式的点云
bool ReadAndWritePointCloud::read_file_all_pcd() {
    const std::string file_path = read_file_path_;

    // 检查路径是否存在
    if (!std::filesystem::exists(file_path) || !std::filesystem::is_directory(file_path)) {
        std::cerr << "\n错误：路径不存在或不是目录: " << file_path << std::endl;
        return false;
    }

    std::vector<std::string> pcd_files;

    // 遍历文件夹中的所有 .pcd 文件
    for (const auto& entry : std::filesystem::directory_iterator(file_path)) {
        if (entry.is_regular_file()) {
            std::string ext = entry.path().extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(),
                [](unsigned char c) { return std::tolower(c); });
            if (ext == ".pcd") {
                pcd_files.push_back(entry.path().string());
            }
        }
    }

    if (pcd_files.empty()) {
        std::cout << "    警告：在 " << file_path << " 中未找到任何 .pcd 文件。\n";
        cloud_ = nullptr;
        return true; // 视为成功（空结果）
    }

    //// 初始化点云
    //if (!cloud_) {
    //    cloud_ = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    //}
    //else {
    //    cloud_->clear();
    //}

    size_t total_points = 0;
    int success_count = 0;
    std::cout << "    找到 " << pcd_files.size() << " 个 PCD 文件，开始合并...\n";

    for (const auto& pcd_file_path : pcd_files) {
        // 创建临时点云读取当前文件
        pcl::PointCloud<pcl::PointXYZ>::Ptr temp_cloud(new pcl::PointCloud<pcl::PointXYZ>);

        // 使用 PCL 内置函数读取 PCD 文件
        if (pcl::io::loadPCDFile(pcd_file_path, *temp_cloud) == -1) {
            std::cerr << "    无法读取 PCD 文件: " << pcd_file_path << std::endl;
            continue;
        }

        if (temp_cloud->empty()) {
            std::cerr << "    PCD 文件为空: " << pcd_file_path << std::endl;
            continue;
        }

        // 合并点云
        *cloud_ += *temp_cloud;
        total_points += temp_cloud->size();
        success_count++;

        std::cout << "    已加载: " << pcd_file_path << " (" << temp_cloud->size() << " 点)\n";
    }

    if (success_count == 0) {
        std::cerr << "    错误：没有成功读取任何 PCD 文件" << std::endl;
        cloud_ = nullptr;
        return false;
    }

    // 更新点云属性
    cloud_->width = static_cast<uint32_t>(cloud_->points.size());
    cloud_->height = 1;
    cloud_->is_dense = false; // 合并多个文件，设为非密集更安全

    std::cout << "    合并完成！成功读取 " << success_count << " 个文件，总点数: " << cloud_->size() << std::endl;
    return true;
}

// 批量读取任意格式的点云
bool ReadAndWritePointCloud::read_file_all() {
    const std::string file_path = read_file_path_;

    // 检查路径是否存在
    if (!std::filesystem::exists(file_path) || !std::filesystem::is_directory(file_path)) {
        std::cerr << "\n错误：路径不存在或不是目录: " << file_path << std::endl;
        return false;
    }

    // 按格式分类存储文件
    std::vector<std::string> txt_files;
    std::vector<std::string> pcd_files;
    std::vector<std::string> bin_files;
    std::vector<std::string> ply_files;

    int total_file_count = 0;

    // 遍历文件夹中的所有文件
    for (const auto& entry : std::filesystem::directory_iterator(file_path)) {
        if (entry.is_regular_file()) {
            std::string ext = entry.path().extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(),
                [](unsigned char c) { return std::tolower(c); });

            // 根据扩展名分类
            if (ext == ".txt") {
                txt_files.push_back(entry.path().string());
                total_file_count++;
            }
            else if (ext == ".pcd") {
                pcd_files.push_back(entry.path().string());
                total_file_count++;
            }
            else if (ext == ".bin") {
                bin_files.push_back(entry.path().string());
                total_file_count++;
            }
            else if (ext == ".ply") {
                ply_files.push_back(entry.path().string());
                total_file_count++;
            }
        }
    }

    if (total_file_count == 0) {
        std::cout << "\n警告：在 " << file_path << " 中未找到任何支持的文件（.txt, .pcd, .bin, .ply）。\n";
        cloud_ = nullptr;
        return true; // 视为成功（空结果）
    }

    //// 初始化点云
    //if (!cloud_) {
    //    cloud_ = pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    //}
    //else {
    //    cloud_->clear();
    //}

    size_t total_points = 0;
    int success_count = 0;

    std::cout << "    找到 " << total_file_count << " 个支持的文件，开始合并...\n";
    std::cout << "    文件分布：TXT: " << txt_files.size()
        << ", PCD: " << pcd_files.size()
        << ", BIN: " << bin_files.size()
        << ", PLY: " << ply_files.size() << std::endl;

    // 1. 读取所有 TXT 文件
    if (!txt_files.empty()) {
        std::cout << "\n--- 处理 TXT 文件 ---\n";
        for (const auto& file : txt_files) {
            pcl::PointCloud<pcl::PointXYZ>::Ptr temp_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            ReadAndWritePointCloud temp_reader(temp_cloud);
            temp_reader.read_file_name_ = file;
            std::filesystem::path file_path(file);
            std::string filename = file_path.filename().string();

            if (temp_reader.read_file_txt()) {
                *cloud_ += *temp_reader.cloud_;
                total_points += temp_reader.cloud_->size();
                success_count++;

            }
            else {
                std::cerr << "跳过 TXT 文件: " << filename << std::endl;
            }
        }
    }

    // 2. 读取所有 PCD 文件（使用 PCL 内置函数）
    if (!pcd_files.empty()) {
        std::cout << "\n--- 处理 PCD 文件 ---\n";
        for (const auto& file : pcd_files) {
            pcl::PointCloud<pcl::PointXYZ>::Ptr temp_cloud(new pcl::PointCloud<pcl::PointXYZ>);

            // 获取文件名（不含路径）
            std::filesystem::path file_path(file);
            std::string filename = file_path.filename().string();

            if (pcl::io::loadPCDFile(file, *temp_cloud) == 0 && !temp_cloud->empty()) {
                *cloud_ += *temp_cloud;
                total_points += temp_cloud->size();
                success_count++;
                std::cout << "PCD 文件已加载: " << filename << " 点数：" << temp_cloud->size() << std::endl;
            }
            else {
                std::cerr << "跳过 PCD 文件: " << filename << std::endl;
            }
        }
    }

    // 3. 读取所有 BIN 文件（自定义二进制格式）
    if (!bin_files.empty()) {
        std::cout << "\n--- 处理 BIN 文件 ---\n";
        for (const auto& file : bin_files) {
            pcl::PointCloud<pcl::PointXYZ>::Ptr temp_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            ReadAndWritePointCloud temp_reader(temp_cloud);
            temp_reader.read_file_name_ = file;

            // 获取文件名（不含路径）
            std::filesystem::path file_path(file);
            std::string filename = file_path.filename().string();

            if (temp_reader.read_file_bin()) {
                *cloud_ += *temp_reader.cloud_;
                total_points += temp_reader.cloud_->size();
                success_count++;
            }
            else {
                std::cerr << "跳过 BIN 文件: " << filename << std::endl;
            }
        }
    }

    // 4. 读取所有 PLY 文件
    if (!ply_files.empty()) {
        std::cout << "\n--- 处理 PLY 文件 ---\n";
        for (const auto& file : ply_files) {
            pcl::PointCloud<pcl::PointXYZ>::Ptr temp_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
            ReadAndWritePointCloud temp_reader(temp_cloud);
            temp_reader.read_file_name_ = file;

            // 获取文件名（不含路径）
            std::filesystem::path file_path(file);
            std::string filename = file_path.filename().string();

            if (temp_reader.read_file_ply()) {
                *cloud_ += *temp_reader.cloud_;
                total_points += temp_reader.cloud_->size();
                success_count++;
            }
            else {
                std::cerr << "跳过 PLY 文件: " << filename << std::endl;
            }
        }
    }

    if (success_count == 0) {
        std::cerr << "\n错误：没有成功读取任何文件" << std::endl;
        cloud_ = nullptr;
        return false;
    }

    // 更新点云属性
    cloud_->width = static_cast<uint32_t>(cloud_->points.size());
    cloud_->height = 1;
    cloud_->is_dense = false;

    std::cout << "\n========================================\n";
    std::cout << "合并完成！\n";
    std::cout << "成功读取: " << success_count << " / " << total_file_count << " 个文件\n";
    std::cout << "总点数: " << cloud_->size() << std::endl;
    std::cout << "========================================\n\n";

    return true;
}
