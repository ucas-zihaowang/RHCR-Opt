
#include <ros/ros.h>
#include <plan_env/grid_map.h>
#include <fstream>
#include <iomanip>
#include <string>

#include <nlohmann/json.hpp>
using json = nlohmann::json;

GridMap::Ptr grid_map_;
std::vector<Eigen::Vector3d> start_pts, target_pts;
std::vector<Eigen::Vector3d> all_pts;
Eigen::Vector3d map_size;
int agent_num = 0;
int instance_num = 0;

ros::Timer exec_timer_;
ros::Publisher starts_pub;
ros::Publisher goals_pub;



// 1为launch文件, 2为mission文件
#define OUTPUT_FILE


// 基于ROS可视化起点和终点
void displayPoint(ros::Publisher &pub, Eigen::Vector3d point, Eigen::Vector4d color, const double scale, int id)
{
    visualization_msgs::Marker sphere;
    sphere.header.frame_id = "world";
    sphere.header.stamp = ros::Time::now();
    sphere.type = visualization_msgs::Marker::SPHERE;
    sphere.action = visualization_msgs::Marker::ADD;
    sphere.id = id;

    sphere.pose.orientation.w = 1.0;
    sphere.color.r = color(0);
    sphere.color.g = color(1);
    sphere.color.b = color(2);
    sphere.color.a = color(3);
    sphere.scale.x = scale;
    sphere.scale.y = scale;
    sphere.scale.z = scale;
    sphere.pose.position.x = point(0);
    sphere.pose.position.y = point(1);
    sphere.pose.position.z = point(2);
    pub.publish(sphere);
}

// 生成范围内的随机数
void genRandomPoint(Eigen::Vector3d &pt)
{
    // 生成随机数
    std::random_device rd;
    std::mt19937 gen(rd());
    // 0.5是为了位置不太靠近边缘
    std::uniform_real_distribution<double> dist(-map_size(0)/2+0.5, map_size(0)/2-0.5);
    pt(0) = std::round ( dist(gen) * 100 ) / 100;
    std::uniform_real_distribution<double> dist2(-map_size(1)/2+0.5, map_size(1)/2-0.5);
    pt(1) = std::round ( dist2(gen) * 100 ) / 100;
    pt(2) = 1.0;
}

// 检测与过去所有的生成随机数是否发生碰撞
bool checkCollisionWithAllPt(Eigen::Vector3d pt)
{
    int sz = all_pts.size();
    for( int i = 0; i < sz; i++ )
    {
        double distance = (all_pts[i] - pt).norm();
        if ( distance < 0.6 )
            return true; 
    }
    return false;
}

// 检测起点和终点距离
bool checkTwoPointDistance(Eigen::Vector3d pt1, Eigen::Vector3d pt2)
{
    double distance = ( pt1 - pt2 ).norm();
    if ( distance <= 0.25 * map_size(0) || distance >= 0.75 * map_size(0) )
        return true;
    return false;
}

void execFSMCallback(const ros::TimerEvent &e)
{
    exec_timer_.stop();

    // 读取地图数据，了解地图大小
    map_size = grid_map_->mp_.map_size_;
    // std::cout << "map size: " << map_size.transpose() << std::endl;

    for( int ins = 0; ins < instance_num; ins++)
    {
        start_pts.resize(agent_num);
        target_pts.resize(agent_num);
        all_pts.clear();
        for (int i = 0; i < agent_num; i++)
        {
            // 随机生成一个不与障碍物碰撞的点, 不与已经生成点发生碰撞的点
            Eigen::Vector3d pt1;
            do
            {
                genRandomPoint(pt1);
            } while ( grid_map_->getInflateOccupancy(pt1) ||  checkCollisionWithAllPt(pt1) );

            // std::cout << "pt1: " <<  pt1.transpose() << std::endl;
            start_pts[i] = pt1;
            all_pts.push_back(pt1);

            Eigen::Vector3d pt2;
            // 随机生成一个不与障碍物碰撞的点, 不与已经生成点发生碰撞的点， 并且与起点距离
            do
            {
                genRandomPoint(pt2);
            } while ( grid_map_->getInflateOccupancy(pt2) ||  checkCollisionWithAllPt(pt2) || checkTwoPointDistance(pt1, pt2) );

            // std::cout << "pt2: " <<  pt2.transpose() << std::endl;

            // std::cout << "dis: " << (pt1-pt2).norm() << std::endl;
            target_pts[i] = pt2;
            all_pts.push_back(pt2);
        }

        for (int i = 0; i < agent_num; i++)
        {
            // 可视化起始点和目标点, 起始点和目标点颜色不一致
            displayPoint(starts_pub, start_pts[i], Eigen::Vector4d(0, 0, 1.0, 1), 0.3, i);
            displayPoint(goals_pub, target_pts[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i + agent_num);

            // 可视化起始点和目标点, 起始点和目标点颜色一致
            // displayPoint( starts_pub, start_pts[i], Eigen::Vector4d(0,0.5,0.5,1), 0.3, i );
            // displayPoint( goals_pub, target_pts[i], Eigen::Vector4d(0,0.5,0.5,1), 0.3, i+agent_num );
        }

#ifdef OUTPUT_FILE
        // 第一种地图: 然后生成launch文件的代码即可。
        // 创建并打开launch文件
        std::string FILE_PATH = "/home/hao/Desktop/WorkBench/prj2/maps/";
        std::string middlename = "map" + std::to_string(int(map_size(0))) + "by" + std::to_string(int(map_size(1))) + "by" + std::to_string(int(map_size(2))) + "agents" + std::to_string(agent_num) + "exp" + std::to_string(ins);
        std::string fname = FILE_PATH + middlename  + ".launch";
        std::ofstream launch_file(fname);
        if ( !launch_file.is_open() ) 
        {
            std::cerr << "Error: Unable to create launch file!" << std::endl;
            return;
        }
        // 设置浮点数输出格式（保留一位小数）
        // launch_file << std::fixed << std::setprecision(1);
        launch_file << "<launch>\n\n";
        launch_file << "    <arg name=\"map_size_x\" value=\"" << map_size(0) << "\"/>\n";
        launch_file << "    <arg name=\"map_size_y\" value=\"" << map_size(1) << "\"/>\n";
        launch_file << "    <arg name=\"map_size_z\" value=\"" << map_size(2) << "\"/>\n";
        launch_file << "    <arg name=\"odom_topic\" value=\"visual_slam/odom\" />\n\n";

        // 为每个无人机生成include模块
        for (int i = 0; i < agent_num; ++i) {
            launch_file << "    <include file=\"$(find rhcropt)/launch/RHCROpt_Batchtest/run_in_sim.launch\">\n";
            launch_file << "        <arg name=\"drone_id\"   value=\"" << i << "\"/>\n";
            launch_file << "        <arg name=\"init_x\"     value=\"" << std::round(start_pts[i].x()*10)/10.0 << "\"/>\n";
            launch_file << "        <arg name=\"init_y\"     value=\"" << std::round(start_pts[i].y()*10)/10.0 << "\"/>\n";
            launch_file << "        <arg name=\"init_z\"     value=\"" << std::round(start_pts[i].z()*10)/10.0 << "\"/>\n";
            launch_file << "        <arg name=\"target_x\"   value=\"" << std::round(target_pts[i].x()*10)/10.0 << "\"/>\n";
            launch_file << "        <arg name=\"target_y\"   value=\"" << std::round(target_pts[i].y()*10)/10.0 << "\"/>\n";
            launch_file << "        <arg name=\"target_z\"   value=\"" << std::round(target_pts[i].z()*10)/10.0 << "\"/>\n";
            launch_file << "        <arg name=\"map_size_x\" value=\"$(arg map_size_x)\"/>\n";
            launch_file << "        <arg name=\"map_size_y\" value=\"$(arg map_size_y)\"/>\n";
            launch_file << "        <arg name=\"map_size_z\" value=\"$(arg map_size_z)\"/>\n";
            launch_file << "        <arg name=\"odom_topic\" value=\"$(arg odom_topic)\"/>\n";
            launch_file << "    </include>\n\n";
        }
        // 写入文件尾部
        launch_file << "</launch>\n";
        // 关闭文件
        launch_file.close();

        std::cout << "Successfully generated "<< ins <<" launch file!" << std::endl;


        // 给rbp算法生成mission文件, 即json文件
        fname = FILE_PATH + middlename  + ".json";
        
        json config;
        
        // 添加quadrotors部分
        config["quadrotors"]["crazyflie"] = {
            {"max_vel", {1.7, 1.7, 1.7}},
            {"max_acc", {6.2, 6.2, 6.2}},
            {"radius", 0.10},
            {"speed", 1.0}
        };
        
        config["quadrotors"]["default"] = {
            {"max_vel", {1.7, 1.7, 1.7}},
            {"max_acc", {6.2, 6.2, 6.2}},
            {"radius", 0.10},
            {"speed", 1.0}
        };

        // 添加agents部分
        config["agents"] = json::array();

        for (int i = 0; i < agent_num; ++i) 
        {
            config["agents"].push_back({
                    {"name", "crazyflie"},
                    {"start", {std::round(start_pts[i].x()*10)/10.0, std::round(start_pts[i].y()*10)/10.0, std::round(start_pts[i].z()*10)/10.0}},
                    {"goal", {std::round(target_pts[i].x()*10)/10.0, std::round(target_pts[i].y()*10)/10.0, std::round(target_pts[i].z()*10)/10.0}},
                    {"radius", 0.10},
                    {"speed", 1.0}
                }
            );
        }

        // 写入文件
        std::ofstream json_file(fname);
        json_file << config.dump(4); // 4空格缩进
        json_file.close();
        std::cout << "Successfully generated "<< ins <<" json file!" << std::endl;

#endif
    }
}

int main(int argc, char **argv)
{
    // 初始化
    ros::init(argc, argv, "genRandomInstance_node");
    ros::NodeHandle nh("~");
    std::cout << "genRandomInstance_node" << std::endl;

    starts_pub = nh.advertise<visualization_msgs::Marker>("starts", 20);
    goals_pub = nh.advertise<visualization_msgs::Marker>("goals", 20);

    // 初始化地图
    grid_map_.reset(new GridMap);
    grid_map_->initMap(nh);

    // 读取无人机数量
    nh.param("agent_num", agent_num, -1);
    nh.param("instance_num", instance_num, 1);

    // 等待5s读取地图
    std::cout << "Waiting 5 Seconds" << std::endl;
    exec_timer_ = nh.createTimer(ros::Duration(5), execFSMCallback);

    ros::spin();
    return 0;
}
