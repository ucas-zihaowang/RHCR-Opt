#include <ros/ros.h>

#include <plan_env/grid_map.h>

#include "libMultiRobotPlanning/highplanner/cbs.hpp"
#include "libMultiRobotPlanning/highplanner/cbs_comparison.hpp"
#include "libMultiRobotPlanning/highplanner/ecbs.hpp"

using namespace libMultiRobotPlanning;

GridMap::Ptr grid_map_;
std::vector<Eigen::Vector3d> start_pts, target_pts;
int agent_num = 0;
ros::Timer exec_timer_;
ros::Publisher starts_pub;
ros::Publisher goals_pub;
ros::Publisher multipaths_pub;

// 1：CBS，2：CBS_Comparison, 3: ECBS
#define CBS_TYPE 1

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

// 基于ROS可视化被规划的路径
void displayPath(ros::Publisher &pub, const vector<Eigen::Vector3d> &list, double scale, Eigen::Vector4d color, int id, bool show_sphere /* = true */)
{
    visualization_msgs::Marker sphere, line_strip;
    sphere.header.frame_id = line_strip.header.frame_id = "world";
    sphere.header.stamp = line_strip.header.stamp = ros::Time::now();
    sphere.type = visualization_msgs::Marker::SPHERE_LIST;
    line_strip.type = visualization_msgs::Marker::LINE_STRIP;
    sphere.action = line_strip.action = visualization_msgs::Marker::ADD;
    sphere.id = id;
    line_strip.id = id + 1000;

    sphere.pose.orientation.w = line_strip.pose.orientation.w = 1.0;
    sphere.color.r = line_strip.color.r = color(0);
    sphere.color.g = line_strip.color.g = color(1);
    sphere.color.b = line_strip.color.b = color(2);
    sphere.color.a = line_strip.color.a = color(3) > 1e-5 ? color(3) : 1.0;
    sphere.scale.x = scale;
    sphere.scale.y = scale;
    sphere.scale.z = scale;
    line_strip.scale.x = scale / 2;
    geometry_msgs::Point pt;
    for (int i = 0; i < int(list.size()); i++)
    {
        pt.x = list[i](0);
        pt.y = list[i](1);
        pt.z = list[i](2);
        if (show_sphere)
            sphere.points.push_back(pt);
        line_strip.points.push_back(pt);
    }
    if (show_sphere)
        pub.publish(sphere);
    pub.publish(line_strip);
}

void execFSMCallback(const ros::TimerEvent &e)
{
    exec_timer_.stop();

    // 数据结构类型转换
    std::vector<Location> startLocations, goalLocations;
    std::vector<State> startStates, goalStates;
    Eigen::Vector3i start_idx, goal_idx;
    for (int i = 0; i < agent_num; i++)
    {
        grid_map_->posToIndex(start_pts[i], start_idx);
        startLocations.push_back(Location(start_idx(0), start_idx(1), start_idx(2)));
        startStates.push_back(State(0, start_idx(0), start_idx(1), start_idx(2)));

        grid_map_->posToIndex(target_pts[i], goal_idx);
        goalLocations.push_back(Location(goal_idx(0), goal_idx(1), goal_idx(2)));
        goalStates.push_back(State(-1, goal_idx(0), goal_idx(1), goal_idx(2)));

        // 打印一下起点和终点
        // std::cout << start_pts[i].transpose() << " " << start_idx.transpose() << std::endl;
        // std::cout << target_pts[i].transpose() << " " << goal_idx.transpose() << std::endl;
    }

    // 基于CBS/ECBS搜索 特别需要注意 不同实验,这个大小是不一样
    // 设置无人机的数量和半径大小 small drone d = 0.11; big drone d = 0.25
    std::vector<double> quad_size(agent_num, 0.25);
    // 初始化地图环境
    Environment mapf(startLocations, goalLocations, quad_size, grid_map_->mp_.resolution_, grid_map_, 0);

#if (CBS_TYPE == 1)
    // 初始化搜索器
    CBS<State, Action, double, Conflict, Constraints, Environment> cbs(mapf);
#elif (CBS_TYPE == 2)
    CBSComparison<State, Action, double, Conflict, Constraints, Environment> cbs(mapf);
#elif (CBS_TYPE == 3)
    ECBS<State, Action, double, Conflict, Constraints, Environment> cbs(mapf, 1.3);
#endif

    ros::Time time_start = ros::Time::now();
    // 开始求解
    std::vector<PlanResult<State, Action, double>> solution;

#if (CBS_TYPE == 1)
    // 基于CBS求解
    bool success = cbs.search(startStates, goalStates, solution);
#elif (CBS_TYPE == 2)
    // 基于CBSComparison求解
    bool success = cbs.search(startStates, goalStates, solution);
#elif (CBS_TYPE == 3)
    // 基于ECBS求解
    bool success = cbs.search(startStates, solution, 1);
#endif
    ros::Duration duration = ros::Time::now() - time_start;
    ROS_INFO("Running for %lf secs", duration.toSec());
    if (!success)
    {
        ROS_INFO("MAPF Search Failure!");
    }
    else
    {
        ROS_INFO("MAPF Search Successful!");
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
    if (success)
    {
        // 可视化路径
        for (int i = 0; i < agent_num; i++)
        {
            std::vector<Eigen::Vector3d> path;
            PlanResult<State, Action, double> a_sol = solution[i];
            int path_length = a_sol.states.size();
            for (int j = 0; j < path_length; j++)
            {
                Eigen::Vector3i one_pt(a_sol.states[j].first.x, a_sol.states[j].first.y, a_sol.states[j].first.z);
                Eigen::Vector3d one_pt_;
                grid_map_->indexToPos(one_pt, one_pt_);
                path.push_back(one_pt_);
            }
            displayPath(multipaths_pub, path, 0.03, Eigen::Vector4d(0, 0.5, 0.5, 1), i, true);
        }
    }
}

int main(int argc, char **argv)
{
    // 初始化
    ros::init(argc, argv, "libMultiRobotPlanningTest_node");
    ros::NodeHandle nh("~");
    std::cout << "libMultiRobotPlanningTest_node" << std::endl;

    starts_pub = nh.advertise<visualization_msgs::Marker>("starts", 20);
    goals_pub = nh.advertise<visualization_msgs::Marker>("goals", 20);
    multipaths_pub = nh.advertise<visualization_msgs::Marker>("paths", 10);

    // 初始化地图
    grid_map_.reset(new GridMap);
    grid_map_->initMap(nh);

    // 初始化开始和目标位置
    nh.param("agent_num", agent_num, -1);
    for (int i = 0; i < agent_num; i++)
    {
        Eigen::Vector3d start, target;
        nh.param("init_x_" + to_string(i), start(0), -1.0);
        nh.param("init_y_" + to_string(i), start(1), -1.0);
        nh.param("init_z_" + to_string(i), start(2), -1.0);
        nh.param("target_x_" + to_string(i), target(0), -1.0);
        nh.param("target_y_" + to_string(i), target(1), -1.0);
        nh.param("target_z_" + to_string(i), target(2), -1.0);
        start_pts.push_back(start);
        target_pts.push_back(target);
    }

    std::cout << "Waiting 5 Seconds" << std::endl;
    exec_timer_ = nh.createTimer(ros::Duration(5), execFSMCallback);

    ros::spin();
    return 0;
}
