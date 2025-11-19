#include <iostream>
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/Vector3.h>
#include <nav_msgs/Path.h>
#include "sample_waypoints.h"
#include <vector>
#include <deque>
#include <boost/format.hpp>
#include <eigen3/Eigen/Dense>

#include "ortools/linear_solver/linear_solver.h"
using namespace operations_research;

// 订阅所有无人机的里程信息
#include <traj_utils/CentralPos.h>
#include <traj_utils/FlightGoal.h>
#include <traj_utils/DecenPos.h> 

using namespace std;
using bfmt = boost::format;

// ros::Publisher pub1;
// ros::Publisher pub2;
// ros::Publisher pub3;
ros::Publisher waypoint_pub_;
string waypoint_type = string("manual");
bool is_odom_ready;
// nav_msgs::Odometry odom;
nav_msgs::Path waypoints;
nav_msgs::Path waypoints_unassign;

// series waypoint needed
// std::deque<nav_msgs::Path> waypointSegments;
ros::Time trigged_time;

std::vector<Eigen::Vector3d> all_uav_odoms;

int uav_num = 0;

std::vector<int> recv_id;
std::vector<Eigen::Vector3d> recv_uav_odoms;

class DroneAssignmentSolver
{
private:
    // 当前无人机信息
    std::vector<Eigen::Vector3d> starts;
    // 目标无人机信息
    std::vector<Eigen::Vector3d> targets;
    // 代价矩阵
    std::vector<std::vector<double>> Costs;
    // 集群规模
    int N;
    // 计算欧几里得距离, 作为代价. 也可以考虑基于Dijkstra距离
    double calculateDistance(const Eigen::Vector3d &p1, const Eigen::Vector3d &p2)
    {
        return (p1 - p2).norm();
    }
    // 计算距离矩阵
    void calculateDistanceMatrix()
    {
        Costs.resize(N, std::vector<double>(N));
        for (int i = 0; i < N; i++)
        {
            for (int j = 0; j < N; j++)
            {
                Costs[i][j] = calculateDistance(starts[i], targets[j]);
            }
        }
    }
public:
    double mean_distance_;


    // 构造函数
    DroneAssignmentSolver(const std::vector<Eigen::Vector3d> &start_positions,
                          const std::vector<Eigen::Vector3d> &target_positions): starts(start_positions), targets(target_positions)
    {
        N = starts.size();
        if (N != targets.size())
        {
            throw std::invalid_argument("Number of drones must equal number of targets");
        }
        calculateDistanceMatrix();
    }

    // 方法1：最小化最大距离与最小距离的差值
    std::vector<int> solveMinMaxDifference()
    {
        std::unique_ptr<MPSolver> solver(MPSolver::CreateSolver("SCIP"));
        if (!solver)
        {
            std::cerr << "Could not create solver SCIP" << std::endl;
            return {};
        }

        // 决策变量：x[i][j] = 0 or 1
        std::vector<std::vector<MPVariable *>> x(N, std::vector<MPVariable *>(N));
        for (int i = 0; i < N; i++)
        {
            for (int j = 0; j < N; j++)
            {
                x[i][j] = solver->MakeBoolVar("x_" + std::to_string(i) + "_" + std::to_string(j));
            }
        }

        // 辅助变量：最大距离和最小距离
        MPVariable *max_dist = solver->MakeNumVar(0, solver->infinity(), "max_dist");
        MPVariable *min_dist = solver->MakeNumVar(0, solver->infinity(), "min_dist");

        // 约束1：每个无人机只能分配给一个目标
        for (int i = 0; i < N; i++)
        {
            MPConstraint *constraint = solver->MakeRowConstraint(1, 1);
            for (int j = 0; j < N; j++)
            {
                constraint->SetCoefficient(x[i][j], 1);
            }
        }
        // 约束2：每个目标只能分配给一个无人机
        for (int j = 0; j < N; j++)
        {
            MPConstraint *constraint = solver->MakeRowConstraint(1, 1);
            for (int i = 0; i < N; i++)
            {
                constraint->SetCoefficient(x[i][j], 1);
            }
        }
        // 约束3：定义最大距离
        for (int i = 0; i < N; i++)
        {
            MPConstraint *constraint = solver->MakeRowConstraint(-solver->infinity(), 0);
            constraint->SetCoefficient(max_dist, -1);
            for (int j = 0; j < N; j++)
            {
                constraint->SetCoefficient(x[i][j], Costs[i][j]);
            }
        }
        // 约束4：定义最小距离
        for (int i = 0; i < N; i++)
        {
            MPConstraint *constraint = solver->MakeRowConstraint(0, solver->infinity());
            constraint->SetCoefficient(min_dist, -1);
            for (int j = 0; j < N; j++)
            {
                constraint->SetCoefficient(x[i][j], Costs[i][j]);
            }
        }

        // 目标函数：最小化最大距离与最小距离的差值
        MPObjective *objective = solver->MutableObjective();
        objective->SetCoefficient(max_dist, 1);
        objective->SetCoefficient(min_dist, -1);
        objective->SetMinimization();

        // 求解
        const MPSolver::ResultStatus result_status = solver->Solve();

        // 输出分配结果
        std::vector<int> assignment(N, -1);
        if (result_status == MPSolver::OPTIMAL)
        {
            std::cout << "Solution found!" << std::endl;
            std::cout << "Objective value: " << solver->Objective().Value() << std::endl;
            std::cout << "Max distance: " << max_dist->solution_value() << std::endl;
            std::cout << "Min distance: " << min_dist->solution_value() << std::endl;

            for (int i = 0; i < N; i++)
            {
                for (int j = 0; j < N; j++)
                {
                    if (x[i][j]->solution_value() > 0.5)
                    {
                        assignment[i] = j;
                        break;
                    }
                }
            }
        }
        else
        {
            std::cout << "No optimal solution found." << std::endl;
        }

        return assignment;
    }

    // 方法2：使用二次规划近似（线性化方差）
    std::vector<int> solveMinVarianceApprox()
    {
        std::unique_ptr<MPSolver> solver(MPSolver::CreateSolver("SCIP"));
        if (!solver)
        {
            std::cerr << "Could not create solver SCIP" << std::endl;
            return {};
        }

        // 决策变量
        std::vector<std::vector<MPVariable *>> x(N, std::vector<MPVariable *>(N));
        for (int i = 0; i < N; i++)
        {
            for (int j = 0; j < N; j++)
            {
                x[i][j] = solver->MakeBoolVar("x_" + std::to_string(i) + "_" + std::to_string(j));
            }
        }

        // 平均距离变量
        MPVariable *avg_dist = solver->MakeNumVar(0, solver->infinity(), "avg_dist");
        // 偏差变量
        std::vector<MPVariable *> deviation(N);
        for (int i = 0; i < N; i++)
        {
            deviation[i] = solver->MakeNumVar(-solver->infinity(), solver->infinity(), "dev_" + std::to_string(i));
        }
        // 绝对偏差变量
        std::vector<MPVariable *> abs_deviation(N);
        for (int i = 0; i < N; i++)
        {
            abs_deviation[i] = solver->MakeNumVar(0, solver->infinity(), "abs_dev_" + std::to_string(i));
        }
        // 基本分配约束
        for (int i = 0; i < N; i++)
        {
            MPConstraint *constraint = solver->MakeRowConstraint(1, 1);
            for (int j = 0; j < N; j++)
            {
                constraint->SetCoefficient(x[i][j], 1);
            }
        }
        for (int j = 0; j < N; j++)
        {
            MPConstraint *constraint = solver->MakeRowConstraint(1, 1);
            for (int i = 0; i < N; i++)
            {
                constraint->SetCoefficient(x[i][j], 1);
            }
        }
        // 平均距离约束
        MPConstraint *avg_constraint = solver->MakeRowConstraint(0, 0);
        avg_constraint->SetCoefficient(avg_dist, -N);
        for (int i = 0; i < N; i++)
        {
            for (int j = 0; j < N; j++)
            {
                avg_constraint->SetCoefficient(x[i][j], Costs[i][j]);
            }
        }
        // 偏差约束
        for (int i = 0; i < N; i++)
        {
            MPConstraint *dev_constraint = solver->MakeRowConstraint(0, 0);
            dev_constraint->SetCoefficient(deviation[i], 1);
            dev_constraint->SetCoefficient(avg_dist, -1);
            for (int j = 0; j < N; j++)
            {
                dev_constraint->SetCoefficient(x[i][j], Costs[i][j]);
            }
        }
        // 绝对偏差约束
        for (int i = 0; i < N; i++)
        {
            // abs_deviation[i] >= deviation[i]
            MPConstraint *abs_pos = solver->MakeRowConstraint(0, solver->infinity());
            abs_pos->SetCoefficient(abs_deviation[i], 1);
            abs_pos->SetCoefficient(deviation[i], -1);

            // abs_deviation[i] >= -deviation[i]
            MPConstraint *abs_neg = solver->MakeRowConstraint(0, solver->infinity());
            abs_neg->SetCoefficient(abs_deviation[i], 1);
            abs_neg->SetCoefficient(deviation[i], 1);
        }
        // 目标函数：最小化绝对偏差之和（作为方差的近似）
        MPObjective *objective = solver->MutableObjective();
        for (int i = 0; i < N; i++)
        {
            objective->SetCoefficient(abs_deviation[i], 1);
        }
        objective->SetMinimization();
        // 求解
        const MPSolver::ResultStatus result_status = solver->Solve();
        std::vector<int> assignment(N, -1);
        if (result_status == MPSolver::OPTIMAL)
        {
            std::cout << "Solution found!" << std::endl;
            std::cout << "Objective value (sum of absolute deviations): " << solver->Objective().Value() << std::endl;
            std::cout << "Average distance: " << avg_dist->solution_value() << std::endl;
            for (int i = 0; i < N; i++)
            {
                for (int j = 0; j < N; j++)
                {
                    if (x[i][j]->solution_value() > 0.5)
                    {
                        assignment[i] = j;
                        break;
                    }
                }
            }
        }
        else
        {
            std::cout << "No optimal solution found." << std::endl;
        }
        return assignment;
    }
    // 计算分配结果的统计信息
    void printAssignmentStats(const std::vector<int> &assignment)
    {
        if (assignment.empty() || assignment[0] == -1)
        {
            std::cout << "No valid assignment to analyze." << std::endl;
            return;
        }

        std::vector<double> flight_distances;
        double total_distance = 0;

        std::cout << "\nAssignment details:" << std::endl;
        for (int i = 0; i < N; i++)
        {
            double dist = Costs[i][assignment[i]];
            flight_distances.push_back(dist);
            total_distance += dist;

            std::cout << "Drone " << i << " -> Target " << assignment[i] << ", Distance: " << dist << std::endl;
        }

        double mean_distance = total_distance / N;
        double variance = 0;
        for (double dist : flight_distances)
        {
            variance += (dist - mean_distance) * (dist - mean_distance);
        }
        variance /= N;

        this->mean_distance_ = mean_distance;
        std::cout << "\nStatistics:" << std::endl;
        std::cout << "Mean distance: " << mean_distance << std::endl;
        std::cout << "Variance: " << variance << std::endl;
        std::cout << "Standard deviation: " << sqrt(variance) << std::endl;
        std::cout << "Min distance: " << *std::min_element(flight_distances.begin(), flight_distances.end()) << std::endl;
        std::cout << "Max distance: " << *std::max_element(flight_distances.begin(), flight_distances.end()) << std::endl;
    }
};

// void publish_waypoints()
// {
//     waypoints.header.frame_id = std::string("world");
//     waypoints.header.stamp = ros::Time::now();
//     pub1.publish(waypoints);

//     // geometry_msgs::PoseStamped init_pose;
//     // init_pose.header = odom.header;
//     // init_pose.pose = odom.pose.pose;
//     // waypoints.poses.insert(waypoints.poses.begin(), init_pose);
//     // // pub2.publish(waypoints);
//     // waypoints.poses.clear();
// }

void allOdoms_callback(const traj_utils::CentralPosPtr &msg)
{
    // 获取所有无人机的里程计信息
    int group_num = msg->drone_nums;
    // std::cout << "group_num: " << group_num << std::endl;
    uav_num = group_num;
    // std::vector<Eigen::Vector3d> other_odoms;
    // std::vector<int> reach_goal;
    all_uav_odoms.resize(group_num);
    // reach_goal.resize(group_num);

    for (int i = 0; i < group_num; i++)
    {
        all_uav_odoms[i](0) = msg->pos_x[i];
        all_uav_odoms[i](1) = msg->pos_y[i];
        all_uav_odoms[i](2) = msg->pos_z[i];
        // reach_goal[i] = msg->reach_goal[i];
    }
}

void agentAlive_callback(const traj_utils::DecenPosConstPtr &msg)
{
    // std::cout << "agentAlive_callback: " << recv_id.size() << std::endl;
    // 订阅所有无人机的里程计信息
    int size = recv_id.size();
    int index= -1;
    // 如果已经收到了
    for( int i = 0; i < size; i++)
    {
        if ( recv_id[i] == msg->drone_id )
        {
            index = i;
            recv_id[i] = msg->drone_id;
            recv_uav_odoms[i] = Eigen::Vector3d(msg->odom_p[0], msg->odom_p[1], msg->odom_p[2] );
            break;
        }
    }
    // 如果没有收到
    if ( index == -1 )
    {
        recv_id.push_back(msg->drone_id);
        recv_uav_odoms.push_back( Eigen::Vector3d(msg->odom_p[0], msg->odom_p[1], msg->odom_p[2] ));
    }
}


void goal_callback(const geometry_msgs::PoseStamped::ConstPtr &msg)
{
    std::cout << "Get RVIZ goal, goal_callback is triggered" << std::endl;
    /*    if (!is_odom_ready) {
            ROS_ERROR("[waypoint_generator] No odom!");
            return;
        }*/

    trigged_time = ros::Time::now(); // odom.header.stamp;
    // ROS_ASSERT(trigged_time > ros::Time(0));

    ros::NodeHandle n("~");
    n.param("waypoint_type", waypoint_type, string("manual"));

    double height = 1.0;
    // 获取无人机初始状态
    uav_num = recv_id.size();
    for(int i = 0; i < uav_num; i++ )
    {
        int index = -1;
        for( int j = 0; j < uav_num; j++ )
        {
            if ( recv_id[j] == i )
                index = j;
        }
        if ( index == -1 )
            std::cout << "BIG ERROR" << std::endl;
        all_uav_odoms.push_back( recv_uav_odoms[index] );
        // std::cout << "UAV " << i << " start pos: " << all_uav_odoms[i].transpose() << std::endl;
    }

    std::cout << "UAV NUM: " << uav_num << std::endl;
    if ( uav_num == 0 )
    {
        std::cout << "UAV Swarm Size is Zero" << std::endl;
        return;
    }

    // 第一步: 生成目标信息
    if (waypoint_type == string("circle"))
    {
        // 根据目标信息, 目标高度, 无人机数量
        waypoints_unassign = generateCircle(msg, height, uav_num);
        // publish_waypoints();
    }
    else
    {
        std::cout << "No this pattern" << std::endl;
    }
    // 根据生成的目标信息, 改变数据结构格式
    int N = uav_num;
    std::vector<Eigen::Vector3d> targets;

    for (int i = 0; i < N; i++)
    {
        geometry_msgs::PoseStamped pt = waypoints_unassign.poses[i];
        Eigen::Vector3d pt_pos(pt.pose.position.x, pt.pose.position.y, pt.pose.position.z);
        targets.push_back(pt_pos);

        std::cout << "start " << i << " :" << all_uav_odoms[i].transpose() << std::endl;
        std::cout << "goal " << i << " :" << pt_pos.transpose() << std::endl;
    }

    // 第二步: 基于OR_TOOLS完成目标分配
    std::vector<int> assignment;
    double average_distance;
    try
    {
        DroneAssignmentSolver solver(all_uav_odoms, targets);
        // std::cout << "=== Method 1: Minimize Max-Min Distance Difference ===" << std::endl;
        // std::vector<int> assignment1 = solver.solveMinMaxDifference();
        // solver.printAssignmentStats(assignment1);

        std::cout << "\n=== Method 2: Minimize Variance Approximation ===" << std::endl;
        std::vector<int> assignment2 = solver.solveMinVarianceApprox();
        solver.printAssignmentStats(assignment2);

        assignment = assignment2;
        average_distance = solver.mean_distance_;

        // // 假设无分配
        // for (int i = 0; i < N; i++)
        // {
        //     assignment[i] = i;
        // }
        // std::cout << "No assisgnment" << std::endl;
        // solver.printAssignmentStats(assignment);
        // average_distance = solver.mean_distance_;

    }
    catch (const std::exception &e)
    {
        std::cerr << "Error: " << e.what() << std::endl;
        return;
    }

    // 第三步: 将分配结果发布出去
    traj_utils::FlightGoal res_msg;
    res_msg.drone_nums = uav_num;
    res_msg.assignment.resize(uav_num,0);
    res_msg.pos_x.resize(uav_num,0);
    res_msg.pos_y.resize(uav_num,0);
    res_msg.pos_z.resize(uav_num,0);
    for( int i = 0; i < N; i++ )
    {
        res_msg.assignment[i] = assignment[i];
        geometry_msgs::PoseStamped pt = waypoints_unassign.poses[i];
        res_msg.pos_x[i] = pt.pose.position.x;
        res_msg.pos_y[i] = pt.pose.position.y;
        res_msg.pos_z[i] = pt.pose.position.z;
    }
    res_msg.average_distance = std::round(average_distance*10)/10;
    waypoint_pub_.publish(res_msg);

}

int main(int argc, char **argv)
{

    ros::init(argc, argv, "waypoint_generator");
    ros::NodeHandle n("~");
    n.param("waypoint_type", waypoint_type, string("manual"));

    // 订阅所有无人机的里程计信息
    // ros::Subscriber sub1 = n.subscribe("odom", 10, odom_callback);

    // 订阅前往目标的信息
    ros::Subscriber sub2 = n.subscribe("goal", 10, goal_callback);

    // 订阅所有无人机的里程信息, 这个必须有规划的轨迹信息才能被触发
    // ros::Subscriber sub3 = n.subscribe("/all_odoms", 5, allOdoms_callback);

    // 订阅所有无人机的里程信息
    ros::Subscriber sub4 = n.subscribe("/alive", 100, agentAlive_callback);

    // 订阅是否触发
    // ros::Subscriber sub3 = n.subscribe("traj_start_trigger", 10, traj_start_trigger_callback);

    // 发布航点
    // pub1 = n.advertise<nav_msgs::Path>("waypoints", 50);
    // 发布航点
    // pub2 = n.advertise<geometry_msgs::PoseArray>("waypoints_vis", 10);

    // 发布航点
    waypoint_pub_ = n.advertise<traj_utils::FlightGoal>("/waypoint_generator/waypoints", 50);

    // 触发时间
    trigged_time = ros::Time(0);

    ros::spin();
    return 0;
}

// void load_seg(ros::NodeHandle &nh, int segid, const ros::Time &time_base)
// {
//     std::string seg_str = boost::str(bfmt("seg%d/") % segid);
//     double yaw;
//     double time_of_start = 0.0;
//     ROS_INFO("Getting segment %d", segid);
//     ROS_ASSERT(nh.getParam(seg_str + "yaw", yaw));
//     ROS_ASSERT_MSG((yaw > -3.1499999) && (yaw < 3.14999999), "yaw=%.3f", yaw);
//     ROS_ASSERT(nh.getParam(seg_str + "time_of_start", time_of_start));
//     ROS_ASSERT(time_of_start >= 0.0);

//     std::vector<double> ptx;
//     std::vector<double> pty;
//     std::vector<double> ptz;

//     ROS_ASSERT(nh.getParam(seg_str + "x", ptx));
//     ROS_ASSERT(nh.getParam(seg_str + "y", pty));
//     ROS_ASSERT(nh.getParam(seg_str + "z", ptz));

//     ROS_ASSERT(ptx.size());
//     ROS_ASSERT(ptx.size() == pty.size() && ptx.size() == ptz.size());

//     nav_msgs::Path path_msg;

//     path_msg.header.stamp = time_base + ros::Duration(time_of_start);

//     double baseyaw = tf::getYaw(odom.pose.pose.orientation);

//     for (size_t k = 0; k < ptx.size(); ++k)
//     {
//         geometry_msgs::PoseStamped pt;
//         pt.pose.orientation = tf::createQuaternionMsgFromYaw(baseyaw + yaw);
//         Eigen::Vector2d dp(ptx.at(k), pty.at(k));
//         Eigen::Vector2d rdp;
//         rdp.x() = std::cos(-baseyaw - yaw) * dp.x() + std::sin(-baseyaw - yaw) * dp.y();
//         rdp.y() = -std::sin(-baseyaw - yaw) * dp.x() + std::cos(-baseyaw - yaw) * dp.y();
//         pt.pose.position.x = rdp.x() + odom.pose.pose.position.x;
//         pt.pose.position.y = rdp.y() + odom.pose.pose.position.y;
//         pt.pose.position.z = ptz.at(k) + odom.pose.pose.position.z;
//         path_msg.poses.push_back(pt);
//     }

//     waypointSegments.push_back(path_msg);
// }

// void load_waypoints(ros::NodeHandle &nh, const ros::Time &time_base)
// {
//     int seg_cnt = 0;
//     waypointSegments.clear();
//     ROS_ASSERT(nh.getParam("segment_cnt", seg_cnt));
//     for (int i = 0; i < seg_cnt; ++i)
//     {
//         load_seg(nh, i, time_base);
//         if (i > 0)
//         {
//             ROS_ASSERT(waypointSegments[i - 1].header.stamp < waypointSegments[i].header.stamp);
//         }
//     }
//     ROS_INFO("Overall load %zu segments", waypointSegments.size());
// }

// void publish_waypoints_vis()
// {
//     nav_msgs::Path wp_vis = waypoints;
//     geometry_msgs::PoseArray poseArray;
//     poseArray.header.frame_id = std::string("world");
//     poseArray.header.stamp = ros::Time::now();

//     {
//         geometry_msgs::Pose init_pose;
//         init_pose = odom.pose.pose;
//         poseArray.poses.push_back(init_pose);
//     }

//     for (auto it = waypoints.poses.begin(); it != waypoints.poses.end(); ++it)
//     {
//         geometry_msgs::Pose p;
//         p = it->pose;
//         poseArray.poses.push_back(p);
//     }
//     pub2.publish(poseArray);
// }

// void odom_callback(const nav_msgs::Odometry::ConstPtr &msg)
// {
//     is_odom_ready = true;
//     odom = *msg;

//     if (waypointSegments.size())
//     {
//         ros::Time expected_time = waypointSegments.front().header.stamp;
//         if (odom.header.stamp >= expected_time)
//         {
//             waypoints = waypointSegments.front();

//             std::stringstream ss;
//             ss << bfmt("Series send %.3f from start:\n") % trigged_time.toSec();
//             for (auto &pose_stamped : waypoints.poses)
//             {
//                 ss << bfmt("P[%.2f, %.2f, %.2f] q(%.2f,%.2f,%.2f,%.2f)") %
//                           pose_stamped.pose.position.x % pose_stamped.pose.position.y %
//                           pose_stamped.pose.position.z % pose_stamped.pose.orientation.w %
//                           pose_stamped.pose.orientation.x % pose_stamped.pose.orientation.y %
//                           pose_stamped.pose.orientation.z
//                    << std::endl;
//             }
//             ROS_INFO_STREAM(ss.str());

//             publish_waypoints_vis();
//             publish_waypoints();

//             waypointSegments.pop_front();
//         }
//     }
// }

// else if (waypoint_type == string("eight"))
// {
//     waypoints = eight();
//     publish_waypoints_vis();
//     publish_waypoints();
// }
// else if (waypoint_type == string("points"))
// {
//     waypoints = point();
//     publish_waypoints_vis();
//     publish_waypoints();
// }
// else if (waypoint_type == string("series"))
// {
//     load_waypoints(n, trigged_time);
// }
// else if (waypoint_type == string("manual-lonely-waypoint"))
// {
//     if (msg->pose.position.z > -0.1)
//     {
//         // if height > 0, it's a valid goal;
//         geometry_msgs::PoseStamped pt = *msg;
//         waypoints.poses.clear();
//         waypoints.poses.push_back(pt);
//         publish_waypoints_vis();
//         publish_waypoints();
//     }
//     else
//     {
//         ROS_WARN("[waypoint_generator] invalid goal in manual-lonely-waypoint mode.");
//     }
// }
// else
// {
//     if (msg->pose.position.z > 0)
//     {
//         // if height > 0, it's a normal goal;
//         geometry_msgs::PoseStamped pt = *msg;
//         if (waypoint_type == string("noyaw"))
//         {
//             double yaw = tf::getYaw(odom.pose.pose.orientation);
//             pt.pose.orientation = tf::createQuaternionMsgFromYaw(yaw);
//         }
//         waypoints.poses.push_back(pt);
//         publish_waypoints_vis();
//     }
//     else if (msg->pose.position.z > -1.0)
//     {
//         // if 0 > height > -1.0, remove last goal;
//         if (waypoints.poses.size() >= 1)
//         {
//             waypoints.poses.erase(std::prev(waypoints.poses.end()));
//         }
//         publish_waypoints_vis();
//     }
//     else
//     {
//         // if -1.0 > height, end of input
//         if (waypoints.poses.size() >= 1)
//         {
//             publish_waypoints_vis();
//             publish_waypoints();
//         }
//     }
// }

// void traj_start_trigger_callback(const geometry_msgs::PoseStamped &msg)
// {
//     if (!is_odom_ready)
//     {
//         ROS_ERROR("[waypoint_generator] No odom!");
//         return;
//     }

//     ROS_WARN("[waypoint_generator] Trigger!");
//     trigged_time = odom.header.stamp;
//     ROS_ASSERT(trigged_time > ros::Time(0));

//     ros::NodeHandle n("~");
//     n.param("waypoint_type", waypoint_type, string("manual"));

//     ROS_ERROR_STREAM("Pattern " << waypoint_type << " generated!");
//     if (waypoint_type == string("free"))
//     {
//         waypoints = point();
//         publish_waypoints_vis();
//         publish_waypoints();
//     }
//     else if (waypoint_type == string("circle"))
//     {
//         waypoints = circle();
//         publish_waypoints_vis();
//         publish_waypoints();
//     }
//     else if (waypoint_type == string("eight"))
//     {
//         waypoints = eight();
//         publish_waypoints_vis();
//         publish_waypoints();
//     }
//     else if (waypoint_type == string("point"))
//     {
//         waypoints = point();
//         publish_waypoints_vis();
//         publish_waypoints();
//     }
//     else if (waypoint_type == string("series"))
//     {
//         load_waypoints(n, trigged_time);
//     }
// }