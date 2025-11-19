#ifndef _RHCROPT_FSM_
#define _RHCROPT_FSM_

#include <ros/ros.h>
#include <iostream>
#include <Eigen/Eigen>
#include <vector>
using std::vector;

#include <geometry_msgs/PoseStamped.h>
#include <quadrotor_msgs/GoalSet.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <std_msgs/Empty.h>
#include <std_msgs/Int32.h>
#include <std_msgs/UInt8MultiArray.h>

#include <plan_env/grid_map.h>
#include <plan_manage/rhcropt_manager.h>
#include <optimizer/poly_traj_optimizer.h>

#include <traj_utils/DataDisp.h>
#include <traj_utils/PolyTraj.h>
#include <traj_utils/MINCOTraj.h>
#include <traj_utils/CentralPos.h>
#include <traj_utils/DecenPos.h>                // 新增自定义消息DecenPos.msg
#include <traj_utils/CentralState.h>
#include <traj_utils/FlightGoal.h>              // 新增自定义消息FlightGoal.msg
#include <traj_utils/planning_visualization.h>

 // 共有三个ROS包使用了该命名空间, plan_manage[删除了该ROS包], traj_opt, traj_utils
using namespace ego_planner;

// RHCROpt_Demo1：调试RHCROPT算法细节出图的时候使用, 支持rhcropt_manage中调试RHCR_MINCO_DEBUG使用
// #define DEBUG_FOR_SUPPORT_RHCR_MINCO_DEBUG

// 显示某些功能函数的调试内容
// #define DEBUG_FOR_FUNCTION
// 显示信息传递的调试内容
// #define DEBUG_FOR_DATAFLOW

// 选择一次全局规划 还是 重规划
// 一次全局规划，适用案例RHCROpt_Demo1（调试整个算法的中间过程，出图使用） RHCROpt_Demo2（调试全局规划）
// 重规划，适用RHCROpt_LAB1和RHCROpt_LAB2
#define USE_LOCAL_TARGET

// 重规划，当使用局部目标时，全局轨迹的生成方法，用于给局部规划提供局部目标,
// 用于RHCROpt_LAB1和RHCROpt_LAB2的时候, 不要注释该行代码
// 调试RHCROpt_Demo_ng时，需要注释该行代码（这句话描述的很多余，因为调试RHCROpt_Demo_ng时用的时全局规划）。
// 定义USE_LOCAL_TARGET_GLOBAL_TRAJ_METHOD是为了全局轨迹为两点直线，不定义USE_LOCAL_TARGET_GLOBAL_TRAJ_METHOD是生成无冲突轨迹
// #define USE_LOCAL_TARGET_GLOBAL_TRAJ_METHOD

// 专门用于实验RHCROpt_LAB2中，CBS-Opt-R和RHCR-Opt调整局部目标选择的范围， 只在该实验适用
// #define SUPPORT_RHCR_LAB2_1


namespace rhcropt
{
class RHCROptFSM
{
public:
    RHCROptFSM(){}
    ~RHCROptFSM(){}
    void init(ros::NodeHandle &nh);
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
private:
    enum FSM_EXEC_STATE
    {
        INIT,
        WAIT_TARGET,
        CEN_REPLAN_TRAJ,
        CEN_EXEC_TRAJ,
        EMERGENCY_STOP
    };
    enum TARGET_TYPE
    {
        MANUAL_TARGET = 1,
        PRESET_TARGET = 2,
        REFENCE_PATH = 3
    };
    // 从launch文件中读取状态机参数
    int target_type_;
    double waypoints_[50][3];
    int waypoint_num_, wpt_id_;
    bool flag_realworld_experiment_;
    double no_replan_thresh_, replan_thresh_;
    double planning_horizon_;                                                     // 无人机迭代重规划的范围
    // double emergency_time_;

    // 无人机状态信息
    Eigen::Vector3d start_pt_, start_vel_, start_acc_;                            // 无人机的开始位置, 在每次迭代归的时候, 会使用odom_dos_来更新
    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_;                              // 无人机的里程计状态, 时刻通过回调函数更新, 真实反应无人机的位置信息
    Eigen::Vector3d local_target_pt_, local_target_vel_;                          // 重规划的位置, 重规划的速度, 注意加速度没有, 加速度为0
    Eigen::Vector3d end_pt_;                                                      // 无人机当前前往的目标位置(这个目标位置一般是相应航点)
    std::vector<Eigen::Vector3d> wps_;                                            // 无人机当前需要前往的航点信息, 将读取的航点换一个数据结构表示

    // 记录无人机集群的状态信息
    std::vector<Eigen::Vector3d> cbs_start_pts_, cbs_start_vels_, cbs_start_accs_;
    std::vector<Eigen::Vector3d> cbs_end_pts_, cbs_end_vels_;

    // 记录无人机集群ID
    std::vector<std::pair<int,int>> aliveSet_;                                    // 在线无人机信息
    std::vector<int> groupSet_;                                                   // 无人机分组信息
    std::vector<int> recSet_;                                                     // 当前已经接收到的无人机的局部消息的ID结合 当recSet_ = groupSet_, 即可触发集中式规划

    // 状态机运行参数
    FSM_EXEC_STATE exec_state_;
    bool have_trigger_, have_odom_, have_target_, have_new_target_;  
    bool touch_goal_, reach_goal_;                                                // 这两个参数很关键
    
    traj_utils::DataDisp data_disp_;
    PlanningVisualization::Ptr visualization_;
    RHCROptManager::Ptr planner_manager_;

    // 单机维护相关
    ros::Timer exec_timer_, safety_timer_, task_timer_;
    ros::Subscriber agent_alive_sub_, waypoint_sub_, odom_sub_, trigger_sub_, broadcast_ploytraj_sub_;
    ros::Publisher heartbeat_pub_, agent_alive_pub_, data_disp_pub_, poly_traj_pub_, broadcast_ploytraj_pub_, reach_goal_pub_;

    // 紧急制动和保护相关
    bool flag_escape_emergency_;
    bool enable_fail_safe_;

    // 多机维护相关
    ros::Subscriber other_odoms_sub_, central_state_sub_, cen_replan_sub_;
    ros::Publisher central_state_pub_, cen_replan_pub_;
    ros::Time central_start_time_;                                                // 集群开始时间

    bool flag_central_plan_, flag_cen_replan_;                                    // 可集中式规划, 可集中式重规划
    bool flag_main_compute_;                                                      // 指定负责集中式规划计算的单元
    bool have_rec_local_map_;                                                     // 接收到局部地图信息
    bool have_recv_central_traj_;                                                 // 接收到集中式规划的轨迹

#ifdef SUPPORT_RHCR_LAB2_1
    double inc[3] = {0, 1, -1};
    int inc_c = -1;
#endif

    // // 统计RHCR-OPT累计消耗了多少时间
    // double all_rhcropt_call_time = 0;

    void printFSMParemeters();
    void execFSMCallback(const ros::TimerEvent &e);
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    void printFSMExecState();

    void execTaskCallback(const ros::TimerEvent &e);

    void checkCollisionCallback(const ros::TimerEvent &e);

    // 初次求得全局轨迹;
    void readGivenWpsAndPlan();                                                                             // 读取已知航点去往下一个航点
    bool planNextWaypoint(const Eigen::Vector3d next_wp);                                                   // 前往下一个航点
    bool callEmergencyStop(Eigen::Vector3d stop_pos);

    // 集群重规划
    bool callCBSReplan();                                                                                   // 集群规划的底层调用
    bool planCBSLocalTraj(const int trial_times = 1);                                                       // 实现集群规划的流程
    void shareLocalInfo();                                                                                  // 发布用于集群规划的信息

    // 接收各种ROS消息的回调函数
    void agentAliveCallback(const traj_utils::DecenPosConstPtr &msg);                                       // 获取在线无人机ID
    void waypointCallback(const traj_utils::FlightGoalConstPtr &msg);                                       // 获取新的航点信息
    void odometryCallback(const nav_msgs::OdometryConstPtr &msg);                                           // 根据当前里程计获取无人机的姿态信息
    void triggerCallback(const geometry_msgs::PoseStampedPtr &msg );                                        // 接收触发信号，规划之前要使能触发信号have_trigger_

    // 接收各种ROS消息的回调函数
    void RecvBroadcastMINCOTrajCallback(const traj_utils::MINCOTrajConstPtr &msg);                          // 接收集群规划的输出信息，接收到轨迹即使能have_recv_central_traj_，即可执行轨迹
    void RecvBroadcastCentralStateCallback(const traj_utils::CentralStateConstPtr &msg);                    // 接收集群规划的输入信息，即shareLocalInfo()发布的内容，并使能have_rec_local_map_，失能flag_cen_replan_
    void RecvBroadcastCenReplanCallback(const std_msgs::UInt8MultiArrayConstPtr &msg);                      // 接收需要集群规划的ID，并使能flag_cen_replan_，之后即可调用shareLocalInfo()

    // 形成各种ROS消息，由调用者发布
    void polyTraj2ROSMsg(traj_utils::PolyTraj &poly_msg, traj_utils::MINCOTraj &MINCO_msg);                 // 读取局部轨迹数据，转变为poly_msg和MINCO_msg，然后由其他调用者以话题形式发布出去
    void centralTraj2ROSMsg(traj_utils::MINCOTraj &MINCO_msg, poly_traj::Trajectory &traj, int drone_id);   // 将基于RHCROpt算法求解的轨迹，以MINCO_msg形式由调用者广播出去
    void groupSet2ROSMsg(std_msgs::UInt8MultiArray &group_msg);                                             // 将集群的所有ID转换为group_msg，由调用者发出去
    
    void updateGroupSet();                                                                                  // 更新集群规划的ID，统计没有到达目标的在线ID
};

}

#endif
