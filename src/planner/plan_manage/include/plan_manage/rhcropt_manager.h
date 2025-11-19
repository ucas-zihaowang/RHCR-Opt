#ifndef _RHCROPT_MANAGE_H_
#define _RHCROPT_MANAGE_H_

#include <ros/ros.h>

#include <plan_env/grid_map.h>

#include <optimizer/poly_traj_optimizer.h>
#include <optimizer/poly_traj_utils.hpp>

#include <traj_utils/plan_container.hpp>
#include <traj_utils/planning_visualization.h>
#include <traj_utils/DataDisp.h>

#include "libMultiRobotPlanning/highplanner/cbs.hpp"
#include "libMultiRobotPlanning/highplanner/cbs_comparison.hpp"
#include "libMultiRobotPlanning/highplanner/ecbs.hpp"

 // 共有三个ROS包使用了该命名空间, plan_manage[删除了该ROS包], traj_opt, traj_utils
using namespace ego_planner;
using namespace libMultiRobotPlanning;

// RHCROpt_Demo1：用于调试，仅显示前端规划的路径
// #define RHCR_DEBUG
// RHCROpt_Demo1：用于调试，仅显示初始生成的轨迹，需要搭配rhcropt_fsm中的DEBUG_FOR_SUPPORT_RHCR_MINCO_DEBUG使用
// #define RHCR_MINCO_DEBUG

// 是否使用RHCR的有时间窗口的CBS求解设计
#define USE_RHCR_WINDOW




namespace rhcropt
{
class RHCROptManager
{
public:
    RHCROptManager(){};
    ~RHCROptManager(){};
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    // 初始化参数
    void initPlanModules(ros::NodeHandle &nh, PlanningVisualization::Ptr vis = NULL);
    void printPlanManagerParameter();
    
    // CBS搜索多条无冲突路径(无优化)
    bool CBSSearch(std::vector<PlanResult<State, Action, double>> &solution,
      const std::vector<Eigen::Vector3d> &start_pts,
      const std::vector<Eigen::Vector3d> &target_pts);
    // 基于MINCO将多条无冲突路径初始化为MINCO轨迹(无优化)
    bool CBSInitState(
        const std::vector<Eigen::Vector3d> &start_pts, const std::vector<Eigen::Vector3d> &start_vels,
        const std::vector<Eigen::Vector3d> &start_accs, const std::vector<Eigen::Vector3d> &target_pts,
        const std::vector<Eigen::Vector3d> &target_vels, const double &ts,
        std::vector<poly_traj::MinJerkOpt> &initMJOs);
    // 基于MINCO轨迹开展优化
    bool CBSReplan(
        const std::vector<Eigen::Vector3d> &start_pts, const std::vector<Eigen::Vector3d> &start_vels,
        const std::vector<Eigen::Vector3d> &start_accs, const std::vector<Eigen::Vector3d> &target_pts,
        const std::vector<Eigen::Vector3d> &target_vels, const std::vector<int> &closeSet, ros::Time &cen_start_time);
    
    // 在重规划之后从优化的轨迹中设置局部轨迹
    bool setLocalTrajFromOpt(const poly_traj::MinJerkOpt &opt, const bool touch_goal, const double &world_time);
    // 生存到指定停止位置的紧急制动曲线
    bool EmergencyStop(Eigen::Vector3d stop_pos);
    // 检查当前无人机与目标无人机是否碰撞
    // bool checkCollision(int drone_id);

    // 获取曲线相邻控制点之间应该插入的约束点数目
    inline int getCpsNumPrePiece(void) { return ploy_traj_opt_->get_cps_num_prePiece_(); }
    // 获取群间隔距离
    inline double getSwarmClearance(void) { return ploy_traj_opt_->get_swarm_clearance_(); }

    void setExpectedFlightDistance( double dis ){ ploy_traj_opt_->setExpectedTime(dis/pp_.max_vel_); }

    // 根据距离获取局部目标
    void getLocalTarget(
        const double planning_horizen,
        const Eigen::Vector3d &start_pt, const Eigen::Vector3d &global_end_pt,
        Eigen::Vector3d &local_target_pos, Eigen::Vector3d &local_target_vel,
        bool &touch_goal);
    
    // 根据时间获取局部目标
    // void getLocalTargetByTime(
    //     const double planning_horizen_t,
    //     const Eigen::Vector3d &start_pt, const Eigen::Vector3d &global_end_pt,
    //     Eigen::Vector3d &local_target_pos, Eigen::Vector3d &local_target_vel,
    //     bool &touch_goal);


    // 规划全局轨迹
    bool planGlobalTrajWaypoints(
        const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
        const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
        const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);

    // 规划全局轨迹
    // bool planGlobalTraj(
    //     const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
    //     const Eigen::Vector3d &start_acc, const Eigen::Vector3d &end_pos,
    //     const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc);

#ifdef RHCR_DEBUG
    ros::Publisher multipaths_pub;
    void displayPath(ros::Publisher &pub, const vector<Eigen::Vector3d> &list, double scale, Eigen::Vector4d color, int id, bool show_sphere /* = true */);
#endif

#ifdef RHCR_MINCO_DEBUG
    std::vector<poly_traj::Trajectory> initGenTrajsForDebug;
#endif
    // 数据结构
    GridMap::Ptr grid_map_;
    PlanParameters pp_;
    CbsParameters rp_;

    PolyTrajOptimizer::Ptr ploy_traj_opt_;
    std::vector<poly_traj::MinJerkOpt> best_MJOs_;

    TrajContainer traj_;

    typedef unique_ptr<RHCROptManager> Ptr;

#ifdef USE_REPLAN_STAT
    ros::Publisher stat_pub;
#endif

private:
    PlanningVisualization::Ptr visualization_;
    // int continous_failures_count_{0};

    int rhcr_window = 0;
    double rhcr_window_time = 0;

    // 重规划时间
    double replan_thresh_;

#ifdef USE_REPLAN_STAT
    // 下面数据用于统计
    double qianduan_ = 0;
    double houduan_ = 0;
    double allduan_ = 0;
    double all_traj_l_ = 0;
    double all_traj_t_ = 0;
    double all_traj_s_ = 0;
#endif

};
}
#endif
