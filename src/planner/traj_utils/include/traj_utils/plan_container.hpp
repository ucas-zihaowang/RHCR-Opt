#ifndef _PLAN_CONTAINER_H_
#define _PLAN_CONTAINER_H_

#include <Eigen/Eigen>
#include <vector>
#include <ros/ros.h>

#include <optimizer/poly_traj_utils.hpp>

using std::vector;

namespace ego_planner
{
    // 检查碰撞点
    typedef std::vector<std::vector<std::pair<double, Eigen::Vector3d>>> PtsChk_t;

    // 全局轨迹数据，用来提供全局牵引，即提供局部规划目标点。
    struct GlobalTrajData
    {
        // 全局轨迹
        poly_traj::Trajectory traj;
        // 开始时间
        double global_start_time; // world time
        // 时间长度
        double duration;

        /* Global traj time.
           The corresponding global trajectory time of the current local target.
           Used in local target selection process */
        // 当前局部目标点在全局轨迹上的时间，用于局部目标选择的过程
        double glb_t_of_lc_tgt;
        /* Global traj time.
           The corresponding global trajectory time of the last local target.
           Used in initial-path-from-last-optimal-trajectory generation process */
        // 上一个局部目标点在全局轨迹上的时间，用于从之前的优化轨迹来初始化路径
        double last_glb_t_of_lc_tgt;
    };

    // 局部轨迹数据，用于飞行
    struct LocalTrajData
    {
        // 局部轨迹
        poly_traj::Trajectory traj;
        // 检测碰撞点
        PtsChk_t pts_chk;
        // 无人机ID
        int drone_id; // A negative value indicates no received trajectories.
        // 轨迹ID
        int traj_id;
        // 时间长度
        double duration;
        // 开始时间
        double start_time; // world time
        // 结束时间
        double end_time;   // world time
        // 开始位置
        Eigen::Vector3d start_pos;
    };

    // 群轨迹数据，即局部轨迹的向量
    typedef std::vector<LocalTrajData> SwarmTrajData;

    // 轨迹容器类
    class TrajContainer
    {
    public:
        GlobalTrajData global_traj; // 全局轨迹
        LocalTrajData local_traj;   // 局部轨迹
        SwarmTrajData swarm_traj;   // 群轨迹

        // 初始化
        TrajContainer()
        {
            local_traj.traj_id = 0;
        }
        // 析构
        ~TrajContainer() {}

        // 设置全局轨迹
        void setGlobalTraj(const poly_traj::Trajectory &trajectory, const double &world_time)
        {
            global_traj.traj = trajectory;
            global_traj.duration = trajectory.getTotalDuration();
            global_traj.global_start_time = world_time;
            global_traj.glb_t_of_lc_tgt = world_time;
            global_traj.last_glb_t_of_lc_tgt = -1.0;

            local_traj.drone_id = -1;
            local_traj.duration = 0.0;
            local_traj.traj_id = 0;
        }

        // 设置局部轨迹
        void setLocalTraj(const poly_traj::Trajectory &trajectory, const PtsChk_t &pts_to_chk, const double &world_time, const int drone_id = -1)
        {
            local_traj.drone_id = drone_id;
            local_traj.traj_id++;
            local_traj.duration = trajectory.getTotalDuration();
            local_traj.start_pos = trajectory.getJuncPos(0);
            local_traj.start_time = world_time;
            local_traj.traj = trajectory;
            local_traj.pts_chk = pts_to_chk;
        }
    };

    // 单机规划参数
    struct PlanParameters
    {
        /* planning algorithm parameters */
        // 最大速度，最大加速度
        double max_vel_, max_acc_;     // physical limits
        // 相邻控制点之间的距离
        double polyTraj_piece_length;  // distance between adjacient B-spline control points
        // 运行速度，加速度超出限制的比例
        double feasibility_tolerance_; // permitted ratio of vel/acc exceeding limits
        // 规划范围
        double planning_horizon_;
        // 使用独特轨迹，本质是选择特定拓扑轨迹
        bool use_distinctive_trajs;
        // 是否靠近目标
        bool touch_goal;
        // 无人机ID
        int drone_id; // single drone: drone_id <= -1, swarm: drone_id >= 0

        /* processing time */
        // 单机搜索时间
        double time_search_ = 0.0;
        // 单机优化时间
        double time_optimize_ = 0.0;
        // 单机调整时间
        double time_adjust_ = 0.0;
    };

    // 群规划参数
    struct CbsParameters
    {
        /* ecbs search parameters */
        double polyTraj_piece_time; // 多少时间窗口选择一个控制点
        double ecbs_w;              // 次优搜索比例
        int central_num_;           // 群数量
        double drone_radius_;       // 无人机半径大小
    };

} // namespace ego_planner

#endif