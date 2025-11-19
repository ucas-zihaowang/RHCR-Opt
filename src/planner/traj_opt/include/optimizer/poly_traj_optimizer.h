#ifndef _POLY_TRAJ_OPTIMIZER_H_
#define _POLY_TRAJ_OPTIMIZER_H_

#include <Eigen/Eigen>
#include <libMultiRobotPlanning/lowplanner/dyn_a_star.h>
#include <plan_env/grid_map.h>
#include <ros/ros.h>
#include "optimizer/lbfgs.hpp"
#include <traj_utils/plan_container.hpp>
#include "poly_traj_utils.hpp"

// 用于重规划统计的内容
#define USE_REPLAN_STAT

// #define TIME_OPT_COORDINATION

namespace ego_planner
{
    // 约束点类
    class ConstraintPoints
    {
    public:
        // 约束点数量
        int cp_size; // deformation points
        // 约束点
        Eigen::MatrixXd points;
        // 方向向量的起点
        std::vector<std::vector<Eigen::Vector3d>> base_point; // The point at the statrt of the direction vector (collision point)
        // 归一化的方向向量
        std::vector<std::vector<Eigen::Vector3d>> direction;  // Direction vector, must be normalized.


        std::vector<bool> flag_temp;                          // A flag that used in many places. Initialize it everytime before using it.

        void resize_cp(const int size_set)
        {
            cp_size = size_set;

            base_point.clear();
            direction.clear();
            flag_temp.clear();

            points.resize(3, size_set);
            base_point.resize(cp_size);
            direction.resize(cp_size);
            flag_temp.resize(cp_size);
        }

        // 截取start-end的约束点
        void segment(ConstraintPoints &buf, const int start, const int end)
        {
            if (start < 0 || end >= cp_size || points.rows() != 3)
            {
                ROS_ERROR("Wrong segment index! start=%d, end=%d", start, end);
                return;
            }

            buf.resize_cp(end - start + 1);
            buf.points = points.block(0, start, 3, end - start + 1);
            buf.cp_size = end - start + 1;
            for (int i = start; i <= end; i++)
            {
                buf.base_point[i - start] = base_point[i];
                buf.direction[i - start] = direction[i];
            }
        }

        // 根据是否靠近目标，返回相应数量
        static inline int two_thirds_id(Eigen::MatrixXd &points, const bool touch_goal)
        {
            return touch_goal ? points.cols() - 1 : points.cols() - 1 - (points.cols() - 2) / 3;
        }

        EIGEN_MAKE_ALIGNED_OPERATOR_NEW;
    };

    // 优化的轨迹代价集合
    struct FinalCostSet
    {
        double totalCost_;
        double totalTrajLength_;
        std::vector<double> s_cost_; // smooth cost
        std::vector<double> t_cost_; // time cost
        std::vector<double> p_cost_; // penalty cost
        std::vector<Eigen::VectorXd> p_cost_detail_; // penalty cost
        std::vector<double> traj_length_;
#ifdef USE_REPLAN_STAT
        std::vector<double> part_s_cost_;
        std::vector<double> part_s_cost2_;
        std::vector<double> part_t_cost_;
        std::vector<double> part_l_cost_;
        std::vector<double> part_l_cost2_;
        double part_total_s;
        double part_total_t;
        double part_total_l;
#endif 


#ifdef TIME_OPT_COORDINATION
        std::vector<double> flight_time_;
        std::vector<double> flight_distance_;
#endif
    };

    // 轨迹优化类
    class PolyTrajOptimizer
    {

    private:
        // 地图
        GridMap::Ptr grid_map_;
        // AStar搜索器
        AStar::Ptr a_star_;
        // MINCO轨迹优化器
        poly_traj::MinJerkOpt jerkOpt_;
        // 群轨迹数据
        SwarmTrajData *swarm_trajs_{NULL}; // Can not use shared_ptr and no need to free
        // ConstraintPoints cps_;
        // PtsChk_t pts_check_;

        // 群轨迹ID
        std::vector<int> closeSet_;

        // 无人机ID
        int drone_id_;
        // 每段轨迹的约束点数量
        int cps_num_prePiece_;   // number of distinctive constraint points each piece
        // 优化变量数量
        int variable_num_;       // optimization variables
        // 轨迹段数
        int piece_num_;          // poly traj piece numbers
        // 优化器迭代次数
        int iter_num_;           // iteration of the solver
        // 群防撞的最小椭球距离
        double min_ellip_dist2_; // min trajectory distance in swarm
        // 是否靠近目标
        bool touch_goal_;

        // 群轨迹各条轨迹的段数
        std::vector<int> piece_nums_;
        // 群数量
        int central_num_;

        // 优化器停止的类型
        enum FORCE_STOP_OPTIMIZE_TYPE
        {
            DONT_STOP,
            STOP_FOR_REBOUND,
            STOP_FOR_ERROR
        } force_stop_type_;

        /* optimization parameters */
        double wei_obs_, wei_obs_soft_;                               // obstacle weight 硬避障系数，软避障系数
        double wei_swarm_;                                            // swarm weight 群防撞系数
        double wei_feas_;                                             // feasibility weight 可行性系数
        double wei_sqrvar_;                                           // squared variance weight 平方距离系数
        double wei_time_;                                             // time weight 时间系数
        double obs_clearance_, obs_clearance_soft_, swarm_clearance_; // safe distance 硬避障距离，软避障距离，群防撞距离
        double max_vel_, max_acc_;                                    // dynamic limits 最大速度，最大加速度
        // 当前时间
        double t_now_;

    public:
        PolyTrajOptimizer() {}
        ~PolyTrajOptimizer() {}

        // 碰撞检测返回类型
        enum CHK_RET
        {
            OBS_FREE,
            ERR,
            FINISH
        };

        /* set variables */
        void setParam(ros::NodeHandle &nh);                   // 设置参数
        void setEnvironment(const GridMap::Ptr &map);         // 设置环境
        void setControlPoints(const Eigen::MatrixXd &points); // 设置控制点
        void setSwarmTrajs(SwarmTrajData *swarm_trajs_ptr);   // 设置群轨迹数据
        void setDroneId(const int drone_id);                  // 设置无人机ID
        void setIfTouchGoal(const bool touch_goal);           // 设置是否靠近目标
        void setConstraintPoints(ConstraintPoints cps);       // 设置约束点
        void printFinalCostDetails();                         // 打印优化轨迹结果

        // 重置大小
        bool resizeTrajPara(int size)
        {
            central_num_ = size;
            jerkOpts_.clear();
            piece_nums_.clear();
            cpss_.clear();
            jerkOpts_.resize(size);
            piece_nums_.resize(size);
            cpss_.resize(size);
            return true;
        }

        /* helper functions */
        inline const ConstraintPoints &getControlPoints(void) { return cps_; }         // 返回约束点
        inline const poly_traj::MinJerkOpt &getMinJerkOpt(void) { return jerkOpt_; }   // 返回MINCO优化器
        inline int get_cps_num_prePiece_(void) { return cps_num_prePiece_; }           // 返回每段轨迹约束点数目
        inline double get_swarm_clearance_(void) { return swarm_clearance_; }          // 返回群防撞距离

        /* cbs central optimization */
        // 集群轨迹优化框架
        bool cbsOptTraj(const std::vector<Eigen::Matrix<double, 3, 3>> &iniStates, const std::vector<Eigen::Matrix<double, 3, 3>> &finStates,
                         const std::vector<Eigen::MatrixXd> &initInnerPtss, const std::vector<Eigen::VectorXd> &initTs,
                         std::vector<Eigen::MatrixXd> &optimal_points, double &final_cost, const std::vector<int> &closeSet);

        /* main planning API */
        // 单机轨迹优化框架
        bool optimizeTrajectory(const Eigen::MatrixXd &iniState, const Eigen::MatrixXd &finState,
                                const Eigen::MatrixXd &initInnerPts, const Eigen::VectorXd &initT,
                                Eigen::MatrixXd &optimal_points, double &final_cost);

        // 计算约束检测点
        bool computePointsToCheck(poly_traj::Trajectory &traj, int id_end, PtsChk_t &pts_check);

        
        // std::vector<std::pair<int, int>> finelyCheckConstraintPointsOnly(Eigen::MatrixXd &init_points);

        // 精细检测约束点
        CHK_RET finelyCheckAndSetConstraintPoints(ConstraintPoints &cps, std::vector<std::pair<int, int>> &segments,
                                                  const poly_traj::MinJerkOpt &pt_data,
                                                  const bool flag_first_init /*= true*/);
        
        // 粗略检测约束点
        bool roughlyCheckConstraintPoints(ConstraintPoints &cps);

        /* multi-topo support */
        std::vector<ConstraintPoints> distinctiveTrajs(vector<std::pair<int, int>> segments);

        // double computePerturedCost(Eigen::VectorXd &x_var);
        // double computePerturedSmoothCost(Eigen::VectorXd &x_var, std::vector<poly_traj::MinJerkOpt> &jerkOpts_pert);
        // double computePerturedCost(Eigen::VectorXd &x_var, std::vector<poly_traj::MinJerkOpt> &jerkOpts_pert, std::vector<ConstraintPoints> &cpss_pert);

    private:
        /* CBS callbacks by the L-BFGS optimizer */
        // 集群轨迹代价计算
        static double cbsCostFuncCallback(void *func_data, const double *x, double *grad, const int n);

        /* callbacks by the L-BFGS optimizer */
        // 单机轨迹代价计算
        static double costFunctionCallback(void *func_data, const double *x, double *grad, const int n);

        // 优化退出条件
        static int earlyExitCallback(void *func_data, const double *x, const double *g,
                                     const double fx, const double xnorm, const double gnorm,
                                     const double step, int n, int k, int ls);

        /* mappings between real world time and unconstrained virtual time */
        // 真实时间转换为虚拟时间
        template <typename EIGENVEC>
        void RealT2VirtualT(const Eigen::VectorXd &RT, EIGENVEC &VT);

        // 虚拟时间转换为真实时间
        template <typename EIGENVEC>
        void VirtualT2RealT(const EIGENVEC &VT, Eigen::VectorXd &RT);

        // 虚拟时间代价梯度计算
        template <typename EIGENVEC, typename EIGENVECGD>
        void VirtualTGradCost(const Eigen::VectorXd &RT, const EIGENVEC &VT,
                              const Eigen::VectorXd &gdRT, EIGENVECGD &gdVT,
                              double &costT);

#ifdef TIME_OPT_COORDINATION
        template <typename EIGENVEC, typename EIGENVECGD>
        void VirtualTGradCost(const Eigen::VectorXd &RT, const EIGENVEC &VT,
                            const Eigen::VectorXd &gdRT, EIGENVECGD &gdVT,
                            double &costT, double &costT2);
#endif

        /* gradient and cost evaluation functions */
        // 计算平滑性代价
        template <typename EIGENVEC>
        void initAndGetSmoothnessGradCost2PT(poly_traj::MinJerkOpt &jerkOpt, EIGENVEC &gdT, double &cost);

        // 单机：计算时间相关的代价及梯度
        template <typename EIGENVEC>
        void addPVAGradCost2CT(poly_traj::MinJerkOpt &jerkOpt, ConstraintPoints &cps, EIGENVEC &gdT, Eigen::VectorXd &costs, const int &K);

        // 集群：计算时间相关的代价及梯度
        template <typename EIGENVEC>
        void cenAddPVAGradCost2CT(int id, std::vector<Eigen::VectorXd> &Ts,
                                  ConstraintPoints &cps, std::vector<EIGENVEC> &gradTs, Eigen::VectorXd &costs, double &traj_length, const int &K);

        // 避障代价
        bool obstacleGradCostP(ConstraintPoints &cps,
                               const int i_dp,
                               const Eigen::Vector3d &p,
                               Eigen::Vector3d &gradp,
                               double &costp);

        // 防撞代价
        bool swarmGradCostP(ConstraintPoints &cps,
                            const int i_dp,
                            const double t,
                            const Eigen::Vector3d &p,
                            const Eigen::Vector3d &v,
                            Eigen::Vector3d &gradp,
                            double &gradt,
                            double &grad_prev_t,
                            double &costp);

        // 防撞代价
        bool cenSwarmGradCostP(int i_cur,
                               double &omg,
                               double &step,
                               std::vector<Eigen::VectorXd> &gradTs,
                               std::vector<Eigen::VectorXd> &Ts,
                               ConstraintPoints &cps,
                               const int i_dp,
                               const double t,
                               const Eigen::Vector3d &p,
                               const Eigen::Vector3d &v,
                               Eigen::Vector3d &gradp,
                               double &gradt,
                               double &grad_prev_t,
                               double &costp);

        // 速度可行性代价
        bool feasibilityGradCostV(const Eigen::Vector3d &v,
                                  Eigen::Vector3d &gradv,
                                  double &costv);

        // 加速度可行性代价
        bool feasibilityGradCostA(const Eigen::Vector3d &a,
                                  Eigen::Vector3d &grada,
                                  double &costa);

        // 平方距离和代价
        void distanceSqrVarianceWithGradCost2p(const Eigen::MatrixXd &ps,
                                               Eigen::MatrixXd &gdp,
                                               double &var, double &var2);

        // 距离和代价
        // void lengthVarianceWithGradCost2p(const Eigen::MatrixXd &ps,
        //                                   const int n,
        //                                   Eigen::MatrixXd &gdp,
        //                                   double &var);
    public:
        // 设置滚动时间窗口
        void setRHCRWindow(double time = 0);
        void setReplanTime(double time = 0);
        void setExpectedTime(double time = 0);

    public:
        // 单机约束点
        ConstraintPoints cps_;
        // 群约束点集合
        std::vector<ConstraintPoints> cpss_;
        // 群轨迹优化器集合
        std::vector<poly_traj::MinJerkOpt> jerkOpts_;
        typedef unique_ptr<PolyTrajOptimizer> Ptr;
        // 群轨迹优化代价
        FinalCostSet finalCostSet_;

        // 滚动时间窗口
        double rhcr_window_time = 0;
        // 重规划时间窗口
        double replan_time = 0;

        // 期待飞行时间
        double expected_flight_time = 0;
    };

} // namespace ego_planner
#endif