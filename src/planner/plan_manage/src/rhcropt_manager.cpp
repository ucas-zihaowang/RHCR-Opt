
#include <plan_manage/rhcropt_manager.h>
#include <ros/ros.h>
#include <std_msgs/Float64MultiArray.h>

// 1：CBS， 3: ECBS
#define CBS_TYPE 1

// 因为RHCR_LAB2这个实验比较特殊， 全局轨迹的获取方式不一样。 与USE_RHCR_WINDOW USE_LOCAL_TARGET_GLOBAL_TRAJ_METHOD配合使用
// #define SUPPORT_RHCR_LAB2

namespace rhcropt
{
    void RHCROptManager::initPlanModules(ros::NodeHandle &nh, PlanningVisualization::Ptr vis)
    {

        nh.param("manager/max_vel", pp_.max_vel_, -1.0);
        nh.param("manager/max_acc", pp_.max_acc_, -1.0);
        nh.param("manager/feasibility_tolerance", pp_.feasibility_tolerance_, 0.0);
        nh.param("manager/polyTraj_piece_length", pp_.polyTraj_piece_length, -1.0);
        nh.param("manager/use_distinctive_trajs", pp_.use_distinctive_trajs, false);
        nh.param("manager/drone_id", pp_.drone_id, -1);

        nh.param("manager/thresh_replan_time", replan_thresh_, 0.0);

        nh.param("manager/drone_radius", rp_.drone_radius_, 0.15);
        nh.param("manager/polyTraj_piece_time", rp_.polyTraj_piece_time, 10.0);
        nh.param("manager/ecbs_w", rp_.ecbs_w, 1.3);

        if ( pp_.drone_id == 0 )
            printPlanManagerParameter();

        grid_map_.reset(new GridMap);
        grid_map_->initMap(nh);

        ploy_traj_opt_.reset(new PolyTrajOptimizer);
        ploy_traj_opt_->setParam(nh);
        ploy_traj_opt_->setEnvironment(grid_map_);
        ploy_traj_opt_->setSwarmTrajs(&traj_.swarm_traj);
        ploy_traj_opt_->setDroneId(pp_.drone_id);

        visualization_ = vis;

#ifdef USE_RHCR_WINDOW
        rhcr_window = static_cast<int>( 1.5 * replan_thresh_ * 1.0 / grid_map_->mp_.resolution_ ); // 这里将pp_.max_vel_改为1.0 ，用于RHCROPT_BATCHTEST2实验 pp_.max_vel_ = 1.0 或者 1.1
        rhcr_window_time = 1.5 * replan_thresh_;
        // std::cout << "RHCR WINDOW: " << rhcr_window_time << " " << rhcr_window << std::endl;
#endif

#ifdef RHCR_DEBUG
        // 可视化初始轨迹
        multipaths_pub = nh.advertise<visualization_msgs::Marker>("/debug/paths", 10);
#endif

#ifdef USE_REPLAN_STAT
        stat_pub = nh.advertise<std_msgs::Float64MultiArray>("/statistics", 10);
#endif
    }

    void RHCROptManager::printPlanManagerParameter()
    {
        std::cout << "Plan Parameters: " << std::endl;
        std::cout << "Max Vel: " << pp_.max_vel_ << std::endl;
        std::cout << "Max Acc: " << pp_.max_acc_ << std::endl;
        std::cout << "Feasibility Tolerance: " << pp_.feasibility_tolerance_ << std::endl;
        std::cout << "PolyTraj Piece Length: " << pp_.polyTraj_piece_length << std::endl;
        // std::cout << "Planning Horizon: " << pp_.planning_horizon_ << std::endl;
        std::cout << "Use Distinctive Trajs: " << pp_.use_distinctive_trajs << std::endl;
        std::cout << "Drone Id: " << pp_.drone_id << std::endl;

        std::cout << "RHCR Plan Parameters: " << std::endl;
        std::cout << "Drone Radius: " << rp_.drone_radius_ << std::endl;
        std::cout << "PolyTraj Piece Time: " << rp_.polyTraj_piece_time << std::endl;
    }

    bool RHCROptManager::CBSSearch(std::vector<PlanResult<State, Action, double>> &solution, const std::vector<Eigen::Vector3d> &start_pts, const std::vector<Eigen::Vector3d> &target_pts)
    {
        // 设置开始和目标位置
        std::vector<Location> startLocations, goalLocations;
        std::vector<State> startStates, goalStates;
        Eigen::Vector3i start_idx, goal_idx;
        for(int i = 0; i < rp_.central_num_; i++)
        {
            if ( grid_map_->getInflateOccupancy(start_pts[i]) || grid_map_->getInflateOccupancy(target_pts[i]) )
            {
                std::cout << "start or goal position has obstacle" << std::endl;
                return false;
            }
            grid_map_->posToIndex(start_pts[i], start_idx);
            startLocations.push_back(Location(start_idx(0), start_idx(1), start_idx(2)));
            startStates.push_back(State(0, start_idx(0), start_idx(1), start_idx(2)));
            grid_map_->posToIndex(target_pts[i], goal_idx);
            goalLocations.push_back(Location(goal_idx(0), goal_idx(1), goal_idx(2)));
            goalStates.push_back(State(-1, goal_idx(0), goal_idx(1), goal_idx(2)));
            // 加一个判断, 是否出界和与障碍物碰撞 TO DO
            

            // 打印一下起点和终点
            // std::cout << start_pts[i].transpose() << " " << start_idx.transpose() << std::endl;
            // std::cout << target_pts[i].transpose() << " " << goal_idx.transpose() << std::endl;
        }

        // 设置无人机的数量和半径大小 small drone d = 0.11; big drone d = 0.25
        std::vector<double> quad_size( rp_.central_num_, rp_.drone_radius_ );
        int rhcr_window_t = 0;
        
#ifdef USE_RHCR_WINDOW
#ifdef SUPPORT_RHCR_LAB2
        // 注释部分，用于提供全局轨迹的另一种方式
        static bool flag_first_call = false;
        if ( !flag_first_call )
        {
            flag_first_call = true;
            rhcr_window_t = 0;
        }
        else
            rhcr_window_t = rhcr_window;
#else
        rhcr_window_t = rhcr_window;
#endif
#endif
        // std::cout << "Debug: CBSSearch step 0" << std::endl;
        // 初始化地图环境
        Environment mapf( startLocations, goalLocations, quad_size, grid_map_->mp_.resolution_, grid_map_, rhcr_window_t );
#if (CBS_TYPE==1)
        // 初始化搜索器
        CBS<State, Action, double, Conflict, Constraints, Environment> cbs(mapf);
        bool success = cbs.search(startStates, goalStates, solution);
#elif (CBS_TYPE==3)
        ECBS<State, Action, double, Conflict, Constraints, Environment> cbs( mapf, rp_.ecbs_w );
        bool success = cbs.search(startStates, solution, 1);
#endif
        // std::cout << "Debug: CBSSearch step 1" << std::endl;
        if ( !success ) 
        {
            ROS_ERROR("CBSSearch Solver Failed!");
            return false;
        }
        if ( rhcr_window_t > 0 )
        {
            std::cout << "RHCR WINDOW: " << rhcr_window << std::endl;
            // 对搜索结果进行修剪, 只保留前w时刻的路径
        }

#ifdef RHCR_DEBUG
        // 可视化初始轨迹
        for( int i = 0; i < solution.size(); i++ )
        {
            std::vector<Eigen::Vector3d> path;
            PlanResult<State, Action, double> a_sol = solution[i];
            int path_length = a_sol.states.size();
            for( int j = 0; j < path_length; j++ )
            {
                Eigen::Vector3i one_pt(a_sol.states[j].first.x, a_sol.states[j].first.y, a_sol.states[j].first.z );
                Eigen::Vector3d one_pt_;
                grid_map_->indexToPos(  one_pt, one_pt_ );
                path.push_back( one_pt_ );
            }
            displayPath( multipaths_pub, path, 0.03, Eigen::Vector4d(0, 0.5, 0.5, 1), i, true );
        }
        return false;
#endif
        return true;
    }

    bool RHCROptManager::CBSInitState(
        const std::vector<Eigen::Vector3d> &start_pts, const std::vector<Eigen::Vector3d> &start_vels,
        const std::vector<Eigen::Vector3d> &start_accs, const std::vector<Eigen::Vector3d> &target_pts,
        const std::vector<Eigen::Vector3d> &target_vels, const double &ts,
        std::vector<poly_traj::MinJerkOpt> &initMJOs)
    {
        // 第一步: 获得离散路径解
        ros::Time time_start = ros::Time::now();
        std::vector<PlanResult<State, Action, double>> solution;
        if( !CBSSearch(solution, start_pts, target_pts) )
        {
            ROS_ERROR("RHCRSearch search failed!");
            return false;
        }
        
        // std::cout << "CBSInitState XXX" << std::endl;
        // // 等待3秒
        // ROS_INFO("Wait for 3 second.");
        // int count = 0;
        // while (ros::ok() && count++ < 3000)
        // {
        //      ros::spinOnce();
        //      ros::Duration(0.001).sleep();
        // }

        ros::Duration duration = ros::Time::now() - time_start;
        ROS_INFO( "CBS Running for %lf msecs", duration.toSec()*1000 );
#ifdef USE_REPLAN_STAT
        qianduan_ = duration.toSec()*1000;
#endif
        // 第二步: 逐步构造MINCO曲线
        for(int i = 0; i < rp_.central_num_; i ++)
        {
            // std::cout << "solution " << i << std::endl;
            // std::cout << solution[i] << std::endl;

            auto nodes = solution[i].states;
            /* basic params */
            Eigen::Matrix3d headState, tailState;  // 头状态, 尾状态
            Eigen::MatrixXd innerPs;               // 中间航点 = 轨迹段数 -1
            Eigen::VectorXd piece_dur_vec;         // 时间向量
            int piece_nums;                        // 轨迹段数 = 中间航点数目 + 1

            headState << start_pts[i], start_vels[i], start_accs[i];
            tailState << target_pts[i], target_vels[i], Eigen::Vector3d::Zero();
            // std::cout << "startandtarget" << std::endl;
            // std::cout << start_pts[i].transpose() << std::endl;
            // std::cout << target_pts[i].transpose() << std::endl;

            // 因为使用了局部规划, 故调整tailState的构造方法，下面这个调整方法是错误的，不能这样调整。因为局部速度不能去设置为0， 而且不好随意设置
            // Eigen::Vector3d local_target_pt;
            // grid_map_->indexToPos( Eigen::Vector3i(nodes.back().first.x, nodes.back().first.y, nodes.back().first.z), local_target_pt);
            // tailState << local_target_pt, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero();

            // 计算轨迹段数, 轨迹段数 必须大于等于1， rp_.polyTraj_piece_time默认值为10
            int t_piece = rp_.polyTraj_piece_time;

            // 这里向上取整是不是应该更好，我觉得改为ceil更好, 治标不治本
            piece_nums = round( (nodes.back().first.time - nodes.front().first.time) / t_piece );
            // piece_nums = ceil( (nodes.back().first.time - nodes.front().first.time) / t_piece );

            // 验证距离
            // std::cout << "time: " << (nodes.back().first.time - nodes.front().first.time) << std::endl;
            // std::cout << nodes.back().first << std::endl;
            // std::cout << nodes.front().first << std::endl;
            // std::cout << "dis: " << (Vector(nodes.back().first)-Vector(nodes.front().first)).norm() << std::endl;

            // piecenums应该大于等于1
            if ( piece_nums < 1 )
            {
                std::cout << "piece_nums: " << piece_nums << std::endl;
                piece_nums = 1;
                ROS_WARN("piece_nums<1");
            }
            //     std::cout << "piece_nums: " << piece_nums << std::endl;
            piece_dur_vec.resize(piece_nums);
            piece_dur_vec = Eigen::VectorXd::Constant( piece_nums, ts );
            innerPs.resize(3, piece_nums - 1);
            // 找到内插航点的位置
            int id = 0;
            Eigen::Vector3d inn_pos;
            // std::cout << "inn pos" << std::endl;
            // for (int j = 0; j < piece_nums - 1; j++) // 修复原始代码的错误
            for (int j = 1; j < piece_nums; j++)
            {
                // std::cout << Eigen::Vector3i(nodes[t_piece * j].first.x, 
                //     nodes[t_piece * j].first.y, 
                //     nodes[t_piece * j].first.z).transpose() << std::endl;
                grid_map_->indexToPos(Eigen::Vector3i(nodes[t_piece * j].first.x, 
                nodes[t_piece * j].first.y, 
                nodes[t_piece * j].first.z), inn_pos);

                // std::cout << inn_pos.transpose() << std::endl;
                innerPs.col(id++) = inn_pos;
            }

            piece_dur_vec(piece_dur_vec.size()-1) = (nodes.back().first.time - nodes[(piece_nums - 1) * t_piece].first.time) * ts / t_piece;

            initMJOs[i].reset(headState, tailState, piece_nums);
            initMJOs[i].generate(innerPs, piece_dur_vec);
        }
        return true;
    }
    
    bool RHCROptManager::CBSReplan(
        const std::vector<Eigen::Vector3d> &start_pts, const std::vector<Eigen::Vector3d> &start_vels,
        const std::vector<Eigen::Vector3d> &start_accs, const std::vector<Eigen::Vector3d> &target_pts,
        const std::vector<Eigen::Vector3d> &target_vels, const std::vector<int> &closeSet, ros::Time &cen_start_time)
    {
        // std::cout << "Debug: CBS Replan step 0" << std::endl;
#ifdef USE_REPLAN_STAT
        ros::Time time_start = ros::Time::now();
#endif
        rp_.central_num_ = closeSet.size();
        double ts = pp_.polyTraj_piece_length / pp_.max_vel_;

        // 第一步: 生成初始MINCO轨迹
        std::vector<poly_traj::MinJerkOpt> initMJOs;
        initMJOs.resize(rp_.central_num_);
        // 这里生成的轨迹是完整的，但是我们仅需要优化前w时刻
        if (!CBSInitState(start_pts, start_vels, start_accs, target_pts, target_vels, ts, initMJOs))
        {
            ROS_ERROR("RHCR Init trajectory failed!");
            return false;
        }
        // std::cout << "Debug: CBS Replan step 1" << std::endl;

#ifdef RHCR_MINCO_DEBUG
        initGenTrajsForDebug.resize(rp_.central_num_);
        for(int i = 0; i < rp_.central_num_; i++)
        {
            initGenTrajsForDebug[i] = initMJOs[i].getTraj();
        }
        return false;
#endif

// 需要调整PN，因为我们使用了有限时间窗口，需要确定合适的段数
#ifdef USE_RHCR_WINDOW

#ifdef SUPPORT_RHCR_LAB2
        // 设置优化时间窗口
        // 注释部分，用于提供全局轨迹的另一种方式
        double rhcr_window_time_t = 0;
        static bool flag_first_call = false;
        if ( !flag_first_call )
        {
            flag_first_call = true;
            rhcr_window_time_t = 0;
        }
        else
            rhcr_window_time_t = rhcr_window_time;
#else
        double rhcr_window_time_t = rhcr_window_time;
#endif

#endif


        // 获取轨迹的约束点集
        std::vector<Eigen::MatrixXd> cstr_ptss;
        cstr_ptss.resize(rp_.central_num_);
        ploy_traj_opt_->resizeTrajPara(rp_.central_num_);
        for(int i = 0; i < rp_.central_num_; i++)
        {
            // 获取约束点 轨迹段数 * 采样数
            cstr_ptss[i] = (initMJOs[i].getInitConstraintPoints(ploy_traj_opt_->get_cps_num_prePiece_()));
            vector<std::pair<int, int>> segments;
            if ( ploy_traj_opt_->finelyCheckAndSetConstraintPoints(ploy_traj_opt_->cpss_[i], segments, initMJOs[i], true) == PolyTrajOptimizer::CHK_RET::ERR)
            {
                ROS_ERROR("central init trajs CheckAndSet constraint failed!");
                return false;
            }
        }
        visualization_->displayCentralInitPathList(cstr_ptss, 0.2);

        // std::cout << "Debug: CBS Replan step 2" << std::endl;
        // 第二步: MINCO优化轨迹
        bool flag_success = false;
        std::vector<poly_traj::Trajectory> initTrajs;
        std::vector<Eigen::Matrix<double, 3, 3>> headStates, tailStates;
        std::vector<Eigen::MatrixXd> innerPtss;
        std::vector<Eigen::VectorXd> initTs;
        initTrajs.resize(rp_.central_num_);
        headStates.resize(rp_.central_num_);
        tailStates.resize(rp_.central_num_);
        innerPtss.resize(rp_.central_num_);
        initTs.resize(rp_.central_num_);
        for(int i = 0; i < rp_.central_num_; i ++)
        {
            initTrajs[i] = initMJOs[i].getTraj();
            int PN = initTrajs[i].getPieceNum();
            // std::cout << "PN: " << PN << std::endl;

            Eigen::MatrixXd all_pos = initTrajs[i].getPositions();
            innerPtss[i] = all_pos.block(0, 1, 3, PN - 1);
            Eigen::Matrix<double, 3, 3> headState, tailState;
            headState << initTrajs[i].getJuncPos(0), initTrajs[i].getJuncVel(0), initTrajs[i].getJuncAcc(0);
            tailState << initTrajs[i].getJuncPos(PN), initTrajs[i].getJuncVel(PN), initTrajs[i].getJuncAcc(PN);
            headStates[i] = headState;
            tailStates[i] = tailState;

            initTs[i] = initTrajs[i].getDurations();


            traj_.swarm_traj[closeSet[i]].drone_id = closeSet[i];
            traj_.swarm_traj[closeSet[i]].start_time = cen_start_time.toSec();
        }

#ifdef USE_RHCR_WINDOW
        // 设置优化时间窗口
        std::cout << "rhcr_window_time_t: " << rhcr_window_time_t << std::endl;
        ploy_traj_opt_->setRHCRWindow(rhcr_window_time_t);
#endif

#ifdef USE_REPLAN_STAT
        ploy_traj_opt_->setReplanTime(replan_thresh_);
#endif
        // std::cout << "Debug: CBS Replan step 4" << std::endl;
        double final_cost;
        // 群轨迹联合优化函数
#ifdef USE_REPLAN_STAT
        ros::Time time_start1 = ros::Time::now();
#endif
        flag_success = ploy_traj_opt_->cbsOptTraj(headStates, tailStates, innerPtss, initTs, cstr_ptss, final_cost, closeSet);
#ifdef USE_REPLAN_STAT
        ros::Duration duration = ros::Time::now() - time_start1;
        houduan_ = duration.toSec()*1000;
        duration = ros::Time::now() - time_start;
        allduan_ = duration.toSec()*1000;
#endif
        visualization_->displayCentralList(cstr_ptss, 0);

 #ifdef USE_REPLAN_STAT
        std_msgs::Float64MultiArray stat_msg;
        stat_msg.layout.dim.push_back(std_msgs::MultiArrayDimension());
        stat_msg.layout.dim[0].label = "values";
        stat_msg.layout.dim[0].size = 6;
        stat_msg.layout.dim[0].stride = 6;
#endif
        if ( !flag_success )
        {
#ifdef USE_REPLAN_STAT
            stat_msg.data = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            stat_pub.publish(stat_msg);
#endif
            ROS_ERROR("Multi-Trajectories Optimization Failure!");
            return false;
        }
        else
        {
            ploy_traj_opt_->printFinalCostDetails();
#ifdef USE_REPLAN_STAT
            all_traj_l_ = ploy_traj_opt_->finalCostSet_.part_total_l;
            all_traj_t_ = ploy_traj_opt_->finalCostSet_.part_total_t;
            all_traj_s_ = ploy_traj_opt_->finalCostSet_.part_total_s;

            // std::cout << "qian compute time: " << qianduan_ << "ms" << std::endl;
            // std::cout << "hou compute time: " << houduan_ << "ms" << std::endl;
            // std::cout << "all compute time: " << allduan_ << "ms" << std::endl;
            // std::cout << "all traj length: " << all_traj_l_ << "m" << std::endl;
            // std::cout << "all traj time: " << all_traj_t_ << "s" << std::endl;
            // std::cout << "all traj control: " << all_traj_s_  << std::endl;

            stat_msg.data = {qianduan_,houduan_,allduan_,all_traj_l_,all_traj_t_,all_traj_s_};
            stat_pub.publish(stat_msg);
#endif
        }
        return true;
    }

    bool RHCROptManager::setLocalTrajFromOpt(const poly_traj::MinJerkOpt &opt, const bool touch_goal, const double &world_time)
    {
        poly_traj::Trajectory traj = opt.getTraj();
        // 计算约束点;
        Eigen::MatrixXd cps = opt.getInitConstraintPoints(getCpsNumPrePiece());
        PtsChk_t pts_to_check;
        // 计算检测点
        bool ret = ploy_traj_opt_->computePointsToCheck(traj, ConstraintPoints::two_thirds_id(cps, touch_goal), pts_to_check);
        if ( ret )
            traj_.setLocalTraj(traj, pts_to_check, world_time );
        return ret;
    }

    void RHCROptManager::getLocalTarget(
        const double planning_horizen, const Eigen::Vector3d &start_pt,
        const Eigen::Vector3d &global_end_pt, Eigen::Vector3d &local_target_pos,
        Eigen::Vector3d &local_target_vel, bool &touch_goal)
    {
#ifndef USE_RHCR_WINDOW
        // 为了使得各条轨迹的长度不一，防止出现目标碰撞的问题
        // srand(time(0));
        // int random_num = rand() % 11; // 0-5
        // // std::cout << "random number: " << random_num << std::endl;
        // double planning_horizen_r = planning_horizen + (double)(random_num)*0.1;

        // static mt19937 engine(random_device{}());
        // uniform_int_distribution<int> dist(1, 5);
        // return dist(engine);
        // 初始化随机数引擎
        // std::random_device rd;
        // std::mt19937 gen(rd());
        // // 定义1-5的均匀分布
        // std::uniform_int_distribution<int> distrib(-4, 4);
        // // 生成并输出随机数
        // double planning_horizen_r = planning_horizen + (double)(distrib(gen))*0.25;
        
        double planning_horizen_r = planning_horizen;
#else
        double planning_horizen_r = planning_horizen;
#endif

        // std::cout << "horizon distance: " << planning_horizen_r << std::endl;

        double t;
        touch_goal = false;

        traj_.global_traj.last_glb_t_of_lc_tgt = traj_.global_traj.glb_t_of_lc_tgt;

        double t_step = planning_horizen_r / 20 / pp_.max_vel_;
        // double dist_min = 9999, dist_min_t = 0.0;

        // 从当前局部目标的全局轨迹时间往后遍历，直到遍历到最终时间，遍历步长为 t_step
        for ( t = traj_.global_traj.glb_t_of_lc_tgt;
            t < (traj_.global_traj.global_start_time + traj_.global_traj.duration);
            t += t_step )
        {
            // 获取当前t时刻的位置
            Eigen::Vector3d pos_t = traj_.global_traj.traj.getPos(t - traj_.global_traj.global_start_time);

            // 如果局部目标被障碍物占据，则跳过， 这是我的新增代码
            if ( grid_map_->getInflateOccupancy(pos_t) )
                continue;


            // 计算距离开始位置的距离
            double dist = (pos_t - start_pt).norm();

            // 如果大于规范范围，便获取位置和时间
            if (dist >= planning_horizen_r)
            {
                local_target_pos = pos_t;
                traj_.global_traj.glb_t_of_lc_tgt = t;
                break;
            }
        }

        // 如果局部目标的时刻超过了整段时间长度
        if ( (t - traj_.global_traj.global_start_time) >= traj_.global_traj.duration - 1e-5) // Last global point
        {
            local_target_pos = global_end_pt;
            traj_.global_traj.glb_t_of_lc_tgt = traj_.global_traj.global_start_time + traj_.global_traj.duration;
            touch_goal = true;
        }

        // 如果局部目标到全局目标靠最大加速度模型还不能制动，那么末端速度设置为0
        if ((global_end_pt - local_target_pos).norm() < (pp_.max_vel_ * pp_.max_vel_) / (2 * pp_.max_acc_))
        {
            local_target_vel = Eigen::Vector3d::Zero();
        }
        // 否则按照轨迹取相应时刻的速度
        else
        {
            local_target_vel = traj_.global_traj.traj.getVel(t - traj_.global_traj.global_start_time);
        }
    }

    // void RHCROptManager::getLocalTargetByTime(
    //     const double planning_horizen_t,
    //     const Eigen::Vector3d &start_pt, const Eigen::Vector3d &global_end_pt,
    //     Eigen::Vector3d &local_target_pos, Eigen::Vector3d &local_target_vel,
    //     bool &touch_goal)
    // {
    //     double t = traj_.global_traj.glb_t_of_lc_tgt + planning_horizen_t;
    //     touch_goal = false;
    //     traj_.global_traj.last_glb_t_of_lc_tgt = traj_.global_traj.glb_t_of_lc_tgt;

    //     local_target_pos = traj_.global_traj.traj.getPos(t - traj_.global_traj.global_start_time);

    //     // 如果局部目标的时刻超过了整段时间长度
    //     if ( (t - traj_.global_traj.global_start_time) >= traj_.global_traj.duration - 1e-5) // Last global point
    //     {
    //         local_target_pos = global_end_pt;
    //         traj_.global_traj.glb_t_of_lc_tgt = traj_.global_traj.global_start_time + traj_.global_traj.duration;
    //         touch_goal = true;
    //     }

    //     // 如果局部目标到全局目标靠最大加速度模型还不能制动，那么末端速度设置为0
    //     if ((global_end_pt - local_target_pos).norm() < (pp_.max_vel_ * pp_.max_vel_) / (2 * pp_.max_acc_))
    //     {
    //         local_target_vel = Eigen::Vector3d::Zero();
    //     }
    //     // 否则按照轨迹取相应时刻的速度
    //     else
    //     {
    //         local_target_vel = traj_.global_traj.traj.getVel(t - traj_.global_traj.global_start_time);
    //     }
    // }

    bool RHCROptManager::EmergencyStop(Eigen::Vector3d stop_pos)
    {
        // 头状态和尾状态一致
        auto ZERO = Eigen::Vector3d::Zero();
        Eigen::Matrix<double, 3, 3> headState, tailState;
        headState << stop_pos, ZERO, ZERO;
        tailState = headState;
        poly_traj::MinJerkOpt stopMJO;
        stopMJO.reset(headState, tailState, 2);
        stopMJO.generate(stop_pos, Eigen::Vector2d(1.0, 1.0));
        setLocalTrajFromOpt(stopMJO, false, ros::Time::now().toSec());
        return true;
    }
#ifdef RHCR_DEBUG
    // 基于ROS可视化被规划的路径
    void RHCROptManager::displayPath(ros::Publisher &pub, const vector<Eigen::Vector3d> &list, double scale, Eigen::Vector4d color, int id, bool show_sphere /* = true */)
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
#endif

    bool RHCROptManager::planGlobalTrajWaypoints(
        const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
        const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
        const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
    {

        poly_traj::MinJerkOpt globalMJO;
        Eigen::Matrix<double, 3, 3> headState, tailState;
        headState << start_pos, start_vel, start_acc;
        tailState << waypoints.back(), end_vel, end_acc;
        Eigen::MatrixXd innerPts;

        if (waypoints.size() > 1)
        {

            innerPts.resize(3, waypoints.size() - 1);
            for (int i = 0; i < (int)waypoints.size() - 1; ++i)
            {
                innerPts.col(i) = waypoints[i];
            }
        }
        else
        {
            if (innerPts.size() != 0)
            {
                ROS_ERROR("innerPts.size() != 0");
            }
        }

        globalMJO.reset(headState, tailState, waypoints.size());

        double des_vel = pp_.max_vel_ / 1.5;
        Eigen::VectorXd time_vec(waypoints.size());

        for (int j = 0; j < 2; ++j)
        {
            for (size_t i = 0; i < waypoints.size(); ++i)
            {
                time_vec(i) = (i == 0) ? (waypoints[0] - start_pos).norm() / des_vel
                                    : (waypoints[i] - waypoints[i - 1]).norm() / des_vel;
            }

            globalMJO.generate(innerPts, time_vec);

            if (globalMJO.getTraj().getMaxVelRate() < pp_.max_vel_ ||
                start_vel.norm() > pp_.max_vel_ ||
                end_vel.norm() > pp_.max_vel_)
            {
                break;
            }

            if (j == 2)
            {
                ROS_WARN("Global traj MaxVel = %f > set_max_vel", globalMJO.getTraj().getMaxVelRate());
                cout << "headState=" << endl
                    << headState << endl;
                cout << "tailState=" << endl
                    << tailState << endl;
            }

            des_vel /= 1.5;
        }

        auto time_now = ros::Time::now();
        traj_.setGlobalTraj(globalMJO.getTraj(), time_now.toSec());

        return true;
    }

}

// 截取轨迹实现方法的实现
// #ifdef USE_RHCR_WINDOW
//             if ( rhcr_window_time_t > 0 )
//             {
//                 double tmp_rhcr_window_time_t = rhcr_window_time_t;
//                 // 根据时间窗口确定PN
//                 PN = initTrajs[i].locatePieceIdx(tmp_rhcr_window_time_t);
//             }
// #endif

            // std::cout << "head state" << std::endl;
            // std::cout << headState << std::endl;
            // std::cout << "tail state" << std::endl;
            // std::cout << tailState << std::endl;
// 截取轨迹方法的实现
// #ifdef USE_RHCR_WINDOW
//             initTs[i] = initTrajs[i].getDurations(PN);
//             // std::cout << "Total Duration: " << initTrajs[i].getTotalDuration() << " " << initTrajs[i].getTotalDuration(PN) << std::endl;
//             // std::cout << "Duration Vector: " << initTs[i].transpose() << std::endl;
//             // std::cout << "Duration Vector: " << initTrajs[i].getDurations().transpose() << std::endl;
// #else
//             initTs[i] = initTrajs[i].getDurations();
// #endif



    // 检查当前无人机与目标无人机是否碰撞
    // bool RHCROptManager::checkCollision(int drone_id)
    // {
    //     // It means my first planning has not started
    //     if ( traj_.local_traj.start_time < 1e9 ) 
    //         return false;

    //     // 获取当前无人机的开始时间
    //     double my_traj_start_time = traj_.local_traj.start_time;
    //     // 获取目标无人机的开始时间
    //     double other_traj_start_time = traj_.swarm_traj[drone_id].start_time;
    //     // 两个开始时间取最大值
    //     double t_start = max(my_traj_start_time, other_traj_start_time);
    //     // 两个结束时间取最小值
    //     double t_end = min(
    //         my_traj_start_time + traj_.local_traj.duration * 2 / 3, 
    //         other_traj_start_time + traj_.swarm_traj[drone_id].duration);

    //     // 从开始时间到结束时间, 按照0.03的尺度采样
    //     for (double t = t_start; t < t_end; t += 0.03)
    //     {
    //         if ((traj_.local_traj.traj.getPos(t - my_traj_start_time) -
    //             traj_.swarm_traj[drone_id].traj.getPos(t - other_traj_start_time))
    //                 .norm() < getSwarmClearance())
    //         {
    //             return true;
    //         }
    //     }
    //     return false;
    // }

    // 其实,这个方法也有重要的BUG, 一是因为生存的开始路径, 只是与环境不发生冲突, 但最终的轨迹没有经过优化, 还是与环境冲突.
    // 二是, 其还是没有解决相互防撞的问题.
    // 与其如此, 不如直接生成无冲突轨迹;
    // bool RHCROptManager::planGlobalTraj(
    //     const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
    //     const Eigen::Vector3d &start_acc, const Eigen::Vector3d &end_pos,
    //     const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
    // {
        // // 根据初始位置和末端位置, 基于CBS(A*)搜索出无冲突路径
        // Eigen::Vector3i start_idx, goal_idx;
        // grid_map_->posToIndex( start_pos, start_idx );
        // Location startLocation(start_idx(0), start_idx(1), start_idx(2));
        // State startState( 0, start_idx(0), start_idx(1), start_idx(2) );
        // grid_map_->posToIndex( end_pos, goal_idx);
        // Location goalLocation( goal_idx(0), goal_idx(1), goal_idx(2));
        // State goalState(-1, goal_idx(0), goal_idx(1), goal_idx(2));

        // // 设置开始和目标位置 加一个判断, 是否出界和与障碍物碰撞 TO DO
        // std::vector<Location> startLocations, goalLocations;
        // std::vector<State> startStates, goalStates;
        // startLocations.push_back(startLocation);
        // startStates.push_back(startState);
        // goalLocations.push_back(goalLocation);
        // goalStates.push_back(goalState);

        // 设置无人机的数量和半径大小 small drone d = 0.11; big drone d = 0.25
        // std::vector<double> quad_size( 1, rp_.drone_radius_ );
        // // 初始化地图环境
        // Environment mapf(startLocations, goalLocations, quad_size, grid_map_->mp_.resolution_, grid_map_);
        // // 初始化搜索器
        // RHCR<State, Action, double, Conflict, Constraints, Environment> rhcr(mapf);
        // std::vector<PlanResult<State, Action, double>> solution;
        // bool success = rhcr.generateRootNode(startStates, goalStates, solution);
        // if ( !success ) 
        // {
        //     ROS_ERROR("AStar Solver Failed!");
        //     return false;
        // }

        // // std::cout << "planGlobalTraj step: 3" << std::endl;
        // // 第二步: 将无冲突路径转换为航点
        // auto nodes = solution[0].states;
        // int t_piece = rp_.polyTraj_piece_time; // 控制选择航点数目
        // int piece_nums = round( (nodes.back().first.time - nodes.front().first.time) / t_piece );

        // Eigen::Vector3d inn_pos;
        // std::vector<Eigen::Vector3d> waypoints;
        // for (int j = 0; j < piece_nums - 1; j++)
        // {
        //     grid_map_->indexToPos(Eigen::Vector3i(nodes[t_piece * j].first.x, 
        //     nodes[t_piece * j].first.y, 
        //     nodes[t_piece * j].first.z), inn_pos);
        //     waypoints.push_back(inn_pos);
        // }
        // std::cout << "planGlobalTraj step: " << piece_nums << std::endl;
        // return planGlobalTrajWaypoints(start_pos,start_vel,start_acc,waypoints,end_vel,end_acc);
    // }

    // bool RHCROptManager::planGlobalTrajWaypoints(
    //     const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel,
    //     const Eigen::Vector3d &start_acc, const std::vector<Eigen::Vector3d> &waypoints,
    //     const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
    // {

    //     poly_traj::MinJerkOpt globalMJO;
    //     Eigen::Matrix<double, 3, 3> headState, tailState;
    //     headState << start_pos, start_vel, start_acc;
    //     tailState << waypoints.back(), end_vel, end_acc;
    //     Eigen::MatrixXd innerPts;

	// 	// 如果航点数量大于1
    //     if (waypoints.size() > 1)
    //     {
	// 		// 初始化内插航点
    //         innerPts.resize(3, waypoints.size() - 1);
    //         for (int i = 0; i < (int)waypoints.size() - 1; ++i)
    //         {
    //             innerPts.col(i) = waypoints[i];
    //         }
    //     }
    //     else
    //     {
    //         if (innerPts.size() != 0)
    //         {
    //             ROS_ERROR("innerPts.size() != 0");
    //         }
    //     }

	// 	// 直接根据航点向量生成初始MINCO轨迹
    //     globalMJO.reset(headState, tailState, waypoints.size());

	// 	// 设计目标速度，可进一步减小速度，最多迭代两次
    //     double des_vel = pp_.max_vel_ / 1.5;
    //     Eigen::VectorXd time_vec(waypoints.size());

    //     for (int j = 0; j < 2; ++j)
    //     {
    //         for (size_t i = 0; i < waypoints.size(); ++i)
    //         {
    //             time_vec(i) = (i == 0) ? (waypoints[0] - start_pos).norm() / des_vel
    //                                    : (waypoints[i] - waypoints[i - 1]).norm() / des_vel;
    //         }

    //         globalMJO.generate(innerPts, time_vec);

    //         if (globalMJO.getTraj().getMaxVelRate() < pp_.max_vel_ ||
    //             start_vel.norm() > pp_.max_vel_ ||
    //             end_vel.norm() > pp_.max_vel_)
    //         {
    //             break;
    //         }

    //         if (j == 2)
    //         {
    //             ROS_WARN("Global traj MaxVel = %f > set_max_vel", globalMJO.getTraj().getMaxVelRate());
    //             cout << "headState=" << endl
    //                  << headState << endl;
    //             cout << "tailState=" << endl
    //                  << tailState << endl;
    //         }

    //         des_vel /= 1.5;
    //     }

    //     auto time_now = ros::Time::now();
    //     // 核心在这里设置为全局轨迹
    //     traj_.setGlobalTraj(globalMJO.getTraj(), time_now.toSec());

    //     return true;
    // }
