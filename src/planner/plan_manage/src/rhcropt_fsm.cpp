#include <plan_manage/rhcropt_fsm.h>

namespace rhcropt
{
    void RHCROptFSM::init(ros::NodeHandle &nh)
    {
        // 设定状态机初始状态
        exec_state_ = FSM_EXEC_STATE::INIT;                                                                 // 开始状态
        have_odom_ = false;                                                                                 // 接收到里程计消息
        have_trigger_ = false;                                                                              // 接收到触发命令
        have_target_ = false;                                                                               // 接收到目标
        have_new_target_ = false;                                                                           // 在已有目标的情况下, 获取到新目标
        reach_goal_ = false;
        touch_goal_ = false;

        // 集群规划相关参数初始状态
        flag_central_plan_ = false;                                                                         // 收到规划指令
        flag_cen_replan_ = false;                                                                           // 收到重规划指令
        flag_main_compute_ = false;                                                                         // 当前无人机负责CBS-MINCO计算过程
        have_rec_local_map_ = false;                                                                        // 收到局部信息
        have_recv_central_traj_ = false;                                                                    // 收到规划好的轨迹

        // 紧急制动相关
        flag_escape_emergency_ = true;
        enable_fail_safe_ = true;

        // 读取状态机参数内容
        nh.param("fsm/flight_type", target_type_, -1);                                                      // 飞行类型
        nh.param("fsm/realworld_experiment", flag_realworld_experiment_, false);                            // 仿真还是实飞
        nh.param("fsm/waypoint_num", waypoint_num_, -1);                                                    // 飞行类型为预设时, 读取的航点数
        wpt_id_ = 0;
        for (int i = 0; i < waypoint_num_; i++)
        {
            nh.param("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0], -1.0);
            nh.param("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1], -1.0);
            nh.param("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2], -1.0);
        }
        nh.param("fsm/planning_horizon", planning_horizon_, -1.0);                                         // 重规划范围
        nh.param("fsm/thresh_replan_time", replan_thresh_, -1.0);                                          // 重规划时间, 默认为1秒
        nh.param("fsm/thresh_no_replan_meter", no_replan_thresh_, -1.0);                                   // 接近到达航点的距离
        have_trigger_ = !flag_realworld_experiment_;                                                       // 仿真情况下直接打开触发



        // 初始化规划器和可视化器
        visualization_.reset(new PlanningVisualization(nh));
        planner_manager_.reset(new RHCROptManager);
        planner_manager_->initPlanModules(nh, visualization_);

        if ( planner_manager_->pp_.drone_id == 0 )
            printFSMParemeters();

        // 初始化有限状态机和碰撞检测两个定时器
        exec_timer_ = nh.createTimer(ros::Duration(0.005), &RHCROptFSM::execFSMCallback, this);
        task_timer_ = nh.createTimer(ros::Duration(0.01), &RHCROptFSM::execTaskCallback, this);

        // 在调试优化前的轨迹，因为没有优化，会一直有碰撞检测错误，因此在调试该过程注释碰撞检测功能
#ifndef DEBUG_FOR_SUPPORT_RHCR_MINCO_DEBUG
        // safety_timer_ = nh.createTimer(ros::Duration(0.05), &RHCROptFSM::checkCollisionCallback, this);
#endif

        // 一系列订阅器和发布器
        // 接收自己的里程计信息和所有无人机的里程计信息
        odom_sub_ = nh.subscribe("odom_world", 1, &RHCROptFSM::odometryCallback, this);

        // 使用MINCO轨迹实现无人机之间的轨迹共享
        broadcast_ploytraj_pub_ = nh.advertise<traj_utils::MINCOTraj>("planning/broadcast_traj_send", 10);
        broadcast_ploytraj_sub_ = nh.subscribe<traj_utils::MINCOTraj>("planning/broadcast_traj_recv", 100,
                                                                &RHCROptFSM::RecvBroadcastMINCOTrajCallback,
                                                                this,
                                                                ros::TransportHints().tcpNoDelay());
        
        // 用于群规划的准备内容, 每个无人机发布自己的局部信息, 然后收集整体的
        central_state_pub_ = nh.advertise<traj_utils::CentralState>("/local_target_from_planner", 10);
        central_state_sub_ = nh.subscribe("/local_target_to_planner", 100, 
                                                &RHCROptFSM::RecvBroadcastCentralStateCallback, 
                                                this, 
                                                ros::TransportHints().tcpNoDelay());

        // 发布集中式重规划指令
        cen_replan_pub_ = nh.advertise<std_msgs::UInt8MultiArray>("/cen_replan_from_planner", 10);
        cen_replan_sub_ = nh.subscribe("/cen_replan_to_planner", 100, 
                                                &RHCROptFSM::RecvBroadcastCenReplanCallback, 
                                                this, 
                                                ros::TransportHints().tcpNoDelay());

        // 发布自己的轨迹给控制器执行
        poly_traj_pub_ = nh.advertise<traj_utils::PolyTraj>("planning/trajectory", 10);
        // 发布自己是否到达目标
        reach_goal_pub_ = nh.advertise<std_msgs::Int32>("/reach_goal_flag", 10);

        // 发布心跳包和检测存活的无人机
        heartbeat_pub_ = nh.advertise<std_msgs::Empty>("planning/heartbeat", 10);
        agent_alive_pub_ = nh.advertise<traj_utils::DecenPos>("/alive", 10);
        agent_alive_sub_ = nh.subscribe("/alive", 100, &RHCROptFSM::agentAliveCallback, this, ros::TransportHints().tcpNoDelay());
        // 调试数据
        data_disp_pub_ = nh.advertise<traj_utils::DataDisp>("planning/data_display", 100);

        // 规划前往目标点
        if (target_type_ == TARGET_TYPE::MANUAL_TARGET)
        {
            waypoint_sub_ = nh.subscribe("/waypoint_generator/waypoints", 1, &RHCROptFSM::waypointCallback, this, ros::TransportHints().tcpNoDelay() );
            // 收到航点后, 回调函数会自动触发, 规划前往目标点
        }
        else if (target_type_ == TARGET_TYPE::PRESET_TARGET)
        {
            // 注意这里存在一个问题, 如果是实际飞行情况下, 需要发送一个/traj_start_trigger话题的消息, 从而触发该函数
            trigger_sub_ = nh.subscribe("/traj_start_trigger", 1, &RHCROptFSM::triggerCallback, this);
            // 等待2秒很有必要, 等待一些回调函数更新
            ROS_INFO("Wait for 2 second.");
            int count = 0;
            while (ros::ok() && count++ < 2000)
            {
                ros::spinOnce();
                ros::Duration(0.001).sleep();
            }
            // 读取第一个给定航点并规划前往
            readGivenWpsAndPlan();
        }
        else
        {
            // 错误的类型
            cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
        }
    }

    // 打印FSM状态机参数
    void RHCROptFSM::printFSMParemeters()
    {
        static string target_type_str[9] = {"NONE", "MANUAL_TARGET", "PRESET_TARGET", "REFENCE_PATH"};
        std::cout << "FSM Parameters: " << std::endl;
        std::cout << "Target Type: " << target_type_str[target_type_] << std::endl;
        if ( target_type_ == TARGET_TYPE::PRESET_TARGET )
        {
            std::cout << "Waypoint Num: " << waypoint_num_ <<  std::endl;
            for(int i = 0; i < waypoint_num_; i++ )
            {
                std::cout << "waypoint " << i << " :(" << waypoints_[i][0] << ", " << waypoints_[i][1] << ", " << waypoints_[i][2] << ")" << std::endl;
            }
        }
        string expr_str = flag_realworld_experiment_? "realworld_experiment" : "simulation_experiment";
        std::cout << expr_str << std::endl;
        std::cout << "no_replan_thresh_: " << no_replan_thresh_ << "m" << std::endl;
        std::cout << "replan_thresh_: " << replan_thresh_ << "s" << std::endl;
    }

    // 以每10ms循环一次
    void RHCROptFSM::execFSMCallback(const ros::TimerEvent &e)
    {
        exec_timer_.stop();
        // ros::Time time_start = ros::Time::now();

        // 状态机切换逻辑
        switch (exec_state_)
        {
        case INIT:
            if ( !have_odom_ ) 
                goto force_return;
            changeFSMExecState(WAIT_TARGET, "FSM");
            break;

        case WAIT_TARGET:
            if ( !have_target_ || !have_trigger_ )
                goto force_return;
            changeFSMExecState(CEN_REPLAN_TRAJ, "FSM");
            break;
        case CEN_REPLAN_TRAJ:            
            // 主计算单元, 并且 已经接收到规划内容
            if( flag_main_compute_ && have_rec_local_map_ ) 
            {
                if( planCBSLocalTraj(1) )
                {
                    changeFSMExecState( CEN_EXEC_TRAJ, "FSM" );
                    have_rec_local_map_ = false;
                    flag_main_compute_ = false;

                    flag_escape_emergency_ = true;
                }
                else
                {
                    ROS_WARN("RHCROPT FAILED!");
                    have_rec_local_map_ = false;
                    flag_main_compute_ = false;
                    changeFSMExecState( CEN_REPLAN_TRAJ, "FSM" );
                }
            }
            break;
        case CEN_EXEC_TRAJ:
            if( have_recv_central_traj_ && flag_central_plan_ )
            {
                LocalTrajData *info = &planner_manager_->traj_.local_traj;
                double t_cur = ros::Time::now().toSec() - info->start_time;
                Eigen::Vector3d pos;
                if( t_cur >= 0 )
                {
                    t_cur = min(info->duration, t_cur);
                    pos = info->traj.getPos(t_cur);

                    if ( target_type_ == TARGET_TYPE::PRESET_TARGET )
                    {
                        // static int count_tmp = 0;
                        // count_tmp ++;
                        // if( planner_manager_->pp_.drone_id == groupSet_[0] && count_tmp == 50 )
                        // {
                        //     count_tmp = 0;
                        //     std::cout << "planner_manager_->pp_.drone_id " << planner_manager_->pp_.drone_id << " groupSet_[0] " << groupSet_[0] << std::endl;
                        //     std::cout << "(end_pt_ - pos).norm(): " << (end_pt_ - pos).norm() << std::endl;
                        //     std::cout << "t_cur: " << t_cur << " " << "info->duration: " << info->duration << std::endl;
                        //     // std::cout << "(pos - wps_[waypoint_num_ - 1] ).norm(): " << (pos - wps_[waypoint_num_ - 1] ).norm() << std::endl;
                        // }

                        // 有多个航点的时候， 即将到达中途航点中
                        if ( (wpt_id_ < waypoint_num_ - 1) && (end_pt_ - pos).norm() < no_replan_thresh_ )
                        {
                            have_recv_central_traj_ = false;
                            wpt_id_++;
                            planNextWaypoint( wps_[wpt_id_] );
                            ROS_WARN("CENTRAL PLAN WAYPOINTS!, Drone: %d, Move to Waypoint %d",planner_manager_->pp_.drone_id, wpt_id_);

                            // std_msgs::UInt8MultiArray group_msg;
                            // groupSet2ROSMsg(group_msg);
                            // cen_replan_pub_.publish(group_msg);
                        }
                        // 即将到达终点
                        else if ( (pos - wps_[waypoint_num_ - 1] ).norm() < 0.5 )
                        {
                            // std::cout << "kaojin: planner_manager_->pp_.drone_id " << planner_manager_->pp_.drone_id << " groupSet_[0] " << groupSet_[0] << std::endl;

                            if ( !reach_goal_ )
                            {
                                std_msgs::Int32 reach_msg;
                                reach_msg.data = planner_manager_->pp_.drone_id;
                                reach_goal_pub_.publish(reach_msg);
                                reach_goal_ = true;
                                std::cout << "send UAV " << planner_manager_->pp_.drone_id << " will reach the goal" << std::endl;
                            }

                            if ( t_cur > info->duration -1e-2 )
                            {
                                have_target_ = false;

                                have_recv_central_traj_ = false;
                                flag_central_plan_ = false;
                                
                                changeFSMExecState( WAIT_TARGET, "FSM" );
                                ROS_WARN("CENTRAL REACH TARGET!, Drone: %d",planner_manager_->pp_.drone_id);
                                goto force_return;
                            }
                        }
#ifdef USE_LOCAL_TARGET                        
                        // 在中途
                        else if ( t_cur > replan_thresh_ )
                        {
                            // std::cout << "zhongtu: planner_manager_->pp_.drone_id " << planner_manager_->pp_.drone_id << " groupSet_[0] " << groupSet_[0] << std::endl;
                            if( planner_manager_->pp_.drone_id == groupSet_[0] )
                            {
                                std_msgs::UInt8MultiArray group_msg;
                                groupSet2ROSMsg(group_msg);
                                cen_replan_pub_.publish(group_msg);
                            }
                            have_recv_central_traj_ = false;
                            changeFSMExecState( CEN_REPLAN_TRAJ, "FSM" );
                        }
#endif
                    }
                    // 手动设置航点
                    else if ( target_type_ == TARGET_TYPE::MANUAL_TARGET )
                    {
                        // 即将到达终点
                        if ( (pos - end_pt_ ).norm() < no_replan_thresh_ )
                        {
                            if ( !reach_goal_ )
                            {
                                std_msgs::Int32 reach_msg;
                                reach_msg.data = planner_manager_->pp_.drone_id;
                                reach_goal_pub_.publish(reach_msg);
                                reach_goal_ = true;
                            }

                            if ( t_cur > info->duration -1e-2 )
                            {
                                have_target_ = false;

                                flag_central_plan_ = false;
                                have_recv_central_traj_ = false;

                                changeFSMExecState( WAIT_TARGET, "FSM" );
                                ROS_WARN("CENTRAL REACH TARGET!, Drone: %d",planner_manager_->pp_.drone_id);
                            }
                        }
#ifdef USE_LOCAL_TARGET                         
                        // 在中途
                        else if ( t_cur > replan_thresh_ )
                        {
                            if( planner_manager_->pp_.drone_id == groupSet_[0] )
                            {
                                std_msgs::UInt8MultiArray group_msg;
                                groupSet2ROSMsg(group_msg);
                                cen_replan_pub_.publish(group_msg);
                            }
                            have_recv_central_traj_ = false;
                            changeFSMExecState( CEN_REPLAN_TRAJ, "FSM" );
                        }
#endif
                    }
                }
            }
            break;
        case EMERGENCY_STOP:
        {
            if ( flag_escape_emergency_ )
            {
                callEmergencyStop(odom_pos_);
            }
            else
            {
                if ( enable_fail_safe_ && odom_vel_.norm() < 0.1 )
                {
                    changeFSMExecState(WAIT_TARGET, "FSM");
                }
            }
            flag_escape_emergency_ = false;
            break;
        }

        }
        force_return:
            exec_timer_.start();

        // ros::Duration duration = ros::Time::now() - time_start;
        // ROS_INFO( "execFSMCallback Running for %lf secs", duration.toSec()*1000 );
    }

    // 打印状态机状态变更, new_state为更新状态, pos_call为打印内容
    void RHCROptFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
    {
        static string state_str[5] = {"INIT", "WAIT_TARGET", "CEN_REPLAN_TRAJ", "CEN_EXEC_TRAJ", "EMERGENCY_STOP" };
        int pre_s = int(exec_state_);
        exec_state_ = new_state;
        std::cout << "[" + pos_call + "]" << ", Drone:" << planner_manager_->pp_.drone_id << ", from " + state_str[pre_s] + " to " + state_str[int(new_state)] << std::endl;
    }

    // 打印当前状态机状态
    void RHCROptFSM::printFSMExecState()
    {
        static string state_str[5] = {"INIT", "WAIT_TARGET", "CEN_REPLAN_TRAJ", "CEN_EXEC_TRAJ", "EMERGENCY_STOP" };
        std::cout << "\r[FSM]: state: " + state_str[int(exec_state_)] << ", Drone:" << planner_manager_->pp_.drone_id << std::endl;
    }

    // 以每10ms循环一次
    void RHCROptFSM::execTaskCallback(const ros::TimerEvent &e)
    {
#if 0
        // 发布心跳包
        std_msgs::Empty heartbeat_msg;
        heartbeat_pub_.publish(heartbeat_msg);

        // 打印调试数据
        data_disp_.header.stamp = ros::Time::now();
        data_disp_pub_.publish(data_disp_);
#endif
        // 每隔5秒打印有限状态机状态
        static int fsm_num = 0;
        fsm_num++;
        if ( fsm_num == 1000 )
        {
            fsm_num = 0;
            printFSMExecState();
        }

        // 发布存活无人机 
        traj_utils::DecenPos pos_msg;
        pos_msg.drone_id = planner_manager_->pp_.drone_id;
        pos_msg.reach_goal = (int)(reach_goal_);
        pos_msg.odom_p[0] = odom_pos_(0);
        pos_msg.odom_p[1] = odom_pos_(1);
        pos_msg.odom_p[2] = odom_pos_(2);
        agent_alive_pub_.publish(pos_msg);

        // 2秒清空存活无人机信息
        static int count = 0;
        count++;
        if ( count == 20000 )
        {
            count = 0;
            aliveSet_.clear();
        }

        // 发布更新的规划信息
        shareLocalInfo();

        // std::cout << "flag_central_plan_ && flag_cen_replan_: " << flag_central_plan_ << " " << flag_cen_replan_ << std::endl;
    }

    // 以50ms循环一次
    void RHCROptFSM::checkCollisionCallback(const ros::TimerEvent &e)
    {
        LocalTrajData *info = &planner_manager_->traj_.local_traj;
        auto map = planner_manager_->grid_map_;
        double t_cur = ros::Time::now().toSec() - info->start_time;
        PtsChk_t pts_chk = info->pts_chk;

        if (exec_state_ == WAIT_TARGET || info->traj_id <= 0)
            return;
        
        // 检查深度信息是否丢失
        if ( map->getOdomDepthTimeout() )
        {
            ROS_ERROR("Depth Lost! EMERGENCY_STOP");
            enable_fail_safe_ = false;
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
        }

        // 检查轨迹
        const double CLEARANCE = 0.8 * planner_manager_->getSwarmClearance();
        double t_temp = t_cur; // t_temp will be changed in the next function!

        // 定位到当前轨迹属于哪一段
        int i_start = info->traj.locatePieceIdx(t_temp);// * planner_manager_->getCpsNumPrePiece();

        // static bool flag_temp =  true;
        // if ( flag_temp )
        // {
        //     flag_temp = false;
        //     std::cout << "i_start: " << i_start << std::endl;
        //     std::cout << "traj pieces num: " << info->traj.getPieceNum() << std::endl;
        //     std::cout << "pts_chk size: " << pts_chk.size() << std::endl;
        // }

        if ( i_start >= (int)pts_chk.size() )
        {
            ROS_ERROR("i_start >= pts_chk.size()");
            return;
        }
        size_t j_start = 0;
        // cout << "i_start=" << i_start << " pts_chk.size()=" << pts_chk.size() << " pts_chk[i_start].size()=" << pts_chk[i_start].size() << endl;
        for (; i_start < (int)pts_chk.size(); ++i_start)
        {
            for ( j_start = 0; j_start < pts_chk[i_start].size(); ++j_start )
            {
                if ( pts_chk[i_start][j_start].first > t_cur )
                {
                    goto find_ij_start;
                }
            }
        }
    find_ij_start:
        // const bool touch_the_end = ((local_target_pt_ - end_pt_).norm() < 1e-2);
        // size_t i_end = touch_the_end ? pts_chk.size() : pts_chk.size() * 3 / 4;
        size_t i_end = pts_chk.size();
        for (size_t i = i_start; i < i_end; ++i)
        {
            for (size_t j = j_start; j < pts_chk[i].size(); ++j)
            {
                // 获取检测点的时间和位置
                double t = pts_chk[i][j].first;
                Eigen::Vector3d p = pts_chk[i][j].second;

                // 判断检测点是否与障碍物碰撞
                bool dangerous = false;
                dangerous |= map->getInflateOccupancy(p);

                // 判断监测点与其他轨迹的碰撞
                for (size_t id = 0; id < planner_manager_->traj_.swarm_traj.size(); id++)
                {
                    if ((planner_manager_->traj_.swarm_traj.at(id).drone_id != (int)id) ||
                        (planner_manager_->traj_.swarm_traj.at(id).drone_id == planner_manager_->pp_.drone_id))
                    {
                        continue;
                    }

                    // double t_X = t - (info->start_time - planner_manager_->traj_.swarm_traj.at(id).start_time);
                    double t_X = t + (info->start_time - planner_manager_->traj_.swarm_traj.at(id).start_time);
                    if ( t_X > 0 && t_X < planner_manager_->traj_.swarm_traj.at(id).duration )
                    {
                        Eigen::Vector3d swarm_pridicted = planner_manager_->traj_.swarm_traj.at(id).traj.getPos(t_X);
                        double dist = (p - swarm_pridicted).norm();

                        if (dist < CLEARANCE)
                        {
                            ROS_WARN("swarm distance between drone %d and drone %d is %f, too close!", planner_manager_->pp_.drone_id, (int)id, dist);
                            dangerous = true;
                            break;
                        }
                    }
                }
                // 碰撞情况处理
                if (dangerous)
                {
                    // 集中式轨迹冲突, 开展重规划
                    if( flag_central_plan_ )
                    {
                        ROS_WARN("[central drone collision] send flag_cen_replan.");
                        std_msgs::UInt8MultiArray group_msg;
                        groupSet2ROSMsg(group_msg);
                        cen_replan_pub_.publish(group_msg);
                    }

                    // 直接紧急制动
                    ROS_WARN("Emergency stop!");
                    changeFSMExecState(EMERGENCY_STOP, "SAFETY");

                    // /* Handle the collided case immediately */
                    // if (planFromLocalTraj()) // Make a chance
                    // {
                    //     ROS_INFO("Plan success when detect collision. %f", t / info->duration);
                    //     changeFSMExecState(EXEC_TRAJ, "SAFETY");
                    //     return;
                    // }
                    // else
                    // {
                    //     if (t - t_cur < emergency_time_) // 0.8s of emergency time
                    //     {
                    //     ROS_WARN("Emergency stop! time=%f", t - t_cur);
                    //     changeFSMExecState(EMERGENCY_STOP, "SAFETY");
                    //     }
                    //     else
                    //     {
                    //     ROS_WARN("current traj in collision, replan.");
                    //     changeFSMExecState(REPLAN_TRAJ, "SAFETY");
                    //     }
                    //     return;
                    // }
                    break;
                }
            }
            j_start = 0;
        }
    }

    // 读取第一个航点并前往
    void RHCROptFSM::readGivenWpsAndPlan()
    {
        if ( waypoint_num_ <= 0 )
        {
            ROS_ERROR("Wrong waypoint_num_ = %d", waypoint_num_);
            return;
        }
        wps_.resize(waypoint_num_);
        for (int i = 0; i < waypoint_num_; i++)
        {
            wps_[i](0) = waypoints_[i][0];
            wps_[i](1) = waypoints_[i][1];
            wps_[i](2) = waypoints_[i][2];
        }
        // 可视化要读取的航点
        for (size_t i = 0; i < (size_t)waypoint_num_; i++)
        {
            visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
            ros::Duration(0.001).sleep();
        }
        // 前往第一个航点
        wpt_id_ = 0;
        planNextWaypoint(wps_[wpt_id_]);
    }

    // 前往新给定的航点, 主要是设置全局轨迹
    bool RHCROptFSM::planNextWaypoint(const Eigen::Vector3d next_wp)
    {
        // std::cout << "planNextWaypoint: " << planner_manager_->pp_.drone_id << std::endl;
#ifdef USE_LOCAL_TARGET_GLOBAL_TRAJ_METHOD
        // 收到新目标后, 更新当前目标值
        end_pt_ = next_wp;

        have_target_ = true;
        have_new_target_ = true;

        reach_goal_ = false;

        flag_central_plan_ = true;
        flag_cen_replan_ = true;

        // 如果当前是非等待目标状态
        if ( exec_state_ != WAIT_TARGET )
        {
            // 如果当前没有执行轨迹, 那就休眠一段时间
            while ( exec_state_ != CEN_EXEC_TRAJ )
            {
                ros::spinOnce();
                ros::Duration(0.001).sleep();
            }
            // 选择重规划轨迹
            changeFSMExecState( CEN_REPLAN_TRAJ, "TRIG" );
        }

        return true;
#else
        bool success = false;
        std::vector<Eigen::Vector3d> one_pt_wps;
        one_pt_wps.push_back(next_wp);
        // 初始轨迹考虑当前状态的位置
        success = planner_manager_->planGlobalTrajWaypoints(
            odom_pos_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(),
            one_pt_wps, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() );
        

        if ( success )
        {
            // 收到新目标后, 更新当前目标值
            end_pt_ = next_wp;

            /*** display ***/
            constexpr double step_size_t = 0.1;
            int i_end = floor(planner_manager_->traj_.global_traj.duration / step_size_t);
            vector<Eigen::Vector3d> gloabl_traj(i_end);
            for (int i = 0; i < i_end; i++)
            {
                gloabl_traj[i] = planner_manager_->traj_.global_traj.traj.getPos(i * step_size_t);
            }

            have_target_ = true;
            have_new_target_ = true;

            reach_goal_ = false;

            flag_central_plan_ = true;
            flag_cen_replan_ = true;

            // 如果当前是非等待目标状态
            if ( exec_state_ != WAIT_TARGET )
            {
                // 如果当前没有执行轨迹, 那就休眠一段时间
                while ( exec_state_ != CEN_EXEC_TRAJ )
                {
                    ros::spinOnce();
                    ros::Duration(0.001).sleep();
                }
                // 选择重规划轨迹
                changeFSMExecState( CEN_REPLAN_TRAJ, "TRIG" );
            }

            // 可视化全局轨迹
            visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
        }
        else
        {
            ROS_ERROR("Unable to generate global trajectory!");
        }
        return success;
#endif
    }

    bool RHCROptFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
    {
        planner_manager_->EmergencyStop(stop_pos);

        traj_utils::PolyTraj poly_msg;
        traj_utils::MINCOTraj MINCO_msg;
        polyTraj2ROSMsg(poly_msg, MINCO_msg);
        poly_traj_pub_.publish(poly_msg);
        broadcast_ploytraj_pub_.publish(MINCO_msg);

        return true;
    }

    bool RHCROptFSM::callCBSReplan()
    {
#ifdef DEBUG_FOR_FUNCTION
        // 打印规划之前的数据内容
        int group_size = groupSet_.size();
        for( int i = 0 ; i < group_size; i++ )
        {
            std::cout << "ID: " << groupSet_[i] << std::endl;
            std::cout << cbs_start_pts_[i].transpose() << std::endl;
            std::cout << cbs_start_vels_[i].transpose() << std::endl;
            std::cout << cbs_end_pts_[i].transpose() << std::endl;
            std::cout << cbs_end_vels_[i].transpose() << std::endl;
            std::cout << "dis: " << (cbs_start_pts_[i]-cbs_end_pts_[i]).norm() << std::endl;
        }
#endif
        // 直接调用RHCRReplan的规划结果
        ros::Time time_start = ros::Time::now();
        bool plan_success = planner_manager_->CBSReplan(
            cbs_start_pts_, cbs_start_vels_, cbs_start_accs_,
            cbs_end_pts_, cbs_end_vels_, groupSet_, central_start_time_ );

        ros::Duration duration = ros::Time::now() - time_start;
        ROS_INFO( "RHCROpt Running for %lf msecs", duration.toSec()*1000 );
        
        // 发布联合优化轨迹的规划结果
        if ( plan_success )
        {
            for(int i = 0; i < (int)groupSet_.size(); i++)
            {
                poly_traj::Trajectory traj = planner_manager_->ploy_traj_opt_->jerkOpts_[i].getTraj();
                traj_utils::MINCOTraj MINCO_msg;
                centralTraj2ROSMsg(MINCO_msg, traj, groupSet_[i]);
                broadcast_ploytraj_pub_.publish(MINCO_msg);
            }
        }
#ifdef DEBUG_FOR_SUPPORT_RHCR_MINCO_DEBUG
        // 不然返回错误，不显示轨迹
        else
        {
            for(int i = 0; i < (int)groupSet_.size(); i++)
            {
                poly_traj::Trajectory traj = planner_manager_->initGenTrajsForDebug[i];
                traj_utils::MINCOTraj MINCO_msg;
                centralTraj2ROSMsg(MINCO_msg, traj, groupSet_[i]);
                broadcast_ploytraj_pub_.publish(MINCO_msg);
            }
        }
#endif
        return plan_success;
    }

    bool RHCROptFSM::planCBSLocalTraj(const int trial_times)
    {
        bool success;
        for (int i = 0; i < trial_times; i++)
        {
            success = callCBSReplan();
            if( success )
                break;
        }
        if( !success )
        {
            return false;
        }
        return true;
    }

    // 以一定频率发布集群规划所需要的信息
    void RHCROptFSM::shareLocalInfo()
    {
        if ( !flag_central_plan_ )
            return;

        // 更新当前集群列表信息, 并指定主计算机
        updateGroupSet();

        // 不管数目是否变更, swarm_traj保存所有轨迹
        if ( planner_manager_->traj_.swarm_traj.size() < groupSet_.size() )
            planner_manager_->traj_.swarm_traj.resize( groupSet_.size() );

        // 指定哪个ID作为主计算单元
        int id = planner_manager_->pp_.drone_id;
        if( id == groupSet_[0] )
            flag_main_compute_ = true;
        else
            flag_main_compute_ = false;

        LocalTrajData *info = &planner_manager_->traj_.local_traj;
        // 第一次规划时, 轨迹ID=0; 获取规划的初始值, 初次规划状态从里程计信息获取
        if (  info->traj_id == 0 )
        {
            // 从里程计中读取, 但是只能读取位置和速度, 里程计读取不了加速度
            start_pt_ = odom_pos_;
            start_vel_ = odom_vel_;
            start_acc_.setZero();
#ifdef DEBUG_FOR_FUNCTION
            std::cout << "start state" << std::endl;
            std::cout << "start_pt_: " << start_pt_.transpose() << std::endl;
            std::cout << "start_vel_: " << start_vel_.transpose() << std::endl;
#endif
        }
        // 非第一次规划, 轨迹ID != 0
        else if ( info->traj_id > 0  )
        {
            // 从轨迹中读取;
            double t_to_start = ros::Time::now().toSec() - info->start_time;
            if( t_to_start < 0 )
            {
                std::cout << "Curr ID: " << planner_manager_->pp_.drone_id << std::endl;
                ROS_ERROR("local traj error!");
            }
            start_pt_ = info->traj.getPos(t_to_start);
            start_vel_ = info->traj.getVel(t_to_start);
            start_acc_ = info->traj.getAcc(t_to_start);

// 一般不会出现此类情况            
            if( t_to_start > info->duration )
            {
                // std::cout << "Must be Adjusted" << std::endl;
                // 从里程计中读取, 但是只能读取位置和速度, 里程计读取不了加速度
                start_pt_ = odom_pos_;
                start_vel_ = odom_vel_;
                start_acc_.setZero();
#ifdef DEBUG_FOR_FUNCTION
                std::cout << "start state" << std::endl;
                std::cout << "start_pt_: " << start_pt_.transpose() << std::endl;
                std::cout << "start_vel_: " << start_vel_.transpose() << std::endl;
#endif
            }
        }
        else
        {
            std::cout << "NO POSSIBLE" << std::endl;
            return;
        }

#ifdef USE_LOCAL_TARGET

#ifdef USE_LOCAL_TARGET_GLOBAL_TRAJ_METHOD
        if ( info->traj_id == 0 )
        {
            local_target_pt_ = end_pt_;
            local_target_vel_ = Eigen::Vector3d::Zero();
        }
        else if ( info->traj_id > 0  )
        {
            double offset = 0;

#ifdef SUPPORT_RHCR_LAB2_1
            offset = inc_c >= 3? 0 : inc[inc_c];
#endif
            planner_manager_->getLocalTarget(
                planning_horizon_+offset, start_pt_, end_pt_,
                local_target_pt_, local_target_vel_,
                touch_goal_);
            
            // planner_manager_->getLocalTargetByTime(
            //     planning_horizon_, start_pt_, end_pt_,
            //     local_target_pt_, local_target_vel_,
            //     touch_goal_);
        }
#else
        planner_manager_->getLocalTarget(
            planning_horizon_, start_pt_, end_pt_,
            local_target_pt_, local_target_vel_,
            touch_goal_);
#endif

#endif

        // 发送局部消息
        traj_utils::CentralState msg;
        msg.drone_id = planner_manager_->pp_.drone_id;
        msg.start_p[0] = start_pt_(0);
        msg.start_p[1] = start_pt_(1);
        msg.start_p[2] = start_pt_(2);

        msg.start_v[0] = start_vel_(0);
        msg.start_v[1] = start_vel_(1);
        msg.start_v[2] = start_vel_(2);

        msg.start_a[0] = start_acc_(0);
        msg.start_a[1] = start_acc_(1);
        msg.start_a[2] = start_acc_(2);

#ifdef USE_LOCAL_TARGET
        msg.target_p[0] = local_target_pt_(0);
        msg.target_p[1] = local_target_pt_(1);
        msg.target_p[2] = local_target_pt_(2);

        msg.target_v[0] = local_target_vel_(0);
        msg.target_v[1] = local_target_vel_(1);
        msg.target_v[2] = local_target_vel_(2);
#else
        msg.target_p[0] = end_pt_(0);
        msg.target_p[1] = end_pt_(1);
        msg.target_p[2] = end_pt_(2);

        msg.target_v[0] = 0;
        msg.target_v[1] = 0;
        msg.target_v[2] = 0;
#endif

        msg.local_bound_min[0] = planner_manager_->grid_map_->md_.local_bound_min_(0);
        msg.local_bound_min[1] = planner_manager_->grid_map_->md_.local_bound_min_(1);
        msg.local_bound_min[2] = planner_manager_->grid_map_->md_.local_bound_min_(2);
        msg.local_bound_max[0] = planner_manager_->grid_map_->md_.local_bound_max_(0);
        msg.local_bound_max[1] = planner_manager_->grid_map_->md_.local_bound_max_(1);
        msg.local_bound_max[2] = planner_manager_->grid_map_->md_.local_bound_max_(2);

        // static bool log = true;
        // if ( log )
        // {
        //     std::cout << "local buffer size" << std::endl;
        //     std::cout << msg.local_bound_min[0] << " " << msg.local_bound_min[1] << " " << msg.local_bound_min[2] << std::endl;
        //     std::cout << msg.local_bound_max[0] << " " << msg.local_bound_max[1] << " " << msg.local_bound_max[2] << std::endl;
        //     std::cout << planner_manager_->grid_map_->md_.local_buffer_.size() << std::endl;
        //     log = false;
        // }

        
        int size = planner_manager_->grid_map_->md_.local_buffer_.size();
        msg.local_buffer.resize(size);
        for(int i = 0; i < size; i++)
            msg.local_buffer[i] = planner_manager_->grid_map_->md_.local_buffer_[i];
        
        central_state_pub_.publish(msg);

#ifdef DEBUG_FOR_DATAFLOW
        // std::cout << "I have publish local msg" << " id is " << planner_manager_->pp_.drone_id << std::endl;
#endif
    }

    // 维护存活无人机的ID列表 
    void RHCROptFSM::agentAliveCallback(const traj_utils::DecenPosConstPtr &msg)
    {
        int aliveSet_size = aliveSet_.size();
        bool flag = false;
        for( int i = 0; i < aliveSet_size; i++ )
        {
            if ( aliveSet_[i].first == msg->drone_id )
            {
                aliveSet_[i] = std::pair<int,int>(msg->drone_id,msg->reach_goal);
                flag = true;
            }
        }
        if ( !flag )
            aliveSet_.push_back( std::pair<int,int>(msg->drone_id,msg->reach_goal) );
        return;
    }

    // 收到目标点更新数据
    void RHCROptFSM::waypointCallback(const traj_utils::FlightGoalConstPtr &msg)
    {
        // 如果不是本无人机的目标信息, 或者 目标高度有问题， 可以直接return
        int target_index = msg->assignment[planner_manager_->pp_.drone_id];
        // int target_index = planner_manager_->pp_.drone_id;

        
        ROS_INFO("UAV %d, Received goal: %f, %f, %f, Average Distance: %f", planner_manager_->pp_.drone_id, msg->pos_x[target_index], msg->pos_y[target_index], msg->pos_z[target_index], msg->average_distance);
        // 设置期望飞行时间，用于协同飞行
#ifdef TIME_OPT_COORDINATION
        planner_manager_->setExpectedFlightDistance( msg->average_distance );
#endif

#ifdef DEBUG_FOR_DATAFLOW
        ROS_INFO("UAV %d, Received goal: %f, %f, %f", planner_manager_->pp_.drone_id, msg->pos_x[target_index], msg->pos_y[target_index], msg->pos_z[target_index]);
#endif
        
        Eigen::Vector3d end_wp( msg->pos_x[target_index], msg->pos_y[target_index], msg->pos_z[target_index] );

        visualization_->displayGoalPoint(end_wp, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, planner_manager_->pp_.drone_id);

        // 前往该航点
        if ( planNextWaypoint(end_wp) )
        {
            have_trigger_ = true;
        }
    }

    // 收到无人机的里程计信息更新
    void RHCROptFSM::odometryCallback( const nav_msgs::OdometryConstPtr &msg )
    {
        odom_pos_(0) = msg->pose.pose.position.x;
        odom_pos_(1) = msg->pose.pose.position.y;
        odom_pos_(2) = msg->pose.pose.position.z;

        odom_vel_(0) = msg->twist.twist.linear.x;
        odom_vel_(1) = msg->twist.twist.linear.y;
        odom_vel_(2) = msg->twist.twist.linear.z;

        have_odom_ = true;
    }

    // 收到触发信号, 发送者是waypoint_generator ROS包, 基本该triggerCallback已经弃用了
    void RHCROptFSM::triggerCallback(const geometry_msgs::PoseStampedPtr &msg )
    {
        have_trigger_ = true;
#ifdef DEBUG_FOR_FUNCTION
        cout << "Triggered!" << endl;
#endif
    }

    // 接收规划的轨迹信息
    void RHCROptFSM::RecvBroadcastMINCOTrajCallback(const traj_utils::MINCOTrajConstPtr &msg)
    {
        // 检查消息数据格式
        if ( msg->drone_id < 0 )
        {
            ROS_ERROR("drone_id < 0 is not allowed in a swarm system!");
            return;
        }
        if ( msg->order != 5 )
        {
            ROS_ERROR("Only support trajectory order equals 5 now!");
            return;
        }
        if ( msg->duration.size() != (msg->inner_x.size() + 1) )
        {
            ROS_ERROR("WRONG trajectory parameters.");
            return;
        }

        // 检查时间同步, 0.25秒之内才能用
        ros::Time t_now = ros::Time::now();
        if ( abs((t_now - msg->start_time).toSec()) > 0.25 )
        {

            if (abs((t_now - msg->start_time).toSec()) < 10.0) // 10 seconds offset, more likely to be caused by unsynced system time.
            {
                ROS_WARN("Time stamp diff: Local - Remote Agent %d = %fs", msg->drone_id, (t_now - msg->start_time).toSec());
            }
            else
            {
                ROS_ERROR("Time stamp diff: Local - Remote Agent %d = %fs, swarm time seems not synchronized, abandon!", msg->drone_id, (t_now - msg->start_time).toSec());
                return;
            }
        }
        else
        {
            // Perfect
        }

        const size_t recv_id = (size_t)msg->drone_id;

        /* Fill up the buffer */
        if ( planner_manager_->traj_.swarm_traj.size() <= recv_id )
        {
            ROS_WARN("Happened!!!, Traj Size <= Recv_id ");
            for (size_t i = planner_manager_->traj_.swarm_traj.size(); i <= recv_id; i++)
            {
                LocalTrajData blank;
                blank.drone_id = -1;
                planner_manager_->traj_.swarm_traj.push_back(blank);
            }
        }

        // 保存到群轨迹数据结构中
        planner_manager_->traj_.swarm_traj[recv_id].drone_id = recv_id;
        planner_manager_->traj_.swarm_traj[recv_id].traj_id = msg->traj_id;
        planner_manager_->traj_.swarm_traj[recv_id].start_time = msg->start_time.toSec();
        // 从数据中恢复为轨迹
        int piece_nums = msg->duration.size();
        Eigen::Matrix<double, 3, 3> headState, tailState;
        headState << msg->start_p[0], msg->start_v[0], msg->start_a[0],
            msg->start_p[1], msg->start_v[1], msg->start_a[1],
            msg->start_p[2], msg->start_v[2], msg->start_a[2];
        tailState << msg->end_p[0], msg->end_v[0], msg->end_a[0],
            msg->end_p[1], msg->end_v[1], msg->end_a[1],
            msg->end_p[2], msg->end_v[2], msg->end_a[2];
        Eigen::MatrixXd innerPts(3, piece_nums - 1);
        Eigen::VectorXd durations(piece_nums);
        for (int i = 0; i < piece_nums - 1; i++)
            innerPts.col(i) << msg->inner_x[i], msg->inner_y[i], msg->inner_z[i];
        for (int i = 0; i < piece_nums; i++)
            durations(i) = msg->duration[i];
        poly_traj::MinJerkOpt MJO;
        MJO.reset(headState, tailState, piece_nums);
        MJO.generate(innerPts, durations);

        poly_traj::Trajectory trajectory = MJO.getTraj();
        planner_manager_->traj_.swarm_traj[recv_id].traj = trajectory;

        planner_manager_->traj_.swarm_traj[recv_id].duration = trajectory.getTotalDuration();
        planner_manager_->traj_.swarm_traj[recv_id].start_pos = trajectory.getPos(0.0);

        // send trajectory to trajServer
        if( msg->is_central_traj && (int)recv_id == planner_manager_->pp_.drone_id )
        {
#ifdef USE_LOCAL_TARGET_GLOBAL_TRAJ_METHOD
            // 首次规划的轨迹, 设置为全局轨迹吧
            LocalTrajData *info = &planner_manager_->traj_.local_traj;
            if ( info->traj_id == 0 )
            {
                // std::cout << "trigger set global traj" << std::endl;
                // auto time_now = ros::Time::now();
                planner_manager_->traj_.setGlobalTraj(MJO.getTraj(),  msg->start_time.toSec() );
            }
#endif
            // 收到的轨迹设置为局部轨迹
            planner_manager_->setLocalTrajFromOpt(MJO, false, msg->start_time.toSec());

            traj_utils::PolyTraj poly_msg;
            poly_msg.drone_id = recv_id;
            // poly_msg.traj_id = msg->traj_id;
            poly_msg.start_time = ros::Time(msg->start_time);
            poly_msg.order = 5; // todo, only support order = 5 now.

            Eigen::VectorXd durs = trajectory.getDurations();
            int piece_num = trajectory.getPieceNum();
            poly_msg.duration.resize(piece_num);
            poly_msg.coef_x.resize(6 * piece_num);
            poly_msg.coef_y.resize(6 * piece_num);
            poly_msg.coef_z.resize(6 * piece_num);

            for (int i = 0; i < piece_num; ++i)
            {
                poly_msg.duration[i] = durs(i);

                poly_traj::CoefficientMat cMat = trajectory.getPiece(i).getCoeffMat();
                int i6 = i * 6;
                for (int j = 0; j < 6; j++)
                {
                    poly_msg.coef_x[i6 + j] = cMat(0, j);
                    poly_msg.coef_y[i6 + j] = cMat(1, j);
                    poly_msg.coef_z[i6 + j] = cMat(2, j);
                }
            }
            
            flag_cen_replan_ = false;
            have_recv_central_traj_ = true;
            changeFSMExecState( CEN_EXEC_TRAJ, "CENTRAL_NO_CORE" );
#ifdef DEBUG_FOR_DATAFLOW
            ROS_WARN("------have recv central traj to exec------");
#endif
            poly_traj_pub_.publish(poly_msg);
            // ros::Duration(0.001).sleep();

#ifdef SUPPORT_RHCR_LAB2_1
            inc_c++;
            // std::cout << "drone id: " << planner_manager_->pp_.drone_id << " inc_c: " << inc_c << std::endl;
#endif
        }
    }

    // 处理收到的集群规划所需的消息, 消息来源于shareLocalInfo
    void RHCROptFSM::RecvBroadcastCentralStateCallback(const traj_utils::CentralStateConstPtr &msg)
    {
        if( groupSet_.empty() )
            return;

        if( planner_manager_->pp_.drone_id != groupSet_[0] )
            return;
        
        // 如果flag_central_plan_=1， flag_cen_replan_=1， 那么进入后续代码；
        // 如果flag_central_plan_=1， flag_cen_replan_=0， 那么不进入后续代码；
        // 如果flag_central_plan_=0， flag_cen_replan_=1， 那么不进入后续代码；
        // 如果flag_central_plan_=0， flag_cen_replan_=0， 那么不进入后续代码；
        if ( !(flag_central_plan_ && flag_cen_replan_) )
            return;
    
        int recv_id = msg->drone_id;

        // drone not in the same group, but in the same time
        if( std::find(groupSet_.begin(), groupSet_.end(), recv_id) == groupSet_.end() )
            return;

        // std::cout << "I have recv: " << recv_id << " msg " << "local_buffer.size(): " << msg->local_buffer.size()  << std::endl;

        // avoid to receive empty map; if access empty RAM -> Game Over! ^^
        if( (msg->local_buffer.size() == 0) && (recv_id != groupSet_[0]) )
            return;

        // std::cout << "I have recv: " << recv_id << " msg " << "groupSetSize: " << groupSet_.size()  << std::endl;

        if( recSet_.size() != groupSet_.size() )
        {
            cbs_start_pts_.resize(groupSet_.size());
            cbs_start_vels_.resize(groupSet_.size());
            cbs_start_accs_.resize(groupSet_.size());
            cbs_end_pts_.resize(groupSet_.size());
            cbs_end_vels_.resize(groupSet_.size());
            recSet_.resize(groupSet_.size(),-999);    // 这里用-1, 是为了防止正好和某个无人机ID一致.
        }

        // 根据groupSet_相同位置插入具体的数据值
        std::vector<int>::iterator it = std::find(groupSet_.begin(), groupSet_.end(), recv_id);
        int i = std::distance(groupSet_.begin(), it); // 计算两个迭代器的距离, 确定其下标索引
        recSet_[i] = recv_id;

        cbs_start_pts_[i](0) = msg->start_p[0];
        cbs_start_pts_[i](1) = msg->start_p[1];
        cbs_start_pts_[i](2) = msg->start_p[2];

        cbs_start_vels_[i](0) = msg->start_v[0];
        cbs_start_vels_[i](1) = msg->start_v[1];
        cbs_start_vels_[i](2) = msg->start_v[2];

        cbs_start_accs_[i](0) = msg->start_a[0];
        cbs_start_accs_[i](1) = msg->start_a[1];
        cbs_start_accs_[i](2) = msg->start_a[2];
        
        cbs_end_pts_[i](0) = msg->target_p[0];
        cbs_end_pts_[i](1) = msg->target_p[1];
        cbs_end_pts_[i](2) = msg->target_p[2];

        cbs_end_vels_[i](0) = msg->target_v[0];
        cbs_end_vels_[i](1) = msg->target_v[1];
        cbs_end_vels_[i](2) = msg->target_v[2];

        if( recv_id != planner_manager_->pp_.drone_id )
        {
            Eigen::Vector3i local_min, local_max;
            local_min(0) = msg->local_bound_min[0];
            local_min(1) = msg->local_bound_min[1];
            local_min(2) = msg->local_bound_min[2];

            local_max(0) = msg->local_bound_max[0];
            local_max(1) = msg->local_bound_max[1];
            local_max(2) = msg->local_bound_max[2];

            planner_manager_->grid_map_->mp_.local_map_voxel_num_ = local_max - local_min + Eigen::Vector3i::Ones();

            int local_idx;
            for (int x = local_min(0); x <= local_max(0); ++x)
                for (int y = local_min(1); y <= local_max(1); ++y)
                    for (int z = local_min(2); z <= local_max(2); ++z)
                    {
                        local_idx = planner_manager_->grid_map_->toLocAddress(x - local_min(0), y - local_min(1), z - local_min(2));

                        if( (msg->local_buffer[local_idx / 8] & (1 << (local_idx % 8))) == (1 << (local_idx % 8)) )
                            planner_manager_->grid_map_->md_.occupancy_buffer_inflate_[planner_manager_->grid_map_->toAddress(x, y, z)] = 1;
                    }
        }

        // 通过足够的刷新,使得接收的消息是最新的
        static int recv_count = 0;
        if ( groupSet_ == recSet_ && recv_count <= 5 )
        {
            recSet_.clear();
            recv_count += 1;
        }

        // 接收到的无人机ID 和 原先的一致;
        if( groupSet_ == recSet_ )
        {
            recSet_.clear();
            recv_count = 0;
            flag_cen_replan_ = false;
            have_rec_local_map_ = true;
#ifdef DEBUG_FOR_DATAFLOW
            ROS_WARN("------have_rec_local_map_------");
#endif
            changeFSMExecState( CEN_REPLAN_TRAJ, "CENGROUP_CORE" ); // core drone
            // std::cout << "START TO CEN PLAN" << std::endl;

            central_start_time_ = ros::Time::now();
        }
    }

    // 发布重规划指令
    void RHCROptFSM::RecvBroadcastCenReplanCallback(const std_msgs::UInt8MultiArrayConstPtr &msg)
    {
        // std::cout << "RecvBroadcastCenReplanCallback" << std::endl;
        std::vector<int> replanSet;
        replanSet.resize(msg->data.size());
        for(int i = 0; i < (int)msg->data.size(); i++)
            replanSet[i] = msg->data[i];
        if( replanSet == groupSet_ )
        {
            flag_cen_replan_ = true;
#ifdef DEBUG_FOR_DATAFLOW
            ROS_WARN("------flag_cen_replan_------");
#endif
        }
        else
        {
            ROS_WARN("CEN REPLAN ERROR: recv_groupset is not equal to local_groupset");
            groupSet_.resize(replanSet.size() );
            for(int i = 0; i < (int)replanSet.size(); i++)
                groupSet_[i] = replanSet[i];
        }
    }

    // 无任何修改
    void RHCROptFSM::polyTraj2ROSMsg(traj_utils::PolyTraj &poly_msg, traj_utils::MINCOTraj &MINCO_msg)
    {
        auto data = &planner_manager_->traj_.local_traj;                                                  // 获取发布轨迹数据
        Eigen::VectorXd durs = data->traj.getDurations();                                                 // 获取轨迹总时间
        int piece_num = data->traj.getPieceNum();                                                         // 获取轨迹段数
        // 将轨迹数据转换为poly_msg消息
        poly_msg.drone_id = planner_manager_->pp_.drone_id;
        poly_msg.traj_id = data->traj_id;
        poly_msg.start_time = ros::Time(data->start_time);
        poly_msg.order = 5; // todo, only support order = 5 now.
        poly_msg.duration.resize(piece_num);
        poly_msg.coef_x.resize(6 * piece_num);
        poly_msg.coef_y.resize(6 * piece_num);
        poly_msg.coef_z.resize(6 * piece_num);
        for (int i = 0; i < piece_num; ++i)
        {
            poly_msg.duration[i] = durs(i);

            poly_traj::CoefficientMat cMat = data->traj.getPiece(i).getCoeffMat();
            int i6 = i * 6;
            for (int j = 0; j < 6; j++)
            {
                poly_msg.coef_x[i6 + j] = cMat(0, j);
                poly_msg.coef_y[i6 + j] = cMat(1, j);
                poly_msg.coef_z[i6 + j] = cMat(2, j);
            }
        }
        // 将轨迹数据转换为MINCO轨迹消息
        MINCO_msg.is_central_traj = false;
        MINCO_msg.drone_id = planner_manager_->pp_.drone_id;
        MINCO_msg.traj_id = data->traj_id;
        MINCO_msg.start_time = ros::Time(data->start_time);
        MINCO_msg.order = 5; // todo, only support order = 5 now.
        MINCO_msg.duration.resize(piece_num);
        Eigen::Vector3d vec;
        vec = data->traj.getPos(0);
        MINCO_msg.start_p[0] = vec(0), MINCO_msg.start_p[1] = vec(1), MINCO_msg.start_p[2] = vec(2);
        vec = data->traj.getVel(0);
        MINCO_msg.start_v[0] = vec(0), MINCO_msg.start_v[1] = vec(1), MINCO_msg.start_v[2] = vec(2);
        vec = data->traj.getAcc(0);
        MINCO_msg.start_a[0] = vec(0), MINCO_msg.start_a[1] = vec(1), MINCO_msg.start_a[2] = vec(2);
        vec = data->traj.getPos(data->duration);
        MINCO_msg.end_p[0] = vec(0), MINCO_msg.end_p[1] = vec(1), MINCO_msg.end_p[2] = vec(2);
        vec = data->traj.getVel(data->duration);
        MINCO_msg.end_v[0] = vec(0), MINCO_msg.end_v[1] = vec(1), MINCO_msg.end_v[2] = vec(2);
        vec = data->traj.getAcc(data->duration);
        MINCO_msg.end_a[0] = vec(0), MINCO_msg.end_a[1] = vec(1), MINCO_msg.end_a[2] = vec(2);
        MINCO_msg.inner_x.resize(piece_num - 1);
        MINCO_msg.inner_y.resize(piece_num - 1);
        MINCO_msg.inner_z.resize(piece_num - 1);
        Eigen::MatrixXd pos = data->traj.getPositions();
        for (int i = 0; i < piece_num - 1; i++)
        {
            MINCO_msg.inner_x[i] = pos(0, i + 1);
            MINCO_msg.inner_y[i] = pos(1, i + 1);
            MINCO_msg.inner_z[i] = pos(2, i + 1);
        }
        for ( int i = 0; i < piece_num; i++ )
            MINCO_msg.duration[i] = durs[i];
    }

    // 无任何修改
    void RHCROptFSM::centralTraj2ROSMsg( traj_utils::MINCOTraj &MINCO_msg, poly_traj::Trajectory &traj, int drone_id )
    {
        Eigen::VectorXd durs = traj.getDurations();
        int piece_num = traj.getPieceNum();
        // 将集中式规划的轨迹转换为MINCO消息
        MINCO_msg.is_central_traj = true;
        MINCO_msg.drone_id = drone_id;
        // MINCO_msg.traj_id = traj_id;
        MINCO_msg.start_time = central_start_time_;
        MINCO_msg.order = 5; // todo, only support order = 5 now.
        MINCO_msg.duration.resize(piece_num);
        Eigen::Vector3d vec;
        vec = traj.getPos(0); 
        MINCO_msg.start_p[0] = vec(0), MINCO_msg.start_p[1] = vec(1), MINCO_msg.start_p[2] = vec(2);
        vec = traj.getVel(0);
        MINCO_msg.start_v[0] = vec(0), MINCO_msg.start_v[1] = vec(1), MINCO_msg.start_v[2] = vec(2);
        vec = traj.getAcc(0);
        MINCO_msg.start_a[0] = vec(0), MINCO_msg.start_a[1] = vec(1), MINCO_msg.start_a[2] = vec(2);
        vec = traj.getPos(traj.getTotalDuration());
        MINCO_msg.end_p[0] = vec(0), MINCO_msg.end_p[1] = vec(1), MINCO_msg.end_p[2] = vec(2);
        vec = traj.getVel(traj.getTotalDuration());
        MINCO_msg.end_v[0] = vec(0), MINCO_msg.end_v[1] = vec(1), MINCO_msg.end_v[2] = vec(2);
        vec = traj.getAcc(traj.getTotalDuration());
        MINCO_msg.end_a[0] = vec(0), MINCO_msg.end_a[1] = vec(1), MINCO_msg.end_a[2] = vec(2);
        MINCO_msg.inner_x.resize(piece_num - 1);
        MINCO_msg.inner_y.resize(piece_num - 1);
        MINCO_msg.inner_z.resize(piece_num - 1);
        Eigen::MatrixXd pos = traj.getPositions();
        for (int i = 0; i < piece_num - 1; i++)
        {
            MINCO_msg.inner_x[i] = pos(0, i + 1);
            MINCO_msg.inner_y[i] = pos(1, i + 1);
            MINCO_msg.inner_z[i] = pos(2, i + 1);
        }
        for (int i = 0; i < piece_num; i++)
            MINCO_msg.duration[i] = durs[i];
    }

    // 发布集中式规划的无人机集群ID的类型转换
    void RHCROptFSM::groupSet2ROSMsg(std_msgs::UInt8MultiArray &group_msg)
    {
        updateGroupSet();
        group_msg.data.resize(groupSet_.size());
        for(int i = 0; i < (int)groupSet_.size(); i++)
            group_msg.data[i] = groupSet_[i];
    }

    // 把存活的无人机, 且没有到达目的地的, 放入一个组
    void RHCROptFSM::updateGroupSet()
    {
        int aliveSet_size = aliveSet_.size();
        groupSet_.clear();
        for( int i = 0; i < aliveSet_size; i++ )
        {
            if ( aliveSet_[i].second == 0 )
                groupSet_.push_back( aliveSet_[i].first );
        }
        std::sort( groupSet_.begin(), groupSet_.end() );
    }
}
