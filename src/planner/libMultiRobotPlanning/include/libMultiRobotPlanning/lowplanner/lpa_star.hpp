#pragma once

#ifdef USE_FIBONACCI_HEAP
#include <boost/heap/fibonacci_heap.hpp>
#endif

#include <boost/heap/d_ary_heap.hpp>
#include <unordered_map>
#include <unordered_set>

#include "libMultiRobotPlanning/common/neighbor.hpp"
#include "libMultiRobotPlanning/common/planresult.hpp"
#include "libMultiRobotPlanning/env/environment.hpp"

#define LPA_ACCOMPLISH_METHOD 2
#define LPA_ITERATION_NUM 10000

// #define NEW_TIE_BREAKING

namespace libMultiRobotPlanning
{
    template <typename State, typename Action, typename Cost, typename Environment,
              typename StateHasher = std::hash<State>>
    class LPAStar
    {
    public:
        LPAStar(std::shared_ptr<Environment> environment, bool debug=false) : m_env(environment), debug(debug)
        {
        }

        void setLPAStarEnvironment(size_t agentIdx, const Constraints &constraints)
        {
            // m_env->setLowLevelEnvironment(agentIdx,constraints);
            // std::cout << "setLPAStarEnvironment m_lastGoalConstraint: " << m_env->getLastGoalCon() << std::endl;
        }

        void initialize()
        {
            // 构造开始结点
            node_id = 0;
            startNode_ptr = stateToHeap[m_startstate];
            if (!startNode_ptr)
            {
                // 如果不存在该结点
#ifndef NEW_TIE_BREAKING
                startNode_ptr = std::make_shared<Node>(m_startstate, std::numeric_limits<Cost>::infinity(),
                                                       m_env->admissibleLPAHeuristic(m_startstate), 0, m_env->computeBias(m_startstate));
#else
                startNode_ptr = std::make_shared<Node>(m_startstate, std::numeric_limits<Cost>::infinity(),
                                                       m_env->admissibleLPAHeuristic(m_startstate), 0, m_env->computeBias(m_startstate)+m_env->computeBias2(m_startstate));
#endif
                startNode_ptr->node_id = node_id;

                startNode_ptr->handle = openSet.push(startNode_ptr);
                startNode_ptr->iterationopened = true;
                startNode_ptr->iterationclosed = false;
                stateToHeap[m_startstate] = startNode_ptr;
                // std::cout << "StartNode is Created" << std::endl;
            }

            // 构造目标结点
            goalNode_ptr = std::make_shared<Node>(m_goalstate, std::numeric_limits<Cost>::infinity(),
                                                  0, std::numeric_limits<Cost>::infinity(), 0);
            goalNode_ptr->node_id = -1;
        }

        bool search(const State &startState, const State &goalState, PlanResult<State, Action, Cost> &solution)
        {
            m_startstate = startState;
            m_goalstate = goalState;

            openSet.clear();
            stateToHeap.clear();

            // 初始化开始状态和目标状态
            initialize();

            // std::cout << "startstate: " << (*startNode_ptr) << std::endl;
            // std::cout << "goalstate: " << (*goalNode_ptr) << std::endl;

            bool t_res = computeShortestPath();
            if ( t_res == false )
                return false;

            // 如果没有搜索到路径, 那么目标g值是无穷大
            if (goalNode_ptr->gScore == std::numeric_limits<Cost>::infinity())
            {
                return false;
            }

            // 搜索到路径, 恢复结果
            std::shared_ptr<Node> currNodePtr = goalNode_ptr;
            bool res = reconstructPath(currNodePtr, solution);

            // std::cout << "Iteration result: " << iteration << std::endl;

            if (res)
            {
                // std::cout << solution;
            }
            else
            {
                std::cout << "LPAStar reconstructPath fail" << std::endl;
            }

            // 深度复制
#if (LPA_ACCOMPLISH_METHOD == 1)
            deepCopyRelatedVariable(openSet, stateToHeap, last_openSet, last_stateToHeap);
            last_node_id = node_id;
#elif (LPA_ACCOMPLISH_METHOD == 2)
            last_OpenSet_size = openSet.size();
#endif
            m_goalstate_first = goalNode_ptr->state;
            return res;
        }

        bool searchAgain(const State &startState, const State &goalState, Constraints &cons, PlanResult<State, Action, Cost> &solution)
        {
            // std::cout << "node_id: " << node_id << std::endl;

            bool t_res = startHandleConstraints(cons);
            if ( t_res == false )
                return false;

            // 纠正目标结点
            auto trueGoalNode_ptr = stateToHeap[m_goalstate_first];
            goalNode_ptr = trueGoalNode_ptr;

            // if ( debug == true )
            //     printOpenSet(openSet);

            // 搜索到路径, 恢复结果
            t_res = computeShortestPath();
            if ( t_res == false )
                return false;

            // 如果没有搜索到路径, 那么目标g值是无穷大
            if (goalNode_ptr->gScore == std::numeric_limits<Cost>::infinity())
            {
                return false;
            }
            std::shared_ptr<Node> currNodePtr = goalNode_ptr;

            // if ( debug == true )
            //     std::cout << "currNodePtr state: " << currNodePtr->state << std::endl;

            bool res = reconstructPath(currNodePtr, solution);
            // std::cout << "Iteration result: " << iteration << std::endl;
            if (res)
            {
                // std::cout << solution;
            }
            else
            {
                std::cout << "LPAStar reconstructPath fail" << std::endl;
            }

#if (LPA_ACCOMPLISH_METHOD == 1)
            node_id = last_node_id;
            deepCopyRelatedVariable(last_openSet, last_stateToHeap, openSet, stateToHeap);
#elif (LPA_ACCOMPLISH_METHOD == 2)
            // 如果目标已经发生偏差了，没有必要恢复约束
            // 找到过去的目标结点
            trueGoalNode_ptr = stateToHeap[m_goalstate_first];
            if ( goalNode_ptr->state == trueGoalNode_ptr->state )
            {
                // std::cout << "Recover data struct simple" << std::endl;
                endHandleConstraints();
                m_env->setLastGoalCon(-1);
                goalNode_ptr = trueGoalNode_ptr;
                computeShortestPath();
            }
            else
            {
                // std::cout << "Recover data struct complex" << std::endl;
                openSet.clear();
                stateToHeap.clear();
                nodes.clear();
                // 初始化开始状态和目标状态
                initialize();
                // 重新保存搜索结果
                computeShortestPath();
                m_goalstate_first = goalNode_ptr->state;
            }
            // if (last_OpenSet_size != openSet.size())
            // {
            //     // if ( debug == true )
            //         std::cout << "last_OpenSet_size != openSet.size() " << std::endl;
            //     openSet.clear();
            //     stateToHeap.clear();
            //     nodes.clear();
            //     // 初始化开始状态和目标状态
            //     initialize();
            //     // 重新保存搜索结果
            //     computeShortestPath();
            //     m_goalstate_first = goalNode_ptr->state;
            // }
#endif
            return res;
        }

        bool computeShortestPath()
        {
            // OpenSet不为空
            // 当前结点优先级比目标结点高 或者 目标结点出现了不连续情况
            iteration = 0;

            // if ( debug == true )
            //     std::cout << "computeShortestPath is running" << std::endl;

            while (
                !openSet.empty() && (compareKey(openSet.top()->key, goalNode_ptr->key) ||
                                     goalNode_ptr->gScore != goalNode_ptr->rhsScore))
            {
                iteration++;

                // 取出当前最优结点
                std::shared_ptr<Node> currNode_ptr = openSet.top();
                openSet.pop();
                currNode_ptr->iterationclosed = true;

                // 处理局部过一致, 即有障碍物消失
                if (currNode_ptr->gScore > currNode_ptr->rhsScore)
                {
                    currNode_ptr->gScore = currNode_ptr->rhsScore;
                    currNode_ptr->updateKey();
                }
                // 处理局部欠一致, 即有障碍物出现
                else
                {
                    currNode_ptr->gScore = std::numeric_limits<Cost>::infinity();
                    currNode_ptr->updateKey();
                    updateVertex(currNode_ptr);
                }

                // 无论过一致还是欠一致, 都需要重新更新周围的结点信息
                // 如果当前结点已经生成了孩子结点, 就不必了
                // 第一步: 生成周围的结点
                // 第二步: 调用updateVertex ()
                bool explored = !currNode_ptr->succ_state.empty();
                if (!explored)
                {
                    // if ( debug == true )
                    //     std::cout << "CurrNode has no child" << std::endl;

                    // 当前结点由孩子结点的情况
                    std::vector<Neighbor<State, Action, Cost>> neighbors;
#ifdef DEBUG_LPA
                    m_env->getNeighbors(currNode_ptr->state, neighbors);
#else
                    m_env->getLPANeighbors(currNode_ptr->state, neighbors);
#endif
                    int neighbors_num = neighbors.size();
                    currNode_ptr->succ_state.resize(neighbors_num);
                    currNode_ptr->succ_action_id.resize(neighbors_num);
                    currNode_ptr->succ_action_cost.resize(neighbors_num);

                    for (int i = 0; i < neighbors_num; i++)
                    {
                        // 构造孩子结点
                        std::shared_ptr<Node> &childNode_ptr = stateToHeap[neighbors[i].state];
                        if (!childNode_ptr)
                        {
#ifndef NEW_TIE_BREAKING
                            childNode_ptr = std::make_shared<Node>(neighbors[i].state, std::numeric_limits<Cost>::infinity(),
                                                                   m_env->admissibleLPAHeuristic(neighbors[i].state), std::numeric_limits<Cost>::infinity(),
                                                                   m_env->computeBias(neighbors[i].state));
#else
                            childNode_ptr = std::make_shared<Node>(neighbors[i].state, std::numeric_limits<Cost>::infinity(),
                                                                   m_env->admissibleLPAHeuristic(neighbors[i].state), std::numeric_limits<Cost>::infinity(),
                                                                   m_env->computeBias(neighbors[i].state)+m_env->computeBias2(neighbors[i].state));
#endif
                            childNode_ptr->node_id = (node_id++);
                        }
                        else
                        {
                        }

                        Cost tentative_cost = neighbors[i].cost;

                        // 这个代价可能正好被约束约束了
                        if ( handle_barrier_cons )
                        {
                            for ( auto &node : nodes )
                            {
                                if ( node.first == neighbors[i].state )
                                {
                                    tentative_cost = std::numeric_limits<Cost>::infinity();
                                    break;
                                }
                            }
                        }
                        
                        currNode_ptr->succ_state[i] = neighbors[i].state;
                        currNode_ptr->succ_action_id[i] = neighbors[i].action;
                        currNode_ptr->succ_action_cost[i] = tentative_cost;


                        // 如果当前孩子结点已经将当前结点作为父亲结点，那么啥也不做；
                        // 如果当前孩子结点还没有将当前孩子结点作为父亲结点，那么将当前结点添加到父亲队列重。
                        int id = -1;
                        for (int j = 0; j < childNode_ptr->pred_state.size(); j++)
                        {
                            if (childNode_ptr->pred_state[j] == currNode_ptr->state)
                            {
                                id = j;
                                break;
                            }
                        }
                        if (id == -1)
                        {
                            childNode_ptr->pred_state.push_back(currNode_ptr->state);
                            childNode_ptr->pred_action_id.push_back(neighbors[i].action);
                            childNode_ptr->pred_action_cost.push_back(tentative_cost);
                        }

                        // 更新孩子结点代价值
                        updateVertex(childNode_ptr);
                    }
                }
                else
                {
                    // if ( debug == true )
                    //     std::cout << "CurrNode has child" << std::endl;
                    int succ_states_num = currNode_ptr->succ_state.size();
                    for (int i = 0; i < succ_states_num; i++)
                    {
                        std::shared_ptr<Node> &childNode_ptr = stateToHeap[currNode_ptr->succ_state[i]];
                        if (!childNode_ptr)
                        {
                            std::cout << "computeShortestPath: Big Error" << std::endl;
                        }
                        updateVertex(childNode_ptr);
                    }
                }

                if (m_env->isSolution(currNode_ptr->state))
                {
                    goalNode_ptr = currNode_ptr;
#ifdef DEBUG_LPA
                    break;
#endif
                }

                if ( iteration >= LPA_ITERATION_NUM )
                {
                    return false;
                }
            }
            return true;
        }

        int getIterationNum()
        {
            return iteration;
        }

    private:
        template <typename node>
        struct compare_node
        {
            bool operator()(const std::shared_ptr<node> &n1, const std::shared_ptr<node> &n2) const
            {
                if (fabs(n1->key0 - n2->key0) < COMPARE_EPSION)
                {
                    if (fabs(n1->key2 - n2->key2) < COMPARE_EPSION)
                    {
                        if (n1->node_id == n2->node_id)
                        {
                            std::cout << "LPA compare_node: BIG ERROR" << std::endl;
                        }
                        return n1->node_id > n2->node_id;
                    }
                    return n1->key2 > n2->key2;
                    // return n1->key2 < n2->key2;
                }
                return n1->key0 > n2->key0;
            }
        };
        struct Node
        {
            // 状态和四个值
            State state;
            Cost gScore = std::numeric_limits<double>::infinity();
            Cost hScore = std::numeric_limits<double>::infinity();
            Cost rhsScore = std::numeric_limits<double>::infinity();
            Cost bias = std::numeric_limits<double>::infinity();

            int node_id = 0;

            std::vector<State> pred_state;
            std::vector<Action> pred_action_id;
            std::vector<Cost> pred_action_cost;

            std::vector<State> succ_state;
            std::vector<Action> succ_action_id;
            std::vector<Cost> succ_action_cost;

            // 结点比较值
            std::pair<Cost, Cost> key;
            Cost key0;
            Cost key1;
            Cost key2;

            bool iterationopened = false;
            bool iterationclosed = false;

#ifdef USE_FIBONACCI_HEAP
            typename boost::heap::fibonacci_heap<std::shared_ptr<Node>>::handle_type handle;
#else
            // 定义Node结点句柄
            typename boost::heap::d_ary_heap<std::shared_ptr<Node>, boost::heap::arity<2>, boost::heap::mutable_<true>, boost::heap::compare<compare_node<Node>>>::handle_type handle;
#endif
            // 构造函数
            Node(const State &state, Cost gScore, Cost hScore, Cost rhsScore, Cost bias) : state(state), gScore(gScore), hScore(hScore), rhsScore(rhsScore), bias(bias)
            {
                key1 = std::min(gScore, rhsScore) + hScore; // + bias;
                key2 = std::min(gScore, rhsScore);
                key0 = key1 + bias;
                key = std::make_pair(key1, key2);
            }

            // 复制构造函数
            Node(const Node &other) : state(other.state)
            {
                gScore = other.gScore;
                hScore = other.hScore;
                rhsScore = other.rhsScore;
                bias = other.bias;

                node_id = other.node_id;

                for (auto state : other.pred_state)
                    pred_state.push_back(state);

                for (auto action_id : other.pred_action_id)
                    pred_action_id.push_back(action_id);

                for (auto action_cost : other.pred_action_cost)
                    pred_action_cost.push_back(action_cost);

                for (auto state : other.succ_state)
                    succ_state.push_back(state);

                for (auto action_id : other.succ_action_id)
                    succ_action_id.push_back(action_id);

                for (auto action_cost : other.succ_action_cost)
                    succ_action_cost.push_back(action_cost);

                key0 = other.key0;
                key1 = other.key1;
                key2 = other.key2;
                key = std::make_pair(key1, key2);

                iterationopened = other.iterationopened;
                iterationclosed = other.iterationclosed;
            }

            void updateKey()
            {
                key1 = std::min(gScore, rhsScore) + hScore; // + bias;
                key2 = std::min(gScore, rhsScore);
                key0 = key1 + bias;
                key = std::make_pair(key1, key2);
            }

            // 输出状态
            friend std::ostream &operator<<(std::ostream &os, const Node &node)
            {
                std::cout << std::fixed << std::setprecision(6);
                os << "node_id: " << node.node_id << " state: " << node.state << " key0: " << node.key0 << " key1: " << node.key1 << " key2: " << node.key2 << " gScore: " << node.gScore << " hScore: " << node.hScore << " rhsScore: " << node.rhsScore;
                os << " iterationopened: " << node.iterationopened << " iterationclosed: " << node.iterationclosed;
                return os;
            }
        };

    private:
        void updateVertex(std::shared_ptr<Node> &currNode_ptr)
        {
            // 如果当前结点不是开始结点, 因为开始结点没有前继结点
            if (currNode_ptr->state != m_startstate)
            {
                // 记录最小的rhs值
                Cost min_rhs = std::numeric_limits<Cost>::infinity();

                // 获取当前结点的前继结点
                for (int i = 0; i < currNode_ptr->pred_state.size(); i++)
                {
                    // 找到前继结点的状态;
                    State pred_state = currNode_ptr->pred_state[i];
                    // 找到前继结点的指针;
                    auto predNode_ptr = stateToHeap[pred_state];

                    Cost tentative_rhs = predNode_ptr->gScore + currNode_ptr->pred_action_cost[i];
                    if (tentative_rhs < min_rhs)
                        min_rhs = tentative_rhs;
                }
                currNode_ptr->rhsScore = min_rhs;
                currNode_ptr->updateKey();
            }

            // 如果在openSet中找到了该结点, 则移除
            if (currNode_ptr->iterationopened && !currNode_ptr->iterationclosed)
            {
                // std::cout << "currNode_ptr: " << *currNode_ptr << std::endl;
                openSet.erase(currNode_ptr->handle);
                currNode_ptr->iterationclosed = true;
            }

            if (currNode_ptr->gScore != currNode_ptr->rhsScore)
            {
                currNode_ptr->updateKey();
                currNode_ptr->handle = openSet.push(currNode_ptr);
                currNode_ptr->iterationopened = true;
                currNode_ptr->iterationclosed = false;
            }
        }

        bool reconstructPath(std::shared_ptr<Node> &currNode_ptr, PlanResult<State, Action, Cost> &solution)
        {
            solution.states.clear();
            solution.actions.clear();
            solution.cost = currNode_ptr->gScore;
            solution.fmin = currNode_ptr->rhsScore;

            bool find_path = false;

            // 回溯轨迹
            while (!currNode_ptr->pred_state.empty())
            {
                // 存储当前状态
                solution.states.emplace_back(currNode_ptr->state, currNode_ptr->gScore);

                // 遍历其前继结点
                int min_id = -1;
                Cost min_rhs = std::numeric_limits<Cost>::infinity();
                Cost min_g = std::numeric_limits<Cost>::infinity();
                // Cost min_key0 = std::numeric_limits<Cost>::infinity();
                for (int i = 0; i < currNode_ptr->pred_state.size(); i++)
                {
                    State pred_state = currNode_ptr->pred_state[i];
                    // 找到前继结点的指针;
                    auto predNode_ptr = stateToHeap[pred_state];
                    Cost tentative_rhs = predNode_ptr->gScore + currNode_ptr->pred_action_cost[i];
                    if ( tentative_rhs < min_rhs )
                    {
                        min_rhs = tentative_rhs;
                        min_g = predNode_ptr->gScore;
                        // min_key0 = predNode_ptr->key0;
                        min_id = i;
                    }
                    else if ( !std::isinf(currNode_ptr->pred_action_cost[i]) && min_rhs == tentative_rhs )
                    {
                        if ( min_g < predNode_ptr->gScore )
                        {
                            min_g = predNode_ptr->gScore;
                            min_id = i;
                            // std::cout << "min_g < predNode_ptr->gScore" << std::endl;
                        }
                        // else if ( min_g == predNode_ptr->gScore )
                        // {
                        //     // std::cout << "min_g == predNode_ptr->gScore" << std::endl;

                        //     if ( !std::isinf(min_g) && !std::isinf(min_key0) && predNode_ptr->key0 < min_key0 )
                        //     {
                        //         min_key0 = predNode_ptr->key0;
                        //         min_id = i;
                        //     }

                        // }
                        // else
                        // {
                        //     std::cout << "min_g > predNode_ptr->gScore" << std::endl;
                        // }
                    }
                }
                // 找到最佳前继结点的ID
                if (min_id >= 0)
                {
                    solution.actions.emplace_back(currNode_ptr->pred_action_id[min_id], currNode_ptr->pred_action_cost[min_id]);
                    State pred_state = currNode_ptr->pred_state[min_id];
                    currNode_ptr = stateToHeap[pred_state];
                }
                else
                {
                    std::cout << "LPA* reconstructPath: Big Error" << std::endl;
                    // std::cout << "curr_state: " << currNode_ptr->state << std::endl;
                    // for( int i = 0; i < currNode_ptr->pred_state.size(); i++ )
                    // {
                    //     State pred_state = currNode_ptr->pred_state[i];
                    //     std::cout << "pred_state: " << pred_state << std::endl;
                    //     // 找到前继结点的指针;
                    //     // auto predNode_ptr = stateToHeap[pred_state];
                    //     // Cost tentative_rhs = predNode_ptr->gScore + currNode_ptr->pred_action_cost[i];
                    //     // std::cout << "tentative_rhs: " << tentative_rhs << std::endl;
                    //     // std::cout << "predNode_ptr->gScore: " << predNode_ptr->gScore << std::endl;
                    //     // std::cout << "currNode_ptr->pred_action_cost[i]: " << currNode_ptr->pred_action_cost[i] << std::endl;
                    // }
                    break;
                }

                // 如果当前已经更新最开始状态结点
                if (currNode_ptr->state == m_startstate)
                {
                    find_path = true;
                    solution.states.emplace_back(m_startstate, currNode_ptr->gScore);
                    break;
                }
            }
            if (!find_path)
                return false;
            else
            {
                // 反转结果
                std::reverse(solution.states.begin(), solution.states.end());
                std::reverse(solution.actions.begin(), solution.actions.end());
                return find_path;
            }
        }

    public:
        // 即出现新的障碍物, 由第int来前往当前State变得不可行
        void increaseCost(std::vector<std::pair<State, int>> nodes)
        {
            for (const auto &affected_node : nodes)
            {
                std::shared_ptr<Node> &currNode_ptr = stateToHeap[affected_node.first];
                const int i = affected_node.second;

                if ( !std::isinf(currNode_ptr->pred_action_cost[i]) )
                {
                    currNode_ptr->pred_action_cost[i] = std::numeric_limits<Cost>::infinity();

                    // std::cout << "Before Update: " << (*currNode_ptr) << std::endl;

                    updateVertex(currNode_ptr);

                    // if ( debug == true )
                    //     std::cout << "After Update: " << (*currNode_ptr) << std::endl;
                    // std::cout << "CurrNode Pred Child Num: " << currNode_ptr->pred_state.size() << std::endl;

                    State pred_state = currNode_ptr->pred_state[i];
                    Action pred_action_id = currNode_ptr->pred_action_id[i];

                    auto predNode_ptr = stateToHeap[pred_state];
                    for (int j = 0; j < predNode_ptr->succ_action_id.size(); j++)
                    {
                        if (pred_action_id == predNode_ptr->succ_action_id[j])
                        {
                            predNode_ptr->succ_action_cost[j] = std::numeric_limits<Cost>::infinity();
                            break;
                        }
                    }
                }
            }
            handle_barrier_cons = true;
        }
        // 即消失了障碍物,
        void decreaseCost(std::vector<std::pair<State, int>> nodes)
        {
            for (const auto &affected_node : nodes)
            {
                std::shared_ptr<Node> &currNode_ptr = stateToHeap[affected_node.first];
                const int i = affected_node.second;

                if (std::isinf(currNode_ptr->pred_action_cost[i]))
                {

                    currNode_ptr->pred_action_cost[i] = 1; // 这里特别注意, 每个动作代价都是1

                    // std::cout << "Before Update: " << (*currNode_ptr) << std::endl;
                    updateVertex(currNode_ptr);
                    // std::cout << "After Update: " << (*currNode_ptr) << std::endl;

                    State pred_state = currNode_ptr->pred_state[i];
                    Action pred_action_id = currNode_ptr->pred_action_id[i];
                    auto predNode_ptr = stateToHeap[pred_state];
                    for (int j = 0; j < predNode_ptr->succ_action_id.size(); j++)
                    {
                        if (pred_action_id == predNode_ptr->succ_action_id[j])
                        {
                            predNode_ptr->succ_action_cost[j] = currNode_ptr->pred_action_cost[i];
                            break;
                        }
                    }
                }
            }
            handle_barrier_cons = false;
        }

        // 处理约束
        bool startHandleConstraints(Constraints &cons)
        {
            // 获取当前结点的前继结点
            nodes.clear();

            // 遍历顶点约束
            for (const auto &vc : cons.vertexConstraints)
            {
                // std::cout << vc << std::endl;
                State state(vc.time, vc.x, vc.y, vc.z);
                auto currNode_ptr = stateToHeap[state];
                if (currNode_ptr)
                {

                    // std::cout << "currNode state: " << currNode_ptr->state << std::endl;
                    for (int i = 0; i < currNode_ptr->pred_state.size(); i++)
                    {
                        if ( std::find(nodes.begin(), nodes.end(), std::make_pair(state, i)) == nodes.end() ) 
                        {
                            nodes.push_back(std::make_pair(state, i));
                        }
                        // std::cout << "i: " << i << std::endl;
                        // std::cout << "pred state: " << currNode_ptr->pred_state[i] << std::endl;
                    }
                    // printUpdateNodes(nodes);
                    // increaseCost(nodes);
                }
                else
                {
                    std::cout << "No currNode_ptr" << std::endl;
                    std::cout << "con state: " << state << std::endl;
                    std::cout << "goal state: " << goalNode_ptr->state << std::endl; 
                    // currNode_ptr = std::make_shared<Node>(state, std::numeric_limits<Cost>::infinity(),
                    //                             m_env->admissibleLPAHeuristic(state), std::numeric_limits<Cost>::infinity(),
                    //                             m_env->computeBias(state)  );
                    //         // childNode_ptr->bias = m_env->computeBias(neighbors[i].state);
                    //         currNode_ptr->node_id = (node_id++);
                    return false;
                }
            }
#if 1
            // 遍历边约束 打击面较大
            for (const auto &ec : cons.edgeConstraints)
            {
                // if ( debug == true )
                //     std::cout << ec << std::endl;

                State state1a(ec.time + 1, ec.x1, ec.y1, ec.z1);
                State state1b(ec.time, ec.x1, ec.y1, ec.z1);
                State state2a(ec.time + 1, ec.x2, ec.y2, ec.z2);
                State state2b(ec.time, ec.x2, ec.y2, ec.z2);
                auto currNode_ptr = stateToHeap[state1a];
                if (currNode_ptr)
                {
                    // std::cout << "currNode pred state size: " << currNode_ptr->pred_state.size() << std::endl;
                    for (int i = 0; i < currNode_ptr->pred_state.size(); i++)
                    {
                        // if( currNode_ptr->pred_state[i] == state2b )
                        // {
                        if ( std::find(nodes.begin(), nodes.end(), std::make_pair(state1a, i)) == nodes.end() ) 
                        {
                            nodes.push_back(std::make_pair(state1a, i));
                        }
                            // nodes.push_back(std::make_pair(state1a, i));
                            // std::cout << "i: " << i << std::endl;
                            // std::cout << "pred state: " << currNode_ptr->pred_state[i] << std::endl;
                        // }
                    }
                    // printUpdateNodes(nodes);
                    // increaseCost(nodes);
                }
                else
                {
                    // if ( debug == true )
                    //     std::cout << "No currNode_ptr" << std::endl;
                    // std::cout << "No currNode_ptr" << std::endl;
                    // std::cout << "con state: " << state1a << std::endl;
                    // std::cout << "goal state: " << goalNode_ptr->state << std::endl; 
                    return false;
                }

                currNode_ptr = stateToHeap[state2a];
                if (currNode_ptr)
                {
                    // 获取当前结点的前继结点
                    // std::vector< std::pair<State,int> > nodes;
                    // std::cout << "currNode pred state size: " << currNode_ptr->pred_state.size() << std::endl;
                    for (int i = 0; i < currNode_ptr->pred_state.size(); i++)
                    {
                        // if( currNode_ptr->pred_state[i] == state1b )
                        // {
                        if ( std::find(nodes.begin(), nodes.end(), std::make_pair(state2a, i)) == nodes.end() ) 
                        {
                            nodes.push_back(std::make_pair(state2a, i));
                        }
                            // std::cout << "i: " << i << std::endl;
                            // std::cout << "pred state: " << currNode_ptr->pred_state[i] << std::endl;
                        // }
                    }
                    // printUpdateNodes(nodes);
                    // increaseCost(nodes);
                }
                else
                {
                    // if ( debug == true )
                    //     std::cout << "No currNode_ptr" << std::endl;
                    // std::cout << "No currNode_ptr" << std::endl;
                    // std::cout << "con state: " << state2a << std::endl;
                    // std::cout << "goal state: " << goalNode_ptr->state << std::endl; 
                    return false;
                }
            }
#else
            // 遍历边约束 打击面较小
            for (const auto &ec : cons.edgeConstraints)
            {
                State statea(ec.time, ec.x1, ec.y1, ec.z1);
                State stateb(ec.time + 1, ec.x2, ec.y2, ec.z2);
                auto currNode_ptr = stateToHeap[stateb];
                if (currNode_ptr)
                {
                    for (int i = 0; i < currNode_ptr->pred_state.size(); i++)
                    {
                        // if( currNode_ptr->pred_state[i] == statea )
                        // {
                            if ( std::find(nodes.begin(), nodes.end(), std::make_pair(stateb, i)) == nodes.end() ) 
                            {
                                nodes.push_back(std::make_pair(stateb, i));
                            }
                        // }
                    }
                }
                else
                {
                    std::cout << "No currNode_ptr" << std::endl;
                    std::cout << "con state qian: " << statea << std::endl;
                    std::cout << "con state hou: " << stateb << std::endl;
                    std::cout << "goal state: " << goalNode_ptr->state << std::endl; 
                    return false;
                }
            }

#endif
            // printUpdateNodes(nodes);
            increaseCost(nodes);


            // if ( debug == true )
            //     printUpdateNodes(nodes);
            return true;
        }

        void endHandleConstraints()
        {
            // printUpdateNodes(nodes);
            decreaseCost(nodes);
            // nodes.clear();
        }

        void printUpdateNodes(std::vector<std::pair<State, int>> nodes)
        {
            for (auto &node : nodes)
            {
                std::cout << node.first << " " << node.second << std::endl;

                auto currNode_ptr = stateToHeap[node.first];

                std::cout << "Update Node: " << (*currNode_ptr) << std::endl;

                std::cout << "Update Node's Parent Node Num: " << currNode_ptr->pred_state.size() << std::endl;

                for( int i = 0; i < currNode_ptr->pred_state.size(); i++ )
                {
                    auto pred_state = currNode_ptr->pred_state[i];
                    auto parentNode_ptr = stateToHeap[pred_state];
                    std::cout << "Update Node's Parent Node: " << (*parentNode_ptr) << std::endl;
                    std::cout << "Update Node's Parent Node's ChildNum: " << parentNode_ptr->succ_state.size() << std::endl;
                }

                std::cout << "Update Node's Child Node Num: " << currNode_ptr->succ_state.size() << std::endl;

                for( int i = 0; i < currNode_ptr->succ_state.size(); i++ )
                {
                    auto succ_state = currNode_ptr->succ_state[i];
                    auto childNode_ptr = stateToHeap[succ_state];
                    std::cout << "Update Node's Child Node: " << (*childNode_ptr) << std::endl;
                    std::cout << "Update Node's Child Node's ChildNum: " << childNode_ptr->succ_state.size() << std::endl;
                }

            }
            std::cout << std::endl;
        }

        void setDebug(bool debug_c)
        {
            debug = debug_c;
            // std::cout << "debug value: " << debug << std::endl;
        }

    private:
        // 优先队列openSet_t的定义
#ifdef USE_FIBONACCI_HEAP
        typedef typename boost::heap::fibonacci_heap<std::shared_ptr<Node>> openSet_t;
        typedef typename openSet_t::handle_type fibHeapHandle_t;
#else
        typedef typename boost::heap::d_ary_heap<std::shared_ptr<Node>, boost::heap::arity<2>, boost::heap::mutable_<true>, boost::heap::compare<compare_node<Node>>> openSet_t;
        typedef typename openSet_t::handle_type fibHeapHandle_t;
#endif

        void printOpenSet(const openSet_t &openSet1)
        {
            std::cout << "Print Openset" << std::endl;
            std::cout << "Openset Size: " << openSet1.size() << std::endl;
            for (auto it = openSet1.ordered_begin(); it != openSet1.ordered_end(); it++)
            {
                std::cout << (**it) << std::endl;
            }
            std::cout << "Print Openset End" << std::endl;
        }

        void printStateToHeap(const std::unordered_map<State, std::shared_ptr<Node>, StateHasher> &stateToHeap1)
        {
            std::cout << "Print stateToHeap" << std::endl;
            std::cout << "stateToHeap Size: " << stateToHeap1.size() << std::endl;
            for (auto it = stateToHeap1.begin(); it != stateToHeap1.end(); it++)
            {
                std::cout << it->first << std::endl;
                std::cout << *it->second << std::endl;
            }
            std::cout << "Print stateToHeap End" << std::endl;
        }

        void deepCopyRelatedVariable(
            const openSet_t &src_openSet,
            const std::unordered_map<State, std::shared_ptr<Node>, StateHasher> &src_stateToHeap,
            openSet_t &dest_openSet,
            std::unordered_map<State, std::shared_ptr<Node>, StateHasher> &dest_stateToHeap)
        {
            dest_openSet.clear();
            dest_stateToHeap.clear();

            // 保存原始指针和新建指针的映射关系
            std::unordered_map<const Node *, std::shared_ptr<Node>> nodeClones;

            for (const auto &[state, node_ptr] : src_stateToHeap)
            {
                std::shared_ptr<Node> clonedNode = std::make_shared<Node>(*node_ptr);
                dest_stateToHeap.emplace(state, clonedNode);
                nodeClones.emplace(node_ptr.get(), clonedNode);
            }

            for (const auto &node_ptr : src_openSet)
            {
                auto it = nodeClones.find(node_ptr.get());
                if (it != nodeClones.end())
                {
                    // const std::shared_ptr<Node>& clonedNode = it->second;
                    // // 根据克隆节点找到状态并插入到 dest_openSet
                    // State nodeState = clonedNode->state;

                    State nodeState = node_ptr->state;
                    auto stateIt = dest_stateToHeap.find(nodeState);
                    if (stateIt != dest_stateToHeap.end())
                    {
                        stateIt->second->handle = dest_openSet.push(stateIt->second);
                    }
                }
            }
        }

        // 比较两个 priority_queue 是否相等
        bool compareOpenSets(openSet_t &openSet1, openSet_t &openSet2)
        {
            if (openSet1.size() != openSet2.size())
                return false;
            for (auto it1 = openSet1.ordered_begin(), it2 = openSet2.ordered_begin();
                it1 != openSet1.ordered_end(); it1++, it2++)
            {
                if ((*it1)->state != (*it2)->state || (*it1)->gScore != (*it2)->gScore || (*it1)->rhsScore != (*it2)->rhsScore || (*it1)->hScore != (*it2)->hScore || (*it1)->key != (*it2)->key || (*it1)->iterationopened != (*it2)->iterationopened || (*it1)->iterationclosed != (*it2)->iterationclosed)
                {
                    std::cout << "BIG BIG BIG" << std::endl;
                    std::cout << "n1->state: " << (*it1)->state << std::endl;
                    std::cout << "n2->state: " << (*it2)->state << std::endl;

                    std::cout << "n1->gScore: " << (*it1)->gScore << std::endl;
                    std::cout << "n2->gScore: " << (*it2)->gScore << std::endl;

                    std::cout << "n1->rhsScore: " << (*it1)->rhsScore << std::endl;
                    std::cout << "n2->rhsScore: " << (*it2)->rhsScore << std::endl;
                    return false;
                }
            }
            return true;
        }

        bool compareStateToHeap(const std::unordered_map<State, std::shared_ptr<Node>, StateHasher> &original,
                                const std::unordered_map<State, std::shared_ptr<Node>, StateHasher> &copy)
        {
            if (original.size() != copy.size())
            {
                std::cerr << "stateToHeap size mismatch: original=" << original.size()
                        << ", copy=" << copy.size() << std::endl;
                return false;
            }

            for (const auto &[key, origNodePtr] : original)
            {
                auto it = copy.find(key);
                if (it == copy.end())
                {
                    std::cerr << "Key missing in copy: key.id=" << key << std::endl;
                    return false;
                }

                const std::shared_ptr<Node> &copyNodePtr = it->second;

                if (!origNodePtr || !copyNodePtr)
                {
                    std::cerr << "Null pointer for key.id=" << key << std::endl;
                    return false;
                }

                if (origNodePtr == copyNodePtr)
                { // 比较指针，确保是深拷贝
                    std::cerr << "Node pointers are the same for key " << key << " (shallow copy)." << std::endl;
                    return false;
                }

                // 比较内容
                if (origNodePtr->state != copyNodePtr->state || origNodePtr->gScore != copyNodePtr->gScore || origNodePtr->rhsScore != copyNodePtr->rhsScore || origNodePtr->hScore != copyNodePtr->hScore || origNodePtr->key != copyNodePtr->key || origNodePtr->iterationopened != copyNodePtr->iterationopened || origNodePtr->iterationclosed != copyNodePtr->iterationclosed)
                {
                    std::cout << "BIG BIG BIG BIG" << std::endl;
                    std::cout << "n1->state: " << origNodePtr->state << std::endl;
                    std::cout << "n2->state: " << copyNodePtr->state << std::endl;

                    std::cout << "n1->gScore: " << origNodePtr->gScore << std::endl;
                    std::cout << "n2->gScore: " << copyNodePtr->gScore << std::endl;

                    std::cout << "n1->rhsScore: " << origNodePtr->rhsScore << std::endl;
                    std::cout << "n2->rhsScore: " << copyNodePtr->rhsScore << std::endl;
                    return false;
                }
            }
            return true;
        }

        bool compareKey(std::pair<Cost, Cost> &key1, std::pair<Cost, Cost> &key2)
        {
            if (key1.first == key2.first)
            {
                return key1.second < key2.second;
            }
            return key1.first < key2.first;
        }

        std::shared_ptr<Environment> m_env;

        // 优先队列
        openSet_t openSet;
        // 保存所有结点的列表
        std::unordered_map<State, std::shared_ptr<Node>, StateHasher> stateToHeap;
        int last_OpenSet_size;

        // 优先队列
        openSet_t last_openSet;
        // 保存所有结点的列表
        std::unordered_map<State, std::shared_ptr<Node>, StateHasher> last_stateToHeap;

        State m_startstate;
        State m_goalstate;
        State m_goalstate_first;

        std::shared_ptr<Node> startNode_ptr;
        std::shared_ptr<Node> goalNode_ptr;

        int node_id = 0;
        int last_node_id;

        int iteration = 0;

        std::vector<std::pair<State, int>> nodes;
        bool handle_barrier_cons = false;

        bool debug = false;
    };
}
