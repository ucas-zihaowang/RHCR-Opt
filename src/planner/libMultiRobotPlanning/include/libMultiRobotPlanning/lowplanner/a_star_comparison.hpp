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

namespace libMultiRobotPlanning
{
    template <typename State, typename Action, typename Cost, typename Environment,
              typename StateHasher = std::hash<State>>
    class AStarComparsion
    {
    public:
        AStarComparsion(std::shared_ptr<Environment> environment) : m_env(environment)
        {
        }

        void initialize()
        {
            // 构造开始结点
            node_id = 0;
            startNode_ptr = stateToHeap[m_startstate];
            if (!startNode_ptr)
            {
                // 如果不存在该结点
                startNode_ptr = std::make_shared<Node>(m_startstate, std::numeric_limits<Cost>::infinity(),
                                                       m_env->admissibleLPAHeuristic(m_startstate), 0, m_env->computeBias(m_startstate));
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

            computeShortestPath();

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

            return res;
        }

        void computeShortestPath()
        {
            // OpenSet不为空
            // 当前结点优先级比目标结点高 或者 目标结点出现了不连续情况
            iteration = 0;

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
                    std::vector<Neighbor<State, Action, Cost>> neighbors;
                    m_env->getNeighbors(currNode_ptr->state, neighbors);
                    // m_env->getLPANeighbors(currNode_ptr->state, neighbors);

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
                            childNode_ptr = std::make_shared<Node>(neighbors[i].state, std::numeric_limits<Cost>::infinity(),
                                                                   m_env->admissibleLPAHeuristic(neighbors[i].state), std::numeric_limits<Cost>::infinity(),
                                                                   m_env->computeBias(neighbors[i].state));
                            childNode_ptr->node_id = (node_id++);
                        }
                        else
                        {
                        }

                        currNode_ptr->succ_state[i] = neighbors[i].state;
                        currNode_ptr->succ_action_id[i] = neighbors[i].action;
                        currNode_ptr->succ_action_cost[i] = neighbors[i].cost;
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
                            childNode_ptr->pred_action_cost.push_back(neighbors[i].cost);
                        }

                        updateVertex(childNode_ptr);
                    }
                }
                else
                {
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
                    break;
                }

                // if ( iteration >= 150 )
                // {
                //     return;
                // }
            }
            // std::cout << "computeShortestPath Iteration Num: " << iteration << std::endl;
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
                // std::cout << std::fixed << std::setprecision(6);
                // os << " state: " << node.state << " key0: " << node.key0 << " key1: " << node.key1 << " key2: " << node.key2 << " gScore: " << node.gScore << " hScore: " << node.hScore << " rhsScore: " << node.rhsScore;
                // return os;
                std::cout << std::fixed << std::setprecision(10);
                os << "state: " << node.state << " fScore: " << node.key0
                   << " gScore: " << node.key2 << " node_id: " << node.node_id;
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
                for (int i = 0; i < currNode_ptr->pred_state.size(); i++)
                {
                    State pred_state = currNode_ptr->pred_state[i];
                    // 找到前继结点的指针;
                    auto predNode_ptr = stateToHeap[pred_state];
                    Cost tentative_rhs = predNode_ptr->gScore + currNode_ptr->pred_action_cost[i];
                    if (tentative_rhs < min_rhs)
                    {
                        min_rhs = tentative_rhs;
                        min_g = predNode_ptr->gScore;
                        min_id = i;
                    }
                    else if (!std::isinf(currNode_ptr->pred_action_cost[i]) && min_rhs == tentative_rhs)
                    {
                        if (min_g < predNode_ptr->gScore)
                        {
                            min_g = predNode_ptr->gScore;
                            min_id = i;
                        }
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

    private:
        // 优先队列openSet_t的定义
#ifdef USE_FIBONACCI_HEAP
        typedef typename boost::heap::fibonacci_heap<std::shared_ptr<Node>> openSet_t;
        typedef typename openSet_t::handle_type fibHeapHandle_t;
#else
        typedef typename boost::heap::d_ary_heap<std::shared_ptr<Node>, boost::heap::arity<2>, boost::heap::mutable_<true>, boost::heap::compare<compare_node<Node>>> openSet_t;
        typedef typename openSet_t::handle_type fibHeapHandle_t;
#endif

        bool compareKey(std::pair<Cost, Cost> &key1, std::pair<Cost, Cost> &key2)
        {
            if (key1.first == key2.first)
            {
                return key1.second < key2.second;
            }
            return key1.first < key2.first;
        }

        // Environment &m_env;

        std::shared_ptr<Environment> m_env;

        // 优先队列
        openSet_t openSet;
        // 保存所有结点的列表
        std::unordered_map<State, std::shared_ptr<Node>, StateHasher> stateToHeap;

        int node_id = 0;

        State m_startstate;
        State m_goalstate;

        std::shared_ptr<Node> startNode_ptr;
        std::shared_ptr<Node> goalNode_ptr;

        int iteration = 0;
    };
}
