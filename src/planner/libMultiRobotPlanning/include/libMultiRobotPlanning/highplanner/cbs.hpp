#pragma once

#include <map>

#include "libMultiRobotPlanning/lowplanner/a_star_raw.hpp"
#include "libMultiRobotPlanning/lowplanner/a_star_comparison.hpp"
#include "libMultiRobotPlanning/lowplanner/lpa_star.hpp"

#define MAX_ITER_NUM 1000

// 1: a_star_raw, 2: a_star_comparison, 3: lpa_star
#define PLANNER_TYPE 3

namespace libMultiRobotPlanning
{

    /*!
      \example cbs.cpp Example that solves the Multi-Agent Path-Finding (MAPF)
      problem in a 2D grid world with up/down/left/right
      actions
    */

    /*! \brief Conflict-Based-Search (CBS) algorithm to solve the Multi-Agent
    Path-Finding (MAPF) problem

    This class implements the Conflict-Based-Search (CBS) algorithm.
    This algorithm can find collision-free path for multiple agents with start and
    goal locations
    given for each agent.
    CBS is a two-level search. On the low-level, A* is used to find paths for
    individual agents (ideally using a perfect heuristic).
    The high-level is a tree-search that resolves conflicts between agents as they
    occur, earliest conflict-time first.
    CBS is optimal with respect to the sum-of-individual costs.

    Details of the algorithm can be found in the following paper:\n
    Guni Sharon, Roni Stern, Ariel Felner, Nathan R. Sturtevant:\n
    "Conflict-based search for optimal multi-agent pathfinding". Artif. Intell. 219:
    40-66 (2015)\n
    https://doi.org/10.1016/j.artint.2014.11.006

    The underlying A* can either use a fibonacci heap, or a d-ary heap.
    The latter is the default. Define "USE_FIBONACCI_HEAP" to use the fibonacci heap
    instead.

    \tparam State Custom state for the search. Needs to be copy'able
    \tparam Action Custom action for the search. Needs to be copy'able
    \tparam Cost Custom Cost type (integer or floating point types)
    \tparam Conflict Custom conflict description. A conflict needs to be able to be
    transformed into a constraint.
    \tparam Constraints Custom constraint description. The Environment needs to be
    able to search on the low-level while taking the constraints into account.
    \tparam Environment This class needs to provide the custom logic. In particular,
    it needs to support the following functions:
      - `void setLowLevelContext(size_t agentIdx, const Constraints* constraints)`\n
        Set the current context to a particular agent with the given set of
    constraints

      - `Cost admissibleHeuristic(const State& s)`\n
        Admissible heuristic. Needs to take current context into account.

      - `bool isSolution(const State& s)`\n
        Return true if the given state is a goal state for the current agent.

      - `void getNeighbors(const State& s, std::vector<Neighbor<State, Action, int>
    >& neighbors)`\n
        Fill the list of neighboring state for the given state s and the current
    agent.

      - `bool getFirstConflict(const std::vector<PlanResult<State, Action, int> >&
    solution, Conflict& result)`\n
        Finds the first conflict for the given solution for each agent. Return true
    if a conflict was found and false otherwise.

      - `void createConstraintsFromConflict(const Conflict& conflict,
    std::map<size_t, Constraints>& constraints)`\n
        Create a list of constraints for the given conflict.

      - `void onExpandHighLevelNode(Cost cost)`\n
        This function is called on every high-level expansion and can be used for
    statistical purposes.

      - `void onExpandLowLevelNode(const State& s, Cost fScore, Cost gScore)`\n
        This function is called on every low-level expansion and can be used for
    statistical purposes.
    */
    template <typename State, typename Action, typename Cost, typename Conflict,
              typename Constraints, typename Environment>
    class CBS
    {
    public:
        CBS(Environment &environment) : m_env(environment) {}

        bool search(const std::vector<State> &initialStates, const std::vector<State> &targetStates,
                    std::vector<PlanResult<State, Action, Cost>> &solution, bool log = 1)
        {
            HighLevelNode start;
            start.solution.resize(initialStates.size());
            start.constraints.resize(initialStates.size());
            start.cost = 0;
            start.id = 0;
            start.depth = 0;
#if (PLANNER_TYPE == 3)
            lowLevels.resize(initialStates.size());
#endif
            for (size_t i = 0; i < initialStates.size(); ++i)
            {
                LowLevelEnvironment llenv(m_env, i, start.constraints[i]);
#if (PLANNER_TYPE == 1)
                LowLevelSearch_t lowLevel(llenv);
                bool success = lowLevel.search(initialStates[i], start.solution[i]);
#elif (PLANNER_TYPE == 2)
                LowLevelSearch_t lowLevel(std::make_shared<LowLevelEnvironment>(llenv));
                bool success = lowLevel.search(initialStates[i], targetStates[i], start.solution[i]);
#elif (PLANNER_TYPE == 3)
                lowLevels[i] = std::make_shared<LowLevelLPASearch_t>(std::make_shared<LowLevelEnvironment>(llenv));
                bool success = lowLevels[i]->search(initialStates[i], targetStates[i], start.solution[i]);
#endif
                if (!success)
                {
                    std::cout << "lowLevel search fail" << std::endl;
                    return false;
                }
                // }
                start.cost += start.solution[i].cost;
                // if ( log )
                // {
                //     std::cout << "lowLevelExpanded nums: " << m_env.lowLevelExpanded() << std::endl;
                // }
            }

            start.conflict_num = m_env.focalHeuristic(start.solution);

            // std::priority_queue<HighLevelNode> open;
            typename boost::heap::d_ary_heap<HighLevelNode, boost::heap::arity<2>,
                                             boost::heap::mutable_<true>>
                open;

            auto handle = open.push(start);
            (*handle).handle = handle;

            solution.clear();
            int id = 1;
            int iteration = 0;
            while (!open.empty())
            {
                iteration++;

                // if ( iteration <= 80 )
                // {
                //     std::cout << std::endl;
                //     std::cout << "CBS Iteration: " << iteration << std::endl;
                // }
                    
                // std::cout << "CBS OpenSet Size: " << open.size() << std::endl;
                // if ( iteration == 17 || iteration == 18|| iteration == 19 )
                // {
                //     for (auto it = open.ordered_begin(); it != open.ordered_end(); it++)
                //     {
                //         std::cout << "node id: " << it->id << " and cost: " << it->cost << " conf_num: " << it->conflict_num << std::endl;
                //     }
                // }

                HighLevelNode P = open.top();
                m_env.onExpandHighLevelNode(P.cost);

                // if ( iteration <= 80 )
                //     std::cout << "expand: " << P.id << std::endl;

                if (iteration == MAX_ITER_NUM)
                {
                    solution = P.solution;
                    // std::cout << "CBS Iteration: " << iteration << std::endl;
                    return false;
                }

                open.pop();

                Conflict conflict;
                if (!m_env.getFirstConflict(P.solution, conflict))
                {
                    if (log)
                    {
                        std::cout << "agent_num: " << initialStates.size() << std::endl;
                        std::cout << "done; cost: " << P.cost << std::endl;
                        std::cout << "highLevelExpanded nums: " << m_env.highLevelExpanded() << std::endl;
                    }

                    // 只保留前w时刻的路径，还是更改为所有时刻的路径，只是说这个路径前w时刻时无冲突的
                    int wd = m_env.getWindow();
                    if (wd == 0)
                    {
                        // std::cout << "return entire solution" << std::endl;
                        solution = P.solution;
                    }
                    else if (wd > 0)
                    {
                        int sol_size = P.solution.size();
                        for (int i = 0; i < sol_size; i++)
                        {
                            PlanResult<State, Action, Cost> a_sol = P.solution[i];
                            PlanResult<State, Action, Cost> a_sol_;
                            if (a_sol.actions.size() > wd)
                            {
                                a_sol_.states.assign(a_sol.states.begin(), a_sol.states.begin() + wd + 1);
                                a_sol_.actions.assign(a_sol.actions.begin(), a_sol.actions.begin() + wd);
                                a_sol_.cost = a_sol_.actions.size();
                                a_sol_.fmin = a_sol.fmin;
                                solution.push_back(a_sol_);
                                // std::cout << "return part solution: " << a_sol.actions.size() << " " << wd << std::endl;
                            }
                            else
                            {
                                solution.push_back(a_sol);
                                // std::cout << "return part solution: " << a_sol.actions.size() << " " << wd << std::endl;
                            }
                        }
                    }

                    // solution = P.solution;
                    return true;
                }

                // create additional nodes to resolve conflict
                // if ( iteration <= 80 )
                //     std::cout << "Found conflict: " << conflict << std::endl;
                // std::cout << "Found conflict at t=" << conflict.time << " type: " <<
                // conflict.type << std::endl;

                std::map<size_t, Constraints> constraints;
                m_env.createConstraintsFromConflict(conflict, constraints);
                for (const auto &c : constraints)
                {
                    // if ( iteration == 2 )
                        // std::cout << "Add HL node for " << c.first << std::endl;
                    size_t i = c.first;
                    // std::cout << "create child with id " << id << std::endl;
                    HighLevelNode newNode = P;
                    newNode.id = id;
                    newNode.depth = P.depth + 1;
                    // (optional) check that this constraint was not included already
                    // std::cout << newNode.constraints[i] << std::endl;
                    // std::cout << c.second << std::endl;
                    // assert(!newNode.constraints[i].overlap(c.second));
                    // newNode.constraints[i].add(c.second);

                    if (!newNode.constraints[i].overlap(c.second))
                    {
                        newNode.constraints[i].add(c.second);
                    }
                    else
                    {
                    }



                    newNode.cost -= newNode.solution[i].cost;

                    LowLevelEnvironment llenv(m_env, i, newNode.constraints[i]);
#if (PLANNER_TYPE == 1)
                    LowLevelSearch_t lowLevel(llenv);
                    bool success = lowLevel.search(initialStates[i], newNode.solution[i]);
#elif (PLANNER_TYPE == 2)
                    LowLevelSearch_t lowLevel(std::make_shared<LowLevelEnvironment>(llenv));
                    bool success = lowLevel.search(initialStates[i], targetStates[i], newNode.solution[i]);
#elif (PLANNER_TYPE == 3)

                    // if ( iteration == 4 )
                    // {
                    //     lowLevels[i]->setDebug(true);
                    // }
                    // else
                    // {
                    //     lowLevels[i]->setDebug(false);
                    // }

#ifdef DEBUG_LPA
                    lowLevels[i] = std::make_shared<LowLevelLPASearch_t>(std::make_shared<LowLevelEnvironment>(llenv));
                    bool success = lowLevels[i]->search(initialStates[i], targetStates[i], newNode.solution[i]);
#else
                    lowLevels[i]->setLPAStarEnvironment(i, newNode.constraints[i]);
                    bool success = lowLevels[i]->searchAgain(initialStates[i], targetStates[i], newNode.constraints[i], newNode.solution[i]);
#endif

#endif
                    if ( !success )
                    {
                        // std::cout << "no success" << std::endl;
                        continue;
                    }
                        
                    newNode.cost += newNode.solution[i].cost;
                    newNode.conflict_num = m_env.focalHeuristic(newNode.solution);

                    if (success)
                    {
                        // std::cout << "  success. cost: " << newNode.cost << std::endl;
                        auto handle = open.push(newNode);
                        (*handle).handle = handle;
                    }

                    ++id;

                    // if ( iteration <= 80 )
                    //     std::cout << "add: " << newNode.id << std::endl;
                }


            }

            return false;
        }

    private:
        struct HighLevelNode
        {
            std::vector<PlanResult<State, Action, Cost>> solution;
            std::vector<Constraints> constraints;

            Cost cost;
            Cost conflict_num;

            int id;

            int depth;

            typename boost::heap::d_ary_heap<HighLevelNode, boost::heap::arity<2>,
                                             boost::heap::mutable_<true>>::handle_type
                handle;

            bool operator<(const HighLevelNode &n) const
            {
                if (cost == n.cost)
                {
                    if (conflict_num == n.conflict_num)
                    {
                        // if ( depth == n.depth )
                        // {
                            return id > n.id;
                        // }
                        // return depth < n.depth;
                    }
                    return conflict_num > n.conflict_num;
                }
                return cost > n.cost;
                // return id > n.id;
            }

            friend std::ostream &operator<<(std::ostream &os, const HighLevelNode &c)
            {
                os << "id: " << c.id << " cost: " << c.cost << " conflict_num: " << c.conflict_num << " depth: " << c.depth << std::endl;
                for (size_t i = 0; i < c.solution.size(); ++i)
                {
                    os << "Agent: " << i << std::endl;
                    os << " States:" << std::endl;
                    for (size_t t = 0; t < c.solution[i].states.size(); ++t)
                    {
                        os << "  " << c.solution[i].states[t].first << std::endl;
                    }
                    os << " Constraints:" << std::endl;
                    os << c.constraints[i];
                    os << " cost: " << c.solution[i].cost << std::endl;
                }
                return os;
            }
        };

        struct LowLevelEnvironment
        {
            LowLevelEnvironment(Environment &env, size_t agentIdx,
                                const Constraints &constraints)
                : m_env(env)
            // , m_agentIdx(agentIdx)
            // , m_constraints(constraints)
            {
                m_env.setLowLevelContext(agentIdx, &constraints);
            }

            void setLowLevelEnvironment(size_t agentIdx, const Constraints &constraints)
            {
                m_env.setLowLevelContext(agentIdx, &constraints);
            }

            void setLastGoalCon(int value)
            {
                m_env.setLastGoalConstraint(value);
            }

            int getLastGoalCon()
            {
                return m_env.getLastGoalConstraint();
            }

            bool isSolution(const State &s) { return m_env.isSolution(s); }

            void getNeighbors(const State &s,
                              std::vector<Neighbor<State, Action, Cost>> &neighbors)
            {
                m_env.getNeighbors(s, neighbors);
            }
            void getLPANeighbors(const State &s,
                                 std::vector<Neighbor<State, Action, Cost>> &neighbors)
            {
                m_env.getLPANeighbors(s, neighbors);
            }
            Cost admissibleHeuristic(const State &s)
            {
                return m_env.admissibleHeuristic(s);
            }
            Cost admissibleLPAHeuristic(const State &s)
            {
                return m_env.admissibleLPAHeuristic(s);
            }
            Cost computeBias(const State &s)
            {
                return m_env.computeLPADistance(s);
            }
            Cost computeBias2(const State &s)
            {
                return m_env.computeDistance2(s);
            }
            void onExpandNode(const State &s, Cost fScore, Cost gScore)
            {
                // std::cout << "LL expand: " << s << std::endl;
                m_env.onExpandLowLevelNode(s, fScore, gScore);
            }
            void onDiscover(const State & /*s*/, Cost /*fScore*/, Cost /*gScore*/)
            {
                // std::cout << "LL discover: " << s << std::endl;
                // m_env.onDiscoverLowLevel(s, m_agentIdx, m_constraints);
            }
            int getWindow()
            {
                return m_env.getWindow();
            }

        private:
            Environment &m_env;
            // size_t m_agentIdx;
            // const Constraints& m_constraints;
        };

    private:
        Environment &m_env;

#if (PLANNER_TYPE == 1)
        typedef AStarRaw<State, Action, Cost, LowLevelEnvironment> LowLevelSearch_t;
#elif (PLANNER_TYPE == 2)
        typedef AStarComparsion<State, Action, Cost, LowLevelEnvironment> LowLevelSearch_t;
#elif (PLANNER_TYPE == 3)
        typedef LPAStar<State, Action, Cost, LowLevelEnvironment> LowLevelLPASearch_t;
        std::vector<std::shared_ptr<LowLevelLPASearch_t>> lowLevels;
#endif
    };

} // namespace libMultiRobotPlanning
