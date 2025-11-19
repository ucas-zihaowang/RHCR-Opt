#pragma once

#include <map>

#include "libMultiRobotPlanning/lowplanner/a_star_raw.hpp"
#include "libMultiRobotPlanning/lowplanner/a_star_comparison.hpp"
#include "libMultiRobotPlanning/lowplanner/lpa_star.hpp"

#define MAX_ITER_NUM 1000

// 1: a_star, 2: a_star_comparison, 3: lpa_star
// 4: for comparation
#define PLANNER_TYPE 4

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
    class CBSComparison
    {
    public:
        CBSComparison(Environment &environment) : m_env(environment) {}

        bool search(const std::vector<State> &initialStates, const std::vector<State> &targetStates,
                    std::vector<PlanResult<State, Action, Cost>> &solution, bool log = 1 )
        {
            HighLevelNode start;
            start.solution.resize(initialStates.size());
            start.constraints.resize(initialStates.size());
            start.cost = 0;
            start.id = 0;
#if ( PLANNER_TYPE == 3 )
            lowLevels.resize(initialStates.size());
#endif
#if ( PLANNER_TYPE == 4 )
            lowLevels3.resize(initialStates.size());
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
                lowLevels[i] = std::make_shared<LowLevelLPASearch_t>( std::make_shared<LowLevelEnvironment>(llenv) );
                bool success = lowLevels[i]->search(initialStates[i], targetStates[i], start.solution[i]);
#elif (PLANNER_TYPE == 4)
                LowLevelSearch_t1 lowLevel1(llenv);
                ros::Time time_start = ros::Time::now();
                bool success = lowLevel1.search(initialStates[i], start.solution[i]);
                ros::Duration duration1 = ros::Time::now() - time_start;
                int iteration_1 = lowLevel1.getIterationNum();

                PlanResult<State, Action, Cost> solution2;
                LowLevelSearch_t2 lowLevel2(std::make_shared<LowLevelEnvironment>(llenv));
                time_start = ros::Time::now();
                bool success2 = lowLevel2.search(initialStates[i], targetStates[i], solution2 );
                ros::Duration duration2 = ros::Time::now() - time_start;
                int iteration_2 = lowLevel2.getIterationNum();

                PlanResult<State, Action, Cost> solution3;
                lowLevels3[i] = std::make_shared<LowLevelLPASearch_t3>( std::make_shared<LowLevelEnvironment>(llenv) );
                time_start = ros::Time::now();
                bool success3 = lowLevels3[i]->search(initialStates[i], targetStates[i], solution3 );
                ros::Duration duration3 = ros::Time::now() - time_start;
                int iteration_3 = lowLevels3[i]->getIterationNum();

                std::cout << i << " " << iteration_1 << " " << iteration_2 << " " << iteration_3 << " " << duration1.toSec()*1000 << " " << duration2.toSec()*1000 << " " << duration3.toSec()*1000 << std::endl;
                // std::cout << "Iteration result: " << iteration_1 << " " << iteration_2 << " " << iteration_3 << " " << duration1.toSec()*1000 << " " << duration2.toSec()*1000 << " " << duration3.toSec()*1000 << std::endl;
#endif
                if (!success)
                {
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
                

                HighLevelNode P = open.top();
                m_env.onExpandHighLevelNode(P.cost);
                // std::cout << "expand: " << P << std::endl;

                if ( iteration == MAX_ITER_NUM )
                {
                    solution = P.solution;
                    std::cout << "CBSCOMPARISON Iteration: " << iteration << std::endl;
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
                    solution = P.solution;
                    return true;
                }

                // create additional nodes to resolve conflict
                // std::cout << "Found conflict: " << conflict << std::endl;
                // std::cout << "Found conflict at t=" << conflict.time << " type: " <<
                // conflict.type << std::endl;

                std::map<size_t, Constraints> constraints;
                m_env.createConstraintsFromConflict(conflict, constraints);
                for (const auto &c : constraints)
                {
                    // std::cout << "Add HL node for " << c.first << std::endl;
                    size_t i = c.first;
                    // std::cout << "create child with id " << id << std::endl;
                    HighLevelNode newNode = P;
                    newNode.id = id;
                    // (optional) check that this constraint was not included already
                    // std::cout << newNode.constraints[i] << std::endl;
                    // std::cout << c.second << std::endl;
                    // assert(!newNode.constraints[i].overlap(c.second));
                    // newNode.constraints[i].add(c.second);
                    if ( !newNode.constraints[i].overlap(c.second) )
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
                    bool success = lowLevel.search(initialStates[i], targetStates[i], newNode.solution[i] );
#elif (PLANNER_TYPE == 3)
#ifdef DEBUG_LPA
                    lowLevels[i] = std::make_shared<LowLevelLPASearch_t>( std::make_shared<LowLevelEnvironment>(llenv) );
                    bool success = lowLevels[i]->search(initialStates[i], targetStates[i], newNode.solution[i]);
#else
                    bool success = lowLevels[i]->searchAgain(initialStates[i], targetStates[i], newNode.constraints[i], newNode.solution[i] );
#endif
#elif (PLANNER_TYPE == 4)
                    LowLevelSearch_t1 lowLevel1(llenv);
                    ros::Time time_start = ros::Time::now();
                    bool success = lowLevel1.search(initialStates[i], newNode.solution[i]);
                    ros::Duration duration1 = ros::Time::now() - time_start;
                    int iteration_1 = lowLevel1.getIterationNum();

                    PlanResult<State, Action, Cost> solution2;
                    LowLevelSearch_t2 lowLevel2(std::make_shared<LowLevelEnvironment>(llenv));
                    time_start = ros::Time::now();
                    bool success2 = lowLevel2.search(initialStates[i], targetStates[i], solution2 );
                    ros::Duration duration2 = ros::Time::now() - time_start;
                    int iteration_2 = lowLevel2.getIterationNum();

                    PlanResult<State, Action, Cost> solution3;
                    time_start = ros::Time::now();
                    bool success3 = lowLevels3[i]->searchAgain(initialStates[i], targetStates[i], newNode.constraints[i], solution3 );
                    ros::Duration duration3 = ros::Time::now() - time_start;
                    int iteration_3 = lowLevels3[i]->getIterationNum();

                    std::cout << i << " " << iteration_1 << " " << iteration_2 << " " << iteration_3 << " " << duration1.toSec()*1000 << " " << duration2.toSec()*1000 << " " << duration3.toSec()*1000 << std::endl;
                    // std::cout << "Iteration result: " << iteration_1 << " " << iteration_2 << " " << iteration_3 << " " << duration1.toSec()*1000 << " " << duration2.toSec()*1000 << " " << duration3.toSec()*1000 << std::endl;

#endif
                    newNode.cost += newNode.solution[i].cost;
                    newNode.conflict_num = m_env.focalHeuristic(newNode.solution);

                    if (success)
                    {
                        // std::cout << "  success. cost: " << newNode.cost << std::endl;
                        auto handle = open.push(newNode);
                        (*handle).handle = handle;
                    }

                    ++id;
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

            typename boost::heap::d_ary_heap<HighLevelNode, boost::heap::arity<2>,
                                             boost::heap::mutable_<true>>::handle_type
                handle;

            bool operator<(const HighLevelNode &n) const
            {
                if (cost == n.cost)
                {
                    if (conflict_num == n.conflict_num)
                    {
                        return id > n.id;
                    }
                    return conflict_num > n.conflict_num;
                }
                return cost > n.cost;
                // return id > n.id;
            }

            friend std::ostream &operator<<(std::ostream &os, const HighLevelNode &c)
            {
                os << "id: " << c.id << " cost: " << c.cost << std::endl;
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
#elif (PLANNER_TYPE == 4)
        typedef AStarRaw<State, Action, Cost, LowLevelEnvironment> LowLevelSearch_t1;
        typedef AStarComparsion<State, Action, Cost, LowLevelEnvironment> LowLevelSearch_t2;
        typedef LPAStar<State, Action, Cost, LowLevelEnvironment> LowLevelLPASearch_t3;
        std::vector<std::shared_ptr<LowLevelLPASearch_t3>> lowLevels3;
#endif
    };

} // namespace libMultiRobotPlanning
