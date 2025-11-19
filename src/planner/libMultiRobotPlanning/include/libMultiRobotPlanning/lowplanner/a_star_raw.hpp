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

// #define NEW_TIE_BREAKING
#define A_ITERATION_NUM 10000

namespace libMultiRobotPlanning
{

    /*!
      \example a_star.cpp Simple example using a 2D grid world and
      up/down/left/right
      actions
    */

    /*! \brief A* Algorithm to find the shortest path

    This class implements the A* algorithm. A* is an informed search algorithm
    that finds the shortest path for a given map. It can use a heuristic that
    needsto be admissible.

    This class can either use a fibonacci heap, or a d-ary heap. The latter is the
    default. Define "USE_FIBONACCI_HEAP" to use the fibonacci heap instead.

    \tparam State Custom state for the search. Needs to be copy'able
    \tparam Action Custom action for the search. Needs to be copy'able
    \tparam Cost Custom Cost type (integer or floating point types)
    \tparam Environment This class needs to provide the custom A* logic. In
        particular, it needs to support the following functions:
      - `Cost admissibleHeuristic(const State& s)`\n
        This function can return 0 if no suitable heuristic is available.

      - `bool isSolution(const State& s)`\n
        Return true if the given state is a goal state.

      - `void getNeighbors(const State& s, std::vector<Neighbor<State, Action,
       int> >& neighbors)`\n
        Fill the list of neighboring state for the given state s.

      - `void onExpandNode(const State& s, int fScore, int gScore)`\n
        This function is called on every expansion and can be used for statistical
    purposes.

      - `void onDiscover(const State& s, int fScore, int gScore)`\n
        This function is called on every node discovery and can be used for
       statistical purposes.

        \tparam StateHasher A class to convert a state to a hash value. Default:
       std::hash<State>
    */
    template <typename State, typename Action, typename Cost, typename Environment,
              typename StateHasher = std::hash<State>>
    class AStarRaw
    {
    public:
        AStarRaw(Environment &environment) : m_env(environment) {}

        bool search(const State &startState,
                    PlanResult<State, Action, Cost> &solution, Cost initialCost = 0)
        {
            solution.states.clear();
            solution.states.push_back(std::make_pair<>(startState, 0));
            solution.actions.clear();
            solution.cost = 0;

            openSet_t openSet;
            std::unordered_map<State, fibHeapHandle_t, StateHasher> stateToHeap;
            std::unordered_set<State, StateHasher> closedSet;
            std::unordered_map<State, std::tuple<State, Action, Cost, Cost>,
                               StateHasher>
                cameFrom;

#ifndef NEW_TIE_BREAKING
            auto handle = openSet.push(Node(startState, m_env.admissibleHeuristic(startState), initialCost, 0));
#else
            auto handle = openSet.push(Node(startState, m_env.admissibleHeuristic(startState)+m_env.computeBias2(startState), initialCost, 0));
#endif
            stateToHeap.insert(std::make_pair<>(startState, handle));
            (*handle).handle = handle;

            std::vector<Neighbor<State, Action, Cost>> neighbors;
            neighbors.reserve(10);

            iteration = 0;
            while (!openSet.empty())
            {
                iteration++;
                Node current = openSet.top();
                m_env.onExpandNode(current.state, current.fScore, current.gScore);

                if (m_env.isSolution(current.state))
                {
                    solution.states.clear();
                    solution.actions.clear();
                    auto iter = cameFrom.find(current.state);
                    while (iter != cameFrom.end())
                    {
                        solution.states.push_back(
                            std::make_pair<>(iter->first, std::get<3>(iter->second)));
                        solution.actions.push_back(std::make_pair<>(
                            std::get<1>(iter->second), std::get<2>(iter->second)));
                        iter = cameFrom.find(std::get<0>(iter->second));
                    }
                    solution.states.push_back(std::make_pair<>(startState, initialCost));
                    std::reverse(solution.states.begin(), solution.states.end());
                    std::reverse(solution.actions.begin(), solution.actions.end());
                    solution.cost = current.gScore;
                    solution.fmin = current.fScore;

                    // std::cout << "Iteration result: " << iteration << std::endl;

                    return true;
                }

                openSet.pop();
                stateToHeap.erase(current.state);
                closedSet.insert(current.state);

                // traverse neighbors
                neighbors.clear();
                m_env.getNeighbors(current.state, neighbors);
                for (const Neighbor<State, Action, Cost> &neighbor : neighbors)
                {
                    if (closedSet.find(neighbor.state) == closedSet.end())
                    {
                        Cost tentative_gScore = current.gScore + neighbor.cost;
                        auto iter = stateToHeap.find(neighbor.state);
                        if (iter == stateToHeap.end())
                        { // Discover a new node
#ifndef NEW_TIE_BREAKING
                            Cost fScore =
                                tentative_gScore + m_env.admissibleHeuristic(neighbor.state);
#else
                            Cost fScore =
                                tentative_gScore + m_env.admissibleHeuristic(neighbor.state)+m_env.computeBias2(neighbor.state);
#endif
                            auto handle =
                                openSet.push(Node(neighbor.state, fScore, tentative_gScore, (node_id++)));
                            (*handle).handle = handle;
                            stateToHeap.insert(std::make_pair<>(neighbor.state, handle));
                            m_env.onDiscover(neighbor.state, fScore, tentative_gScore);
                        }
                        else
                        {
                            auto handle = iter->second;
                            // std::cout << "  this is an old node: " << tentative_gScore << ","
                            // << (*handle).gScore << std::endl;
                            // We found this node before with a better path
                            if (tentative_gScore >= (*handle).gScore)
                            {
                                continue;
                            }

                            // update f and gScore
                            Cost delta = (*handle).gScore - tentative_gScore;
                            (*handle).gScore = tentative_gScore;
                            (*handle).fScore -= delta;
                            openSet.increase(handle);
                            m_env.onDiscover(neighbor.state, (*handle).fScore,
                                             (*handle).gScore);
                        }

                        // Best path for this node so far
                        // TODO: this is not the best way to update "cameFrom", but otherwise
                        // default c'tors of State and Action are required
                        cameFrom.erase(neighbor.state);
                        cameFrom.insert(std::make_pair<>(
                            neighbor.state,
                            std::make_tuple<>(current.state, neighbor.action, neighbor.cost,
                                              tentative_gScore)));
                    }
                }
                if ( iteration >= A_ITERATION_NUM )
                {
                    return false;
                }
            }

            return false;
        }

        int getIterationNum()
        {
            return iteration;
        }

    private:
        struct Node
        {
            Node(const State &state, Cost fScore, Cost gScore, int node_id) : state(state), fScore(fScore), gScore(gScore), node_id(node_id) {}

            bool operator<(const Node &other) const
            {
                // Sort order
                // 1. lowest fScore
                // 2. highest gScore
                // Our heap is a maximum heap, so we invert the comperator function here
                // if (fScore != other.fScore)
                // {
                //     return fScore > other.fScore;
                // }
                // else
                // {
                //     if ( gScore == other.gScore)
                //     {
                //         return node_id > other.node_id;
                //     }
                //     // return gScore < other.gScore;
                //     return gScore > other.gScore;
                // }
                if (fabs(fScore - other.fScore) < COMPARE_EPSION)
                {
                    if (fabs(gScore - other.gScore) < COMPARE_EPSION)
                    {
                        if (node_id == other.node_id)
                        {
                            std::cout << "A Star RAW compare_node: BIG ERROR" << std::endl;
                        }
                        return node_id > other.node_id;
                    }
                    return gScore > other.gScore;
                    // return gScore < other.gScore;
                }
                return fScore > other.fScore;
            }

            friend std::ostream &operator<<(std::ostream &os, const Node &node)
            {
                std::cout << std::fixed << std::setprecision(10);
                os << "state: " << node.state << " fScore: " << node.fScore
                   << " gScore: " << node.gScore << " node_id: " << node.node_id;
                return os;
            }

            State state;
            Cost fScore;
            Cost gScore;
            int node_id = 0;

#ifdef USE_FIBONACCI_HEAP
            typename boost::heap::fibonacci_heap<Node>::handle_type handle;
#else
            typename boost::heap::d_ary_heap<Node, boost::heap::arity<2>, boost::heap::mutable_<true>>::handle_type handle;
#endif
        };

#ifdef USE_FIBONACCI_HEAP
        typedef typename boost::heap::fibonacci_heap<Node> openSet_t;
        typedef typename openSet_t::handle_type fibHeapHandle_t;
#else
        typedef typename boost::heap::d_ary_heap<Node, boost::heap::arity<2>, boost::heap::mutable_<true>> openSet_t;
        typedef typename openSet_t::handle_type fibHeapHandle_t;
#endif

    private:
        Environment &m_env;
        int node_id = 0;
        int iteration = 0;
    };

} // namespace libMultiRobotPlanning
