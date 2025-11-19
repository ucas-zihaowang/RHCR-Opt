#pragma once

#include <vector>
#include <iostream>
using namespace std;

namespace libMultiRobotPlanning
{

    /*! \brief Represents the path for an agent

        This class is used to store the result of a planner for a single agent.
        It has both the ordered list of states that need to be traversed as well as
       the ordered
        list of actions together with their respective costs

        \tparam State Custom state for the search. Needs to be copy'able
        \tparam Action Custom action for the search. Needs to be copy'able
        \tparam Cost Custom Cost type (integer or floating point types)
    */
    template <typename State, typename Action, typename Cost>
    struct PlanResult
    {
        //! states and their gScore
        std::vector<std::pair<State, Cost>> states;
        //! actions and their cost
        std::vector<std::pair<Action, Cost>> actions;
        //! actual cost of the result
        Cost cost;
        //! lower bound of the cost (for suboptimal solvers)
        Cost fmin;

        friend std::ostream &operator<<(std::ostream &os, const PlanResult &res)
        {
            os << "PlanResult Cost: " << res.cost << " States Num: " << res.states.size() << " Actions Num: " << res.actions.size() << std::endl;
            for( const auto it: res.states )
            {
                os << (it.first) << std::endl;
            }
            return os;
        }

        void printPlanResult()
        {
            std::cout << "PlanResult Cost: " << cost << " States Num: " << states.size() << " Actions Num: " << actions.size();
            for (int i = 0; i < states.size(); i++)
            {
                std::cout << states[i].first << " " << states[i].second << std::endl;
            }
            for (int i = 0; i < actions.size(); i++)
            {
                std::cout << actions[i].first << " " << actions[i].second << std::endl;
            }
        }
    };

} // namespace libMultiRobotPlanning
