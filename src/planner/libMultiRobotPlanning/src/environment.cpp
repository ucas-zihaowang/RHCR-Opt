

#include "libMultiRobotPlanning/env/environment.hpp"

// #define USE_REPLAN_METHOD

namespace libMultiRobotPlanning
{
    // find last goal constraint!
    void Environment::setLowLevelContext(size_t agentIdx, const Constraints *constraints)
    {
        assert(constraints);
        m_agentIdx = agentIdx;
        m_constraints = constraints;
        m_lastGoalConstraint = -1; // the time of  last goal constraint
        for (const auto &vc : constraints->vertexConstraints)
        {
            if (vc.x == m_goals[m_agentIdx].x && vc.y == m_goals[m_agentIdx].y && vc.z == m_goals[m_agentIdx].z)
            {
                m_lastGoalConstraint = std::max(m_lastGoalConstraint, vc.time);
            }
        }
        
        for (const auto &ec : constraints->edgeConstraints)
        {
            if (ec.x1 == m_goals[m_agentIdx].x && ec.y1 == m_goals[m_agentIdx].y && ec.z1 == m_goals[m_agentIdx].z)
            {
                m_lastGoalConstraint = std::max(m_lastGoalConstraint, ec.time + 1);
            }
            if (ec.x2 == m_goals[m_agentIdx].x && ec.y2 == m_goals[m_agentIdx].y && ec.z2 == m_goals[m_agentIdx].z)
            {
                m_lastGoalConstraint = std::max(m_lastGoalConstraint, ec.time + 1);
            }
        }
        // std::cout << "setLowLevelContext m_lastGoalConstraint: " << m_lastGoalConstraint << std::endl;
    }

    void Environment::setLastGoalConstraint(int value)
    {
        m_lastGoalConstraint = value;
    }

    int Environment::getLastGoalConstraint()
    {
        return m_lastGoalConstraint;
    }

    // add heuristic function t 这个启发式函数没有考虑障碍物.
    double Environment::admissibleHeuristic(const State &s)
    {
        double d = computeDistance(s);
        // double d = 0;

        return std::abs(s.x - m_goals[m_agentIdx].x) +
               std::abs(s.y - m_goals[m_agentIdx].y) +
               std::abs(s.z - m_goals[m_agentIdx].z) + 0.000001 * d; // must smaller than 1e-6, otherwise not mean.
    }

    double Environment::admissibleLPAHeuristic(const State &s)
    {
        return std::abs(s.x - m_goals[m_agentIdx].x) +
               std::abs(s.y - m_goals[m_agentIdx].y) +
               std::abs(s.z - m_goals[m_agentIdx].z);
    }

    // implement tie breaker  distance=norm(cross(v1-v2,pt-v2))/norm(v1-v2)
    double Environment::computeDistance(const State &s)
    {
        Eigen::Vector3d v1(m_starts[m_agentIdx].x, m_starts[m_agentIdx].y, m_starts[m_agentIdx].z);
        Eigen::Vector3d v2(m_goals[m_agentIdx].x, m_goals[m_agentIdx].y, m_goals[m_agentIdx].z);

        Eigen::Vector3d pt(s.x, s.y, s.z);
        Eigen::Vector3d v12 = v1 - v2;
        Eigen::Vector3d pv2 = pt - v2;
        double distance = (v12.cross(pv2)).norm() / v12.norm();

        return distance;
    }

    // implement new tie breaker  
    double Environment::computeDistance2(const State &s)
    {
        Eigen::Vector3d v1(m_starts[m_agentIdx].x, m_starts[m_agentIdx].y, m_starts[m_agentIdx].z);
        Eigen::Vector3d v2(m_goals[m_agentIdx].x, m_goals[m_agentIdx].y, m_goals[m_agentIdx].z);

        Eigen::Vector3d pt(s.x, s.y, s.z);

        Eigen::Vector3d v12 = v1 - v2;
        Eigen::Vector3d pv2 = pt - v2;

        Eigen::Vector3d up(0,0,1);

        double distance = (v12.cross(pv2)).dot(up);
        double bias = 0.000001;
        if ( distance < 0 )
            return bias;
        else
            return 0;

        // return distance;
    }



    // implement tie breaker  distance=norm(cross(v1-v2,pt-v2))/norm(v1-v2)
    double Environment::computeLPADistance(const State &s)
    {
        Eigen::Vector3d v1(m_starts[m_agentIdx].x, m_starts[m_agentIdx].y, m_starts[m_agentIdx].z);
        Eigen::Vector3d v2(m_goals[m_agentIdx].x, m_goals[m_agentIdx].y, m_goals[m_agentIdx].z);

        Eigen::Vector3d pt(s.x, s.y, s.z);
        Eigen::Vector3d v12 = v1 - v2;
        Eigen::Vector3d pv2 = pt - v2;
        double distance = (v12.cross(pv2)).norm() / v12.norm();

        // distance = 0;

        return 0.000001 * distance;
    }

    // low-level
    // int Environment::focalStateHeuristic(
    //     const State& s, int /*gScore*/,
    //     const std::vector<PlanResult<State, Action, double> >& solution)
    // {
    //     int numConflicts = 0;
    //     for (size_t i = 0; i < solution.size(); ++i) {
    //         if (i != m_agentIdx && !solution[i].states.empty()) {
    //             State state2 = getState(i, solution, s.time);
    //             if (s.equalExceptTime(state2)) {
    //                 ++numConflicts;
    //             }
    //         }
    //     }
    //     return numConflicts;
    // }

    // low-level, get numConflict(equal state) from given solution; distance-to-go
    int Environment::focalStateHeuristic(
        const State &s, int /*gScore*/,
        const std::vector<PlanResult<State, Action, double>> &solution)
    {
        int numConflicts = 0;
        for (size_t i = 0; i < solution.size(); ++i)
        {
            if (i != m_agentIdx && !solution[i].states.empty())
            {
                State state2 = getState(i, solution, s.time);
                if (isVertexConflict(m_agentIdx, i, s, state2))
                {
                    ++numConflicts;
                }
            }
        }
        return numConflicts;
    }

    // // low-level
    // int Environment::focalTransitionHeuristic(
    //     const State& s1a, const State& s1b, int /*gScoreS1a*/, int /*gScoreS1b*/,
    //     const std::vector<PlanResult<State, Action, double> >& solution)
    // {
    //     int numConflicts = 0;
    //     for (size_t i = 0; i < solution.size(); ++i) {
    //         if (i != m_agentIdx && !solution[i].states.empty()) {
    //             State s2a = getState(i, solution, s1a.time);
    //             State s2b = getState(i, solution, s1b.time);
    //             if (s1a.equalExceptTime(s2b) && s1b.equalExceptTime(s2a)) {
    //                 ++numConflicts;
    //             }
    //         }
    //     }
    //     return numConflicts;
    // }

    // low-level, get numConflict(s1a <-> s1b) from given solution
    int Environment::focalTransitionHeuristic(
        const State &s1a, const State &s1b, int /*gScoreS1a*/, int /*gScoreS1b*/,
        const std::vector<PlanResult<State, Action, double>> &solution)
    {
        int numConflicts = 0;
        for (size_t i = 0; i < solution.size(); ++i)
        {
            if (i != m_agentIdx && !solution[i].states.empty())
            {
                State s2a = getState(i, solution, s1a.time);
                State s2b = getState(i, solution, s1b.time);
                if (isEdgeConflict(m_agentIdx, i, s1a, s1b, s2a, s2b))
                {
                    ++numConflicts;
                }
            }
        }
        return numConflicts;
    }

    // Count all conflicts
    // int Environment::focalHeuristic( const std::vector<PlanResult<State, Action, double> >& solution )
    // {
    //     int numConflicts = 0;

    //     int max_t = 0;
    //     for (const auto& sol : solution) {
    //         max_t = std::max<int>(max_t, sol.states.size() - 1);
    //     }

    //     for (int t = 0; t < max_t; ++t) {
    //         // check drive-drive vertex collisions
    //         for (size_t i = 0; i < solution.size(); ++i) {
    //             State state1 = getState(i, solution, t);
    //             for (size_t j = i + 1; j < solution.size(); ++j) {
    //                 State state2 = getState(j, solution, t);
    //                 if (state1.equalExceptTime(state2)) {
    //                     ++numConflicts;
    //                 }
    //             }
    //         }
    //         // drive-drive edge (swap)
    //         for (size_t i = 0; i < solution.size(); ++i) {
    //             State state1a = getState(i, solution, t);
    //             State state1b = getState(i, solution, t + 1);
    //             for (size_t j = i + 1; j < solution.size(); ++j) {
    //                 State state2a = getState(j, solution, t);
    //                 State state2b = getState(j, solution, t + 1);
    //                 if (state1a.equalExceptTime(state2b) &&
    //                         state1b.equalExceptTime(state2a)) {
    //                     ++numConflicts;
    //                 }
    //             }
    //         }
    //     }
    //     return numConflicts;
    // }

    // Count all conflicts
    double Environment::focalHeuristic(const std::vector<PlanResult<State, Action, double>> &solution)
    {
        double numConflicts = 0.0;

        int max_t = 0;
        for (const auto &sol : solution)
        {
            max_t = std::max<int>(max_t, sol.states.size() - 1);
        }

        for (int t = 0; t < max_t; ++t)
        {
            // check drive-drive vertex collisions
            for (size_t i = 0; i < solution.size(); ++i)
            {
                State state1 = getState(i, solution, t);
                for (size_t j = i + 1; j < solution.size(); ++j)
                {
                    State state2 = getState(j, solution, t);
                    if (isVertexConflict(i, j, state1, state2))
                    {
                        ++numConflicts;
                    }
                }
            }
            // drive-drive edge (swap)
            for (size_t i = 0; i < solution.size(); ++i)
            {
                State state1a = getState(i, solution, t);
                State state1b = getState(i, solution, t + 1);
                for (size_t j = i + 1; j < solution.size(); ++j)
                {
                    State state2a = getState(j, solution, t);
                    State state2b = getState(j, solution, t + 1);
                    if (isEdgeConflict(i, j, state1a, state1b, state2a, state2b))
                    {
                        ++numConflicts;
                    }
                }
            }
        }
        return numConflicts;
    }

    // 判断是否到达目标
    bool Environment::isSolution(const State &s)
    {
        return s.x == m_goals[m_agentIdx].x && s.y == m_goals[m_agentIdx].y && s.z == m_goals[m_agentIdx].z &&
               s.time > m_lastGoalConstraint;
    }

    // 获取邻居结点
    void Environment::getNeighbors(const State &s,
                                   std::vector<Neighbor<State, Action, double>> &neighbors)
    {
        neighbors.clear();
        {
            State n(s.time + 1, s.x, s.y, s.z);
            if (stateValid(n) && transitionValid(s, n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Wait, 1));
            }
        }
        {
            State n(s.time + 1, s.x - 1, s.y, s.z);
            if (stateValid(n) && transitionValid(s, n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Left, 1));
            }
        }
        {
            State n(s.time + 1, s.x + 1, s.y, s.z);
            if (stateValid(n) && transitionValid(s, n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Right, 1));
            }
        }
        {
            State n(s.time + 1, s.x, s.y + 1, s.z);
            if (stateValid(n) && transitionValid(s, n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Up, 1));
            }
        }
        {
            State n(s.time + 1, s.x, s.y - 1, s.z);
            if (stateValid(n) && transitionValid(s, n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Down, 1));
            }
        }
        {
            State n(s.time + 1, s.x, s.y, s.z + 1);
            if (stateValid(n) && transitionValid(s, n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Top, 1));
            }
        }
        {
            State n(s.time + 1, s.x, s.y, s.z - 1);
            if (stateValid(n) && transitionValid(s, n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Bottom, 1));
            }
        }
    }

    void Environment::getLPANeighbors(const State &s, std::vector<Neighbor<State, Action, double>> &neighbors)
    {
        neighbors.clear();
        {
            State n(s.time + 1, s.x, s.y, s.z);
            if (stateValidForLPA(n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Wait, 1));
            }
        }
        {
            State n(s.time + 1, s.x - 1, s.y, s.z);
            if (stateValidForLPA(n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Left, 1));
            }
        }
        {
            State n(s.time + 1, s.x + 1, s.y, s.z);
            if (stateValidForLPA(n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Right, 1));
            }
        }
        {
            State n(s.time + 1, s.x, s.y + 1, s.z);
            if (stateValidForLPA(n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Up, 1));
            }
        }
        {
            State n(s.time + 1, s.x, s.y - 1, s.z);
            if (stateValidForLPA(n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Down, 1));
            }
        }
        {
            State n(s.time + 1, s.x, s.y, s.z + 1);
            if (stateValidForLPA(n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Top, 1));
            }
        }
        {
            State n(s.time + 1, s.x, s.y, s.z - 1);
            if (stateValidForLPA(n))
            {
                neighbors.emplace_back(
                    Neighbor<State, Action, double>(n, Action::Bottom, 1));
            }
        }
    }

    // 检测时间最早发生的冲突
    bool Environment::getFirstConflict(
        const std::vector<PlanResult<State, Action, double>> &solution,
        Conflict &result)
    {
        int max_t = 0;
        for (const auto &sol : solution)
        {
            max_t = std::max<int>(max_t, sol.states.size() - 1);
        }

        // 修改时间检测窗口
        if (window != 0 && window < max_t)
        {
            // std::cout << "adjust time window to check conflict " << window << " " << max_t << std::endl; 
            max_t = window;
            
        }

        for (int t = 0; t < max_t; ++t)
        {
            // check drive-drive vertex collisions
            for (size_t i = 0; i < solution.size(); ++i)
            {
#ifdef USE_REPLAN_METHOD     
                if ( t >= solution[i].states.size() )
                    continue;
#endif
                State state1 = getState(i, solution, t);
                for (size_t j = i + 1; j < solution.size(); ++j)
                {
#ifdef USE_REPLAN_METHOD     
                    if ( t >= solution[j].states.size() )
                        continue;
#endif
                    State state2 = getState(j, solution, t);
                    if (isVertexConflict(i, j, state1, state2))
                    {
                        result.time = t;
                        result.agent1 = i;
                        result.agent2 = j;
                        result.type = Conflict::Vertex;
                        result.x1 = state1.x;
                        result.y1 = state1.y;
                        result.z1 = state1.z;
                        result.x2 = state2.x;
                        result.y2 = state2.y;
                        result.z2 = state2.z;
                        return true;
                    }
                }
            }
            // drive-drive edge (swap)
            for (size_t i = 0; i < solution.size(); ++i)
            {
#ifdef USE_REPLAN_METHOD     
                if ( t >= solution[i].states.size() -1 )
                    continue;
#endif
                State state1a = getState(i, solution, t);
                State state1b = getState(i, solution, t + 1);
                for (size_t j = i + 1; j < solution.size(); ++j)
                {
#ifdef USE_REPLAN_METHOD     
                    if ( t >= solution[j].states.size() - 1 )
                        continue;
#endif
                    State state2a = getState(j, solution, t);
                    State state2b = getState(j, solution, t + 1);

                    if (isEdgeConflict(i, j, state1a, state1b, state2a, state2b))
                    {
                        result.time = t;
                        result.agent1 = i;
                        result.agent2 = j;
                        result.type = Conflict::Edge;
                        result.x1 = state1a.x;
                        result.y1 = state1a.y;
                        result.z1 = state1a.z;
                        result.x1_2 = state1b.x;
                        result.y1_2 = state1b.y;
                        result.z1_2 = state1b.z;
                        result.x2 = state2a.x;
                        result.y2 = state2a.y;
                        result.z2 = state2a.z;
                        result.x2_2 = state2b.x;
                        result.y2_2 = state2b.y;
                        result.z2_2 = state2b.z;
                        return true;
                    }
                }
            }
        }
        return false;
    }

    // 顶点冲突判断
    bool Environment::isVertexConflict(int i, int j, const State &state1, const State &state2)
    {
        if (m_quad_size[i] + m_quad_size[j] < m_grid_size)
        {
            return state1.equalExceptTime(state2);
        }
        else
        {
            Vector v(state2 - state1);
            return v.norm() * m_grid_size < m_quad_size[i] + m_quad_size[j];
        }
    }

    // 边冲突判断
    bool Environment::isEdgeConflict(int i, int j, const State &state1a, const State &state1b,
                                     const State &state2a, const State &state2b)
    {
        if (m_quad_size[i] + m_quad_size[j] < m_grid_size * 0.5)
        {
            return state1a.equalExceptTime(state2b) && state1b.equalExceptTime(state2a);
        }
        else
        {
            Vector a(state2a - state1a);
            Vector b(state2b - state1b);
            double min_dist = a.min_dist_to_origin(b);
            return min_dist * m_grid_size <= m_quad_size[i] + m_quad_size[j];
        }
    }

    // 从冲突中划分约束
    void Environment::createConstraintsFromConflict(
        const Conflict &conflict, std::map<size_t, Constraints> &constraints)
    {
        if (conflict.type == Conflict::Vertex)
        {
            Constraints c1, c2;
            c1.vertexConstraints.emplace(
                VertexConstraint(conflict.time, conflict.x1, conflict.y1, conflict.z1));
            c2.vertexConstraints.emplace(
                VertexConstraint(conflict.time, conflict.x2, conflict.y2, conflict.z2));
            constraints[conflict.agent1] = c1;
            constraints[conflict.agent2] = c2;
        }
        else if (conflict.type == Conflict::Edge)
        {
            Constraints c1, c2;
            c1.edgeConstraints.emplace(EdgeConstraint(
                conflict.time, conflict.x1, conflict.y1, conflict.z1, conflict.x1_2, conflict.y1_2, conflict.z1_2));
            c2.edgeConstraints.emplace(EdgeConstraint(
                conflict.time, conflict.x2, conflict.y2, conflict.z2, conflict.x2_2, conflict.y2_2, conflict.z2_2));
            constraints[conflict.agent1] = c1;
            constraints[conflict.agent2] = c2;
        }
    }

    // 获取agentIdx, 时间为t的状态
    State Environment::getState(size_t agentIdx,
                                const std::vector<PlanResult<State, Action, double>> &solution,
                                size_t t)
    {
        assert(agentIdx < solution.size());
        if (t < solution[agentIdx].states.size())
        {
            return solution[agentIdx].states[t].first;
        }
        assert(!solution[agentIdx].states.empty());
        return solution[agentIdx].states.back().first;
    }

    // 检测当前状态是否合法
    bool Environment::stateValid(const State &s)
    {
        assert(m_constraints);
        const auto &con = m_constraints->vertexConstraints;
        Eigen::Vector3d pos;
        m_grid_map->indexToPos(Eigen::Vector3i(s.x, s.y, s.z), pos);

        // O(1) time complexity to determine whether the traversed node is occupied
        return !m_grid_map->getInflateOccupancy(pos) &&
               con.find(VertexConstraint(s.time, s.x, s.y, s.z)) == con.end();
    }

    // 检测当前状态是否合法
    bool Environment::stateValidForLPA(const State &s)
    {
        Eigen::Vector3d pos;
        m_grid_map->indexToPos(Eigen::Vector3i(s.x, s.y, s.z), pos);
        return !m_grid_map->getInflateOccupancy(pos);
    }

    // 检测当前状态到前往的下一个状态是否合法
    bool Environment::transitionValid(const State &s1, const State &s2)
    {
        assert(m_constraints);
        const auto &con = m_constraints->edgeConstraints;
        return con.find(EdgeConstraint(s1.time, s1.x, s1.y, s1.z, s2.x, s2.y, s2.z)) ==
               con.end();
    }

    void Environment::onExpandHighLevelNode(int /*cost*/)
    {
        m_highLevelExpanded++;
    }
    void Environment::onExpandLowLevelNode(const State & /*s*/, int /*fScore*/, int /*gScore*/)
    {
        m_lowLevelExpanded++;
    }
    int Environment::highLevelExpanded() { return m_highLevelExpanded; }
    int Environment::lowLevelExpanded() const { return m_lowLevelExpanded; }

}