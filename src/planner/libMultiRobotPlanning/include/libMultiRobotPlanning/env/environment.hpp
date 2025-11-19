#pragma once

#include <iostream>
#include <vector>
#include <unordered_set>

#include "libMultiRobotPlanning/common/location.hpp"
#include "libMultiRobotPlanning/common/state.hpp"
#include "libMultiRobotPlanning/common/action.hpp"
#include "libMultiRobotPlanning/common/neighbor.hpp"
#include "libMultiRobotPlanning/common/planresult.hpp"
#include "libMultiRobotPlanning/common/conflict.hpp"
#include "libMultiRobotPlanning/common/constraint.hpp"

#include <plan_env/grid_map.h>
#include <iomanip>
#define COMPARE_EPSION 0.0000000001

// #define DEBUG_LPA

namespace libMultiRobotPlanning
{
    class Environment
    {
    public:
        // 构造函数
        Environment(std::vector<Location> starts, std::vector<Location> goals,
                    std::vector<double> quad_size, double grid_size, GridMap::Ptr &grid_map_, int window = 0)
            : m_starts(std::move(starts)), m_goals(std::move(goals)), m_agentIdx(0),
              m_constraints(nullptr), m_lastGoalConstraint(-1), m_highLevelExpanded(0), m_lowLevelExpanded(0),
              m_quad_size(std::move(quad_size)), m_grid_size(grid_size), m_grid_map(grid_map_), window(window) {}

        // 无复制构造函数和赋值
        Environment(const Environment &) = delete;
        Environment &operator=(const Environment &) = delete;

        // 找到最后目标的约束时间
        void setLowLevelContext(size_t agentIdx, const Constraints *constraints);
        void setLastGoalConstraint(int value = -1);
        int getLastGoalConstraint();

        // 计算启发式函数
        double admissibleHeuristic(const State &s);
        double admissibleLPAHeuristic(const State &s);
        // Tie-breaking
        double computeDistance(const State &s);
        double computeDistance2(const State &s);
        double computeLPADistance(const State &s);

        // ECBS的启发式函数
        int focalStateHeuristic(const State &s, int /*gScore*/, const std::vector<PlanResult<State, Action, double>> &solution);
        int focalTransitionHeuristic(
            const State &s1a, const State &s1b, int /*gScoreS1a*/, int /*gScoreS1b*/,
            const std::vector<PlanResult<State, Action, double>> &solution);
        // int focalHeuristic( const std::vector<PlanResult<State, Action, double> >& solution );
        double focalHeuristic(const std::vector<PlanResult<State, Action, double>> &solution);

        // 判断是否到达目标
        bool isSolution(const State &s);
        // 获取邻居结点
        void getNeighbors(const State &s, std::vector<Neighbor<State, Action, double>> &neighbors);
        // 获取LPA邻居结点
        void getLPANeighbors(const State &s, std::vector<Neighbor<State, Action, double>> &neighbors);
        bool stateValidForLPA(const State &s);

        // 获取发生时间最早的冲突
        bool getFirstConflict(const std::vector<PlanResult<State, Action, double>> &solution, Conflict &result);
        // 顶点冲突判断
        bool isVertexConflict(int i, int j, const State &state1, const State &state2);
        // 边冲突判断
        bool isEdgeConflict(int i, int j, const State &state1a, const State &state1b, const State &state2a, const State &state2b);
        // 约束划分
        void createConstraintsFromConflict(const Conflict &conflict, std::map<size_t, Constraints> &constraints);
        // 获取某个无人机, 某个时刻的状态
        State getState(size_t agentIdx, const std::vector<PlanResult<State, Action, double>> &solution, size_t t);
        // 顶点约束判断
        bool stateValid(const State &s);
        // 边约束判断
        bool transitionValid(const State &s1, const State &s2);

        void onExpandHighLevelNode(int /*cost*/);
        void onExpandLowLevelNode(const State & /*s*/, int /*fScore*/, int /*gScore*/);
        int highLevelExpanded();
        int lowLevelExpanded() const;

        int getAgentIdx() { return m_agentIdx; }
        int getWindow() { return window; }

    private:
        std::vector<Location> m_starts;   // 起点
        std::vector<Location> m_goals;    // 终点
        size_t m_agentIdx;                // 当前无人机ID
        const Constraints *m_constraints; // 约束
        int m_lastGoalConstraint;         // 最后约束时刻
        int m_highLevelExpanded;          // 高层迭代数
        int m_lowLevelExpanded;           // 低层迭代数
        std::vector<double> m_quad_size;  // 四旋翼尺寸大小
        double m_grid_size;               // 网格大小
        GridMap::Ptr m_grid_map;          // 网格地图

        int window; // 冲突检测时间窗口[新增]
    };
}
