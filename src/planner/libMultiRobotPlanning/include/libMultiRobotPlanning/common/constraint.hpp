#pragma once

#include <iostream>
#include <tuple>
#include <boost/functional/hash.hpp>
#include <boost/program_options.hpp>
#include <unordered_set>

namespace libMultiRobotPlanning
{
    struct VertexConstraint
    {
        VertexConstraint(int time, int x, int y, int z) : time(time), x(x), y(y), z(z) {}

        int time;
        int x;
        int y;
        int z;

        bool operator<(const VertexConstraint &other) const
        {
            return std::tie(time, x, y, z) < std::tie(other.time, other.x, other.y, other.z);
        }

        bool operator==(const VertexConstraint &other) const
        {
            return std::tie(time, x, y, z) == std::tie(other.time, other.x, other.y, other.z);
        }

        friend std::ostream &operator<<(std::ostream &os, const VertexConstraint &c)
        {
            return os << "VC(" << c.time << "," << c.x << "," << c.y << "," << c.z << ")";
        }
    };

    struct EdgeConstraint
    {
        EdgeConstraint(int time, int x1, int y1, int z1, int x2, int y2, int z2)
            : time(time), x1(x1), y1(y1), z1(z1), x2(x2), y2(y2), z2(z2) {}

        int time;
        int x1;
        int y1;
        int z1;
        int x2;
        int y2;
        int z2;

        bool operator<(const EdgeConstraint &other) const
        {
            return std::tie(time, x1, y1, z1, x2, y2, z2) <
                   std::tie(other.time, other.x1, other.y1, other.z1, other.x2, other.y2, other.z2);
        }

        bool operator==(const EdgeConstraint &other) const
        {
            return std::tie(time, x1, y1, z1, x2, y2, z2) ==
                   std::tie(other.time, other.x1, other.y1, other.z1, other.x2, other.y2, other.z2);
        }

        friend std::ostream &operator<<(std::ostream &os, const EdgeConstraint &c)
        {
            return os << "EC(" << c.time << "," << c.x1 << "," << c.y1 << "," << c.z1 << ","
                      << c.x2 << "," << c.y2 << "," << c.z2 << ")";
        }
    };
}

using libMultiRobotPlanning::EdgeConstraint;
using libMultiRobotPlanning::VertexConstraint;

namespace std
{
    template <>
    struct hash<VertexConstraint>
    {
        size_t operator()(const VertexConstraint &s) const
        {
            size_t seed = 0;
            boost::hash_combine(seed, s.time);
            boost::hash_combine(seed, s.x);
            boost::hash_combine(seed, s.y);
            boost::hash_combine(seed, s.z);
            return seed;
        }
    };
} // namespace std

namespace std
{
    template <>
    struct hash<EdgeConstraint>
    {
        size_t operator()(const EdgeConstraint &s) const
        {
            size_t seed = 0;
            boost::hash_combine(seed, s.time);
            boost::hash_combine(seed, s.x1);
            boost::hash_combine(seed, s.y1);
            boost::hash_combine(seed, s.z1);
            boost::hash_combine(seed, s.x2);
            boost::hash_combine(seed, s.y2);
            boost::hash_combine(seed, s.z2);
            return seed;
        }
    };
} // namespace std

namespace libMultiRobotPlanning
{
    struct Constraints
    {

        std::unordered_set<VertexConstraint> vertexConstraints;
        std::unordered_set<EdgeConstraint> edgeConstraints;

        void add(const Constraints &other)
        {
            vertexConstraints.insert(other.vertexConstraints.begin(),
                                     other.vertexConstraints.end());
            edgeConstraints.insert(other.edgeConstraints.begin(),
                                   other.edgeConstraints.end());
        }

        bool overlap(const Constraints &other)
        {
            std::vector<VertexConstraint> vertexIntersection;
            std::vector<EdgeConstraint> edgeIntersection;
            std::set_intersection(vertexConstraints.begin(), vertexConstraints.end(),
                                  other.vertexConstraints.begin(),
                                  other.vertexConstraints.end(),
                                  std::back_inserter(vertexIntersection));
            std::set_intersection(edgeConstraints.begin(), edgeConstraints.end(),
                                  other.edgeConstraints.begin(),
                                  other.edgeConstraints.end(),
                                  std::back_inserter(edgeIntersection));
            return !vertexIntersection.empty() || !edgeIntersection.empty();
        }

        friend std::ostream &operator<<(std::ostream &os, const Constraints &c)
        {
            for (const auto &vc : c.vertexConstraints)
            {
                os << vc << std::endl;
            }
            for (const auto &ec : c.edgeConstraints)
            {
                os << ec << std::endl;
            }
            return os;
        }
    };
}
