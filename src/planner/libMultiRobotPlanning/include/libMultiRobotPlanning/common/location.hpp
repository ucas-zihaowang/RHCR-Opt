#pragma once

#include <iostream>
#include <boost/functional/hash.hpp>
#include <boost/program_options.hpp>

namespace libMultiRobotPlanning
{
    struct Location
    {
        Location(int x, int y, int z) : x(x), y(y), z(z) {}

        int x;
        int y;
        int z;

        bool operator<(const Location &other) const
        {
            return std::tie(x, y, z) < std::tie(other.x, other.y, other.z);
        }

        bool operator==(const Location &other) const
        {
            return std::tie(x, y, z) == std::tie(other.x, other.y, other.z);
        }

        friend std::ostream &operator<<(std::ostream &os, const Location &c)
        {
            return os << "(" << c.x << "," << c.y << "," << c.z << ")";
        }
    };
}

using libMultiRobotPlanning::Location;

namespace std
{
    template <>
    struct hash<Location>
    {
        size_t operator()(const Location &s) const
        {
            size_t seed = 0;
            boost::hash_combine(seed, s.x);
            boost::hash_combine(seed, s.y);
            boost::hash_combine(seed, s.z);
            return seed;
        }
    };
}