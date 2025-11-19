#pragma once

#include <iostream>
#include <boost/functional/hash.hpp>
#include <boost/program_options.hpp>

namespace libMultiRobotPlanning
{
    struct State
    {
        State() {}

        State(double time, double x, double y, double z) : time(time), x(x), y(y), z(z) {}

        State(const State &other)
        {
            time = other.time;
            x = other.x;
            y = other.y;
            z = other.z;
        }

        bool operator==(const State &s) const
        {
            return time == s.time && x == s.x && y == s.y && z == s.z;
        }

        bool operator!=(const State &s) const
        {
            return time != s.time || x != s.x || y != s.y || z != s.z;
        }

        State operator-(const State &s) const
        {
            return {time, x - s.x, y - s.y, z - s.z};
        }

        bool equalExceptTime(const State &s) const { return x == s.x && y == s.y && z == s.z; }

        friend std::ostream &operator<<(std::ostream &os, const State &s)
        {
            return os << s.time << ": (" << s.x << "," << s.y << "," << s.z << ")";
        }

        double time;
        double x;
        double y;
        double z;
    };

    struct Vector
    {
        Vector(double x, double y, double z) : x(x), y(y), z(z) {}
        Vector(const State &s) : x((double)s.x), y((double)s.y), z((double)s.z) {}

        bool operator==(const Vector &v) const
        {
            return x == v.x && y == v.y && z == v.z;
        }

        Vector operator-(const Vector &v) const
        {
            return {x - v.x, y - v.y, z - v.z};
        }

        double norm()
        {
            return sqrt(pow(x, 2) + pow(y, 2) + pow(z, 2));
        }

        void normalize()
        {
            double vector_norm = norm();
            x /= vector_norm;
            y /= vector_norm;
            z /= vector_norm;
        }

        double dot(const Vector &v)
        {
            return x * v.x + y * v.y + z * v.z;
        }

        double min_dist_to_origin(Vector b)
        {
            Vector a = *this;
            double min_dist = norm();

            if (!(a == b))
            {
                double dist = b.norm();
                if (min_dist > dist)
                {
                    min_dist = dist;
                }

                Vector n = b - a;
                n.normalize();
                double a_dot_n = a.dot(n);
                n.x *= a_dot_n;
                n.y *= a_dot_n;
                n.z *= a_dot_n;
                Vector c = a - n;
                dist = c.norm();

                if ((c - a).dot(c - b) < 0 && min_dist > dist)
                {
                    min_dist = dist;
                }
            }
            return min_dist;
        }

        double x;
        double y;
        double z;
    };
}

using libMultiRobotPlanning::State;

namespace std
{
    template <>
    struct hash<State>
    {
        size_t operator()(const State &s) const
        {
            size_t seed = 0;
            boost::hash_combine(seed, s.time);
            boost::hash_combine(seed, s.x);
            boost::hash_combine(seed, s.y);
            boost::hash_combine(seed, s.z);
            return seed;
        }
    };
}
