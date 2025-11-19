#pragma once
#include <iostream>

namespace libMultiRobotPlanning
{
    struct Conflict
    {
        enum Type
        {
            Vertex,
            Edge,
        };

        int time;
        size_t agent1;
        size_t agent2;
        Type type;

        int x1;
        int y1;
        int z1;
        int x1_2; // state1b.x
        int y1_2;
        int z1_2;

        int x2;
        int y2;
        int z2;
        int x2_2; // state2b.x
        int y2_2;
        int z2_2;

        friend std::ostream &operator<<(std::ostream &os, const Conflict &c)
        {
            switch (c.type)
            {
            case Vertex:
                return os << c.time << ": (" << c.agent1 << "," << c.agent2
                          << "): Vertex(" << c.x1 << "," << c.y1 << "," << c.z1 << ")";
            case Edge:
                return os << c.time << ": (" << c.agent1 << "," << c.agent2
                          << "): Edge(" << c.x1 << "," << c.y1 << "," << c.z1 << ","
                          << c.x1_2 << "," << c.y1_2 << "," << c.z1_2 << ","
                          << c.x2 << "," << c.y2 << "," << c.z2 << ","
                          << c.x2_2 << "," << c.y2_2 << "," << c.z2_2 << ")";
            }
            return os;
        }
    };
}
