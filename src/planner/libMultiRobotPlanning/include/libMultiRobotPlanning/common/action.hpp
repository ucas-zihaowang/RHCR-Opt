#pragma once
#include <iostream>

namespace libMultiRobotPlanning
{
    enum class Action
    {
        Up,
        Down,
        Left,
        Right,
        Top,
        Bottom,
        Wait,
    };
}

using libMultiRobotPlanning::Action;

inline std::ostream &operator<<(std::ostream &os, const Action &a)
{
    switch (a)
    {
    case Action::Up:
        os << "Up";
        break;
    case Action::Down:
        os << "Down";
        break;
    case Action::Left:
        os << "Left";
        break;
    case Action::Right:
        os << "Right";
        break;
    case Action::Top:
        os << "Top";
        break;
    case Action::Bottom:
        os << "Bottom";
        break;
    case Action::Wait:
        os << "Wait";
        break;
    }
    return os;
}
