#include <ros/ros.h>
#include <iostream>
using namespace std;

#include <plan_manage/rhcropt_fsm.h>
using namespace rhcropt;

int main(int argc, char **argv)
{
    ros::init(argc, argv, "rhcropt_node");
    ros::NodeHandle nh("~");

    RHCROptFSM rhcropt_fsm;
    rhcropt_fsm.init(nh);

    ros::spin();
    return 0;
}