#include <ros/ros.h>
#include <std_msgs/Float64MultiArray.h>

#include <Eigen/Eigen>
#include <vector>
using std::vector;


std::vector<double> recv_sum(6,0);

void arrayCallback(const std_msgs::Float64MultiArray::ConstPtr& msg)
 {
    if (msg->data.size() != 6) {
        ROS_WARN("Received array with size %lu (expected 6)", msg->data.size());
        return;
    }
    
    // ROS_INFO("Received array: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]", 
    //         msg->data[0], msg->data[1], msg->data[2],
    //         msg->data[3], msg->data[4], msg->data[5]);

    std::vector<double> recv(6,0);
    for(int i = 0; i < msg->data.size(); i++ )
    {
        recv[i] = msg->data[i];
        recv_sum[i] += msg->data[i];
    }
        
    ROS_INFO("Received array: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]", 
        recv[0], recv[1], recv[2],
        recv[3], recv[4], recv[5]);
    
    ROS_INFO("Received array sum: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]", 
        recv_sum[0], recv_sum[1], recv_sum[2],
        recv_sum[3], recv_sum[4], recv_sum[5]);

}

int main(int argc, char** argv) {
    ros::init(argc, argv, "array_subscriber");
    ros::NodeHandle nh;
    
    ros::Subscriber sub = nh.subscribe("/statistics", 10, arrayCallback);

    ros::spin();
    return 0;
}