#include <ros/ros.h>
#include "serial_comm/serial_comm.h"

int main(int argc, char** argv) {
    ros::init(argc, argv, "serial_comm_node");
    ros::NodeHandle nh;
    ros::NodeHandle pnh("~");
    
    serial_comm::SerialComm serial_comm(nh, pnh);
    
    if (!serial_comm.init()) {
        ROS_ERROR("Failed to initialize serial communication");
        return -1;
    }
    
    ROS_INFO("Serial communication node started");
    serial_comm.run();
    
    return 0;
}