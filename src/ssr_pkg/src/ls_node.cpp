#include <ros/ros.h>
#include <std_msgs/String.h>

int main(int argc, char *argv[])
{
    ros::init(argc,argv,"ls_node");
    printf("激光雷达启动\n");

    ros::NodeHandle nh;
    ros::Publisher pub=nh.advertise<std_msgs::String>("package",10);

    ros::Rate loop_rate(10);

    while(ros::ok()){
        printf("开始发送数据\n");
        std_msgs::String msg;
        msg.data = "数据";
        pub.publish(msg);
        loop_rate.sleep();
    }
    return 0;
}
