#ifndef SERIAL_COMM_H
#define SERIAL_COMM_H

#include <ros/ros.h>
#include <serial/serial.h>
#include <std_msgs/Bool.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/Vector3.h>
#include <vector>
#include <mutex>
#include <thread>
#include <atomic>

namespace serial_comm {

// 下位机发送包结构（26字节）
#pragma pack(push, 1)
struct DownstreamPacket {
    uint8_t header;      // 帧头 0x10
    uint8_t status;         // 状态标志位
    float yaw;           // 陀螺仪yaw (-180~+180)
    float pitch;         // 陀螺仪pitch
    float roll;          // 陀螺仪roll
    float accel_x;       // 加速度计x (m/s²)
    float accel_y;       // 加速度计y (m/s²)
    float accel_z;       // 加速度计z (m/s²)
};
#pragma pack(pop)

// 上位机发送包结构（10字节）
#pragma pack(push, 1)
struct UpstreamPacket {
    uint8_t header;      // 帧头 0x11
    bool status;         // 状态标志位
    float target_speed;  // 目标速度 (-1.5~1.5 m/s)
    float target_yaw;    // 目标角度
};
#pragma pack(pop)

class SerialComm {
public:
    SerialComm(ros::NodeHandle& nh, ros::NodeHandle& pnh);
    ~SerialComm();
    
    bool init();
    void run();
    
private:
    ros::NodeHandle nh_;
    ros::NodeHandle pnh_;
    
    ros::Publisher imu_pub_;
    ros::Publisher status_pub_;
    ros::Subscriber cmd_sub_;
    
    serial::Serial ser_;
    std::string port_;
    int baudrate_;
    std::atomic<bool> running_;
    std::thread receive_thread_;
    std::mutex serial_mutex_;
    std::vector<uint8_t> rx_buffer_;
    double timeout_ms_;
    
    bool openSerial();
    void closeSerial();
    void receiveLoop();
    bool parsePacket(const std::vector<uint8_t>& data, DownstreamPacket& packet);
    void publishIMUData(const DownstreamPacket& packet);
    bool sendControlCommand(bool status, float target_speed, float target_yaw);
    void cmdCallback(const geometry_msgs::Vector3::ConstPtr& msg);
    bool validatePacket(const DownstreamPacket& packet);
};

} // namespace serial_comm

#endif // SERIAL_COMM_H