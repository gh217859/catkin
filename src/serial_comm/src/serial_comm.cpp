#include "serial_comm/serial_comm.h"
#include <ros/ros.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/Vector3Stamped.h>

namespace serial_comm {

SerialComm::SerialComm(ros::NodeHandle& nh, ros::NodeHandle& pnh)
    : nh_(nh)
    , pnh_(pnh)
    , running_(false)
{
    // 读取参数
    pnh_.param<std::string>("port", port_, "/dev/ttyUSB0");
    pnh_.param<int>("baudrate", baudrate_, 115200);
    pnh_.param<double>("timeout_ms", timeout_ms_, 100.0);
}

SerialComm::~SerialComm() {
    running_ = false;
    if (receive_thread_.joinable()) {
        receive_thread_.join();
    }
    closeSerial();
}

bool SerialComm::init() {
    // 初始化ROS发布者
    imu_pub_ = nh_.advertise<sensor_msgs::Imu>("/robot/imu", 10);
    status_pub_ = nh_.advertise<std_msgs::Bool>("/robot/status", 10);
    
    // 初始化ROS订阅者
    cmd_sub_ = nh_.subscribe<geometry_msgs::Vector3>("/robot/cmd", 10, 
                  &SerialComm::cmdCallback, this);
    
    // 打开串口
    if (!openSerial()) {
        ROS_ERROR("Failed to open serial port: %s", port_.c_str());
        return false;
    }
    
    running_ = true;
    receive_thread_ = std::thread(&SerialComm::receiveLoop, this);
    
    ROS_INFO("Serial communication initialized successfully on port: %s", port_.c_str());
    return true;
}

void SerialComm::run() {
    ros::Rate rate(100);  // 100Hz
    while (ros::ok() && running_) {
        ros::spinOnce();
        rate.sleep();
    }
}

bool SerialComm::openSerial() {
    try {
        ser_.setPort(port_);
        ser_.setBaudrate(baudrate_);
        serial::Timeout to = serial::Timeout::simpleTimeout(timeout_ms_);
        ser_.setTimeout(to);
        ser_.open();
        return ser_.isOpen();
    } catch (const std::exception& e) {
        ROS_ERROR("Serial port error: %s", e.what());
        return false;
    }
}

void SerialComm::closeSerial() {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    if (ser_.isOpen()) {
        ser_.close();
    }
}

void SerialComm::receiveLoop() {
    ROS_INFO("Receive thread started");
    
    while (running_ && ros::ok()) {
        std::lock_guard<std::mutex> lock(serial_mutex_);
        
        if (!ser_.isOpen()) {
            ROS_WARN_THROTTLE(5, "Serial port not open, trying to reopen...");
            ser_.open();
            ros::Duration(1.0).sleep();
            continue;
        }
        
        try {
            // 读取所有可用数据
            if (ser_.available() > 0) {
                std::vector<uint8_t> temp_buffer;
                temp_buffer.resize(ser_.available());
                ser_.read(temp_buffer);
                
                // 添加到接收缓冲区
                rx_buffer_.insert(rx_buffer_.end(), temp_buffer.begin(), temp_buffer.end());
                
                // 尝试解析完整的数据包
                DownstreamPacket packet;
                if (parsePacket(rx_buffer_, packet)) {
                    // 验证并发布数据
                    if (validatePacket(packet)) {
                        publishIMUData(packet);
                        
                        // 发布状态
                        std_msgs::Bool status_msg;
                        status_msg.data = packet.status;
                        status_pub_.publish(status_msg);
                        
                        ROS_DEBUG("Received packet: yaw=%.2f, pitch=%.2f, roll=%.2f", 
                                 packet.yaw, packet.pitch, packet.roll);
                    } else {
                        ROS_WARN("Invalid packet received");
                    }
                }
            }
        } catch (const std::exception& e) {
            ROS_ERROR("Receive error: %s", e.what());
        }
        
        // 控制接收频率
        ros::Duration(0.001).sleep();  // 1ms
    }
    
    ROS_INFO("Receive thread stopped");
}

bool SerialComm::parsePacket(const std::vector<uint8_t>& data, DownstreamPacket& packet) {
    // 查找帧头 0x10
    for (size_t i = 0; i < data.size(); i++) {
        if (data[i] == 0x10) {
            // 检查是否有足够的数据（26字节）
            if (data.size() - i >= sizeof(DownstreamPacket)) {
                // 复制数据到结构体
                memcpy(&packet, &data[i], sizeof(DownstreamPacket));
                
                // 删除已处理的数据（包括帧头之前的所有数据）
                rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + i + sizeof(DownstreamPacket));
                
                return true;
            } else {
                // 数据不足，等待更多数据
                break;
            }
        }
    }
    return false;
}

bool SerialComm::validatePacket(const DownstreamPacket& packet) {
    // 验证帧头
    if (packet.header != 0x10) {
        ROS_WARN("Invalid packet header: 0x%02X", packet.header);
        return false;
    }
    
    // 验证数据范围
    if (packet.yaw < -180.0f || packet.yaw > 180.0f) {
        ROS_WARN("Yaw out of range: %.2f", packet.yaw);
        return false;
    }
    
    // 加速度范围验证（可选，一般±20g以内都合理）
    if (std::abs(packet.accel_x) > 30.0f || 
        std::abs(packet.accel_y) > 30.0f || 
        std::abs(packet.accel_z) > 30.0f) {
        ROS_WARN("Acceleration out of range: x=%.2f, y=%.2f, z=%.2f", 
                 packet.accel_x, packet.accel_y, packet.accel_z);
        return false;
    }
    
    return true;
}

void SerialComm::publishIMUData(const DownstreamPacket& packet) {
    sensor_msgs::Imu imu_msg;
    
    // 设置时间戳
    imu_msg.header.stamp = ros::Time::now();
    imu_msg.header.frame_id = "imu_link";
    
    // 陀螺仪数据（单位：rad/s，需要将度转换为弧度）
    imu_msg.angular_velocity.x = packet.pitch * M_PI / 180.0;
    imu_msg.angular_velocity.y = packet.roll * M_PI / 180.0;
    imu_msg.angular_velocity.z = packet.yaw * M_PI / 180.0;
    
    // 加速度计数据（单位：m/s²）
    imu_msg.linear_acceleration.x = packet.accel_x;
    imu_msg.linear_acceleration.y = packet.accel_y;
    imu_msg.linear_acceleration.z = packet.accel_z;
    
    // 如果没有提供协方差，可以设置为-1表示未知
    imu_msg.angular_velocity_covariance[0] = -1;
    imu_msg.linear_acceleration_covariance[0] = -1;
    
    imu_pub_.publish(imu_msg);
}

bool SerialComm::sendControlCommand(bool status, float target_speed, float target_yaw) {
    // 验证数据范围
    if (target_speed < -1.5f || target_speed > 1.5f) {
        ROS_ERROR("Target speed out of range: %.2f (should be -1.5~1.5)", target_speed);
        return false;
    }
    
    // 构建数据包
    UpstreamPacket packet;
    packet.header = 0x11;
    packet.status = status;
    packet.target_speed = target_speed;
    packet.target_yaw = target_yaw;
    
    // 发送数据
    std::lock_guard<std::mutex> lock(serial_mutex_);
    if (ser_.isOpen()) {
        try {
            ser_.write((uint8_t*)&packet, sizeof(UpstreamPacket));
            ROS_DEBUG("Sent command: status=%d, speed=%.2f, yaw=%.2f", 
                     status, target_speed, target_yaw);
            return true;
        } catch (const std::exception& e) {
            ROS_ERROR("Failed to send command: %s", e.what());
            return false;
        }
    } else {
        ROS_ERROR("Serial port not open");
        return false;
    }
}

void SerialComm::cmdCallback(const geometry_msgs::Vector3::ConstPtr& msg) {
    // msg->x: 目标速度
    // msg->y: 目标角度
    // msg->z: 状态标志位（可选，0或1）
    bool status = (msg->z > 0.5f);
    sendControlCommand(status, msg->x, msg->y);
}

} // namespace serial_comm