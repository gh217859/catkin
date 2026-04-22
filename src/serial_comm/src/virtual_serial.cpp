#include <iostream>
#include <iomanip>      // 添加这个头文件 - 提供 setw, setprecision, fixed
#include <cstring>
#include <cmath>
#include <random>
#include <chrono>
#include <thread>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <signal.h>
#include <sys/ioctl.h>   // 提供 ioctl 函数

// 数据包结构定义
#pragma pack(push, 1)

// 下位机发送包（26字节）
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

// 上位机发送包（10字节）
struct UpstreamPacket {
    uint8_t header;      // 帧头 0x11
    bool status;         // 状态标志位
    float target_speed;  // 目标速度 (-1.5~1.5 m/s)
    float target_yaw;    // 目标角度（累计角度，角度制）
};

#pragma pack(pop)

class VirtualSimulator {
private:
    int fd;
    std::string port_name;
    bool running;
    std::random_device rd;
    std::mt19937 gen;
    
    // 随机数分布
    std::uniform_real_distribution<float> yaw_dist{-180.0f, 180.0f};
    std::uniform_real_distribution<float> angle_dist{-90.0f, 90.0f};
    std::uniform_real_distribution<float> accel_dist{-2.0f, 2.0f};
    
public:
    VirtualSimulator(const std::string& port) 
        : fd(-1), port_name(port), running(true), gen(rd()) {}
    
    ~VirtualSimulator() {
        if (fd != -1) {
            close(fd);
        }
    }
    
    // 打开串口
    bool open() {
        fd = ::open(port_name.c_str(), O_RDWR | O_NOCTTY);
        
        if (fd == -1) {
            std::cerr << "Failed to open port: " << port_name << std::endl;
            std::cerr << "Make sure to create virtual serial port first:" << std::endl;
            std::cerr << "  sudo socat -d -d pty,raw,echo=0,link=/tmp/ttyV0 pty,raw,echo=0,link=/tmp/ttyV1" << std::endl;
            return false;
        }
        
        // 配置串口
        struct termios options;
        tcgetattr(fd, &options);
        
        // 设置波特率115200
        cfsetispeed(&options, B115200);
        cfsetospeed(&options, B115200);
        
        // 8位数据，1位停止位，无奇偶校验
        options.c_cflag |= (CLOCAL | CREAD);
        options.c_cflag &= ~PARENB;  // 无奇偶校验
        options.c_cflag &= ~CSTOPB;  // 1位停止位
        options.c_cflag &= ~CSIZE;
        options.c_cflag |= CS8;      // 8位数据
        options.c_cflag &= ~CRTSCTS; // 无硬件流控
        
        // 原始输入模式
        options.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
        options.c_iflag &= ~(IXON | IXOFF | IXANY);
        options.c_iflag &= ~(INLCR | ICRNL | IGNCR);
        options.c_oflag &= ~OPOST;
        
        // 设置超时
        options.c_cc[VMIN] = 0;
        options.c_cc[VTIME] = 10;
        
        tcsetattr(fd, TCSANOW, &options);
        
        std::cout << "✓ Virtual serial port opened: " << port_name << std::endl;
        return true;
    }
    
    // 创建下位机数据包
    DownstreamPacket createDownstreamPacket() {
        DownstreamPacket packet;
        packet.status = 1;
        packet.header = 0x10;
        packet.status = true;
        packet.yaw = yaw_dist(gen);
        packet.pitch = angle_dist(gen);
        packet.roll = angle_dist(gen);
        packet.accel_x = accel_dist(gen);
        packet.accel_y = accel_dist(gen);
        packet.accel_z = accel_dist(gen);
        return packet;
    }
    
    // 发送下位机数据包
    bool sendDownstreamPacket() {
        DownstreamPacket packet = createDownstreamPacket();
        
        ssize_t bytes_written = write(fd, &packet, sizeof(DownstreamPacket));
        
        if (bytes_written == sizeof(DownstreamPacket)) {
            std::cout << "📤 Sent [" << std::setw(2) << bytes_written << " bytes] ";
            std::cout << "header=0x" << std::hex << (int)packet.header << std::dec << " ";
            std::cout << "yaw=" << std::fixed << std::setprecision(2) << packet.yaw << "° ";
            std::cout << "pitch=" << packet.pitch << "° ";
            std::cout << "roll=" << packet.roll << "° ";
            std::cout << "accel=(" << packet.accel_x << ", " << packet.accel_y << ", " << packet.accel_z << ") m/s²";
            std::cout << std::endl;
            return true;
        } else {
            std::cerr << "Failed to send packet, wrote " << bytes_written << " bytes" << std::endl;
            return false;
        }
    }
    
    // 接收上位机命令包
    bool receiveUpstreamPacket(UpstreamPacket& packet) {
        // 检查是否有数据可读
        int bytes_available = 0;
        ioctl(fd, FIONREAD, &bytes_available);
        
        if (bytes_available >= sizeof(UpstreamPacket)) {
            ssize_t bytes_read = read(fd, &packet, sizeof(UpstreamPacket));
            
            if (bytes_read == sizeof(UpstreamPacket)) {
                if (packet.header == 0x11) {
                    std::cout << "📥 Received [" << bytes_read << " bytes] ";
                    std::cout << "header=0x" << std::hex << (int)packet.header << std::dec << " ";
                    std::cout << "status=" << (packet.status ? "true" : "false") << " ";
                    std::cout << "speed=" << std::fixed << std::setprecision(3) << packet.target_speed << " m/s ";
                    std::cout << "yaw=" << packet.target_yaw << "°";
                    std::cout << std::endl;
                    return true;
                } else {
                    std::cout << "⚠ Unknown header: 0x" << std::hex << (int)packet.header << std::dec << std::endl;
                }
            }
        }
        return false;
    }
    
    // 运行模拟器
    void run() {
        if (!open()) {
            return;
        }
        
        std::cout << "\n=== Virtual Serial Simulator Started ===" << std::endl;
        std::cout << "Simulating downstream device (sensor)" << std::endl;
        std::cout << "Sending 26-byte packets at 10Hz" << std::endl;
        std::cout << "Waiting for 10-byte upstream commands..." << std::endl;
        std::cout << "Press Ctrl+C to stop\n" << std::endl;
        
        auto last_send = std::chrono::steady_clock::now();
        const auto send_interval = std::chrono::milliseconds(100); // 10Hz
        
        while (running) {
            auto now = std::chrono::steady_clock::now();
            
            // 定时发送下位机数据（10Hz）
            if (now - last_send >= send_interval) {
                sendDownstreamPacket();
                last_send = now;
            }
            
            // 接收上位机命令
            UpstreamPacket cmd;
            if (receiveUpstreamPacket(cmd)) {
                // 验证命令范围
                if (cmd.target_speed < -1.5f || cmd.target_speed > 1.5f) {
                    std::cout << "⚠ Speed out of range: " << cmd.target_speed << " (should be -1.5~1.5)" << std::endl;
                }
            }
            
            // 短暂休眠避免CPU占用过高
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    
    void stop() {
        running = false;
    }
};

// 信号处理
VirtualSimulator* g_simulator = nullptr;

void signalHandler(int signum) {
    std::cout << "\n\n⚠ Interrupt signal received (" << signum << ")" << std::endl;
    if (g_simulator) {
        g_simulator->stop();
    }
}

// 打印使用说明
void printUsage(const char* program_name) {
    std::cout << "Usage: " << program_name << " [port_name]" << std::endl;
    std::cout << "\nExamples:" << std::endl;
    std::cout << "  " << program_name << " /tmp/ttyV0    # Use virtual port" << std::endl;
    std::cout << "  " << program_name << " /dev/ttyUSB0  # Use real USB port" << std::endl;
    std::cout << "\nTo create virtual serial ports (using socat):" << std::endl;
    std::cout << "  sudo socat -d -d pty,raw,echo=0,link=/tmp/ttyV0 pty,raw,echo=0,link=/tmp/ttyV1" << std::endl;
    std::cout << "\nThen run:" << std::endl;
    std::cout << "  Terminal 1: " << program_name << " /tmp/ttyV0" << std::endl;
    std::cout << "  Terminal 2: ./test_serial_comm /tmp/ttyV1" << std::endl;
}

int main(int argc, char* argv[]) {
    std::string port_name = "/tmp/ttyV0";  // 默认端口
    
    if (argc >= 2) {
        port_name = argv[1];
    }
    
    if (argc > 1 && (std::string(argv[1]) == "-h" || std::string(argv[1]) == "--help")) {
        printUsage(argv[0]);
        return 0;
    }
    
    std::cout << "=== C++ Virtual Serial Simulator ===" << std::endl;
    std::cout << "Port: " << port_name << std::endl;
    
    VirtualSimulator simulator(port_name);
    g_simulator = &simulator;
    
    // 注册信号处理
    signal(SIGINT, signalHandler);
    
    try {
        simulator.run();
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }
    
    std::cout << "\nSimulator stopped." << std::endl;
    return 0;
}