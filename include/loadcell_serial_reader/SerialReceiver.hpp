#ifndef SERIAL_RECEIVER_HPP
#define SERIAL_RECEIVER_HPP

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <boost/asio.hpp>
#include <thread>
#include <vector>
#include <mutex>
#include <fstream>

class SerialReceiver : public rclcpp::Node
{
public:
    SerialReceiver(const std::string &port = "/dev/ttyUSB0", unsigned int baud = 115200);
    ~SerialReceiver();

    bool openPort();
    void closePort();

private:
    void readLoop();
    bool parseFrame(const std::vector<uint8_t>& packet,
                                std::vector<int32_t>& right_loadcell,
                                std::vector<int32_t>& left_loadcell);

    std::string port_name_;
    unsigned int baud_rate_;
    boost::asio::io_service io_;
    boost::asio::serial_port serial_;
    std::thread read_thread;
    std::mutex mutex_;
    bool running;

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr SerialReceiver2uiPub;

    std::ofstream csv_file_;
    void initCSVFile();
    void writeToCSV(const std::vector<int32_t>& right_loadcell, const std::vector<int32_t>& left_loadcell);
};

#endif
