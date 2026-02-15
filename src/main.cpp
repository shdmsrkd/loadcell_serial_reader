#include "rclcpp/rclcpp.hpp"
#include "loadcell_serial_reader/SerialReceiver.hpp"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<SerialReceiver>("/dev/ttyUSB0", 115200);

    if (!node->openPort()) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Cannot open serial port!");
        return 1;
    }

    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
