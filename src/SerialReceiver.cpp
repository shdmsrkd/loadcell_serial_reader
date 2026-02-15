#include "loadcell_serial_reader/SerialReceiver.hpp"
#include <chrono>
#include <sstream>
#include <thread>
#include <iomanip>

SerialReceiver::SerialReceiver(const std::string &port, unsigned int baud)
: Node("serial_receiver"), port_name_(port), baud_rate_(baud), serial_(io_), running(false)
{
    SerialReceiver2uiPub = this->create_publisher<std_msgs::msg::String>("SerialReciver2ui", 50);
    initCSVFile();
}

SerialReceiver::~SerialReceiver()
{
    closePort();
    if (csv_file_.is_open()) {
        csv_file_.close();
    }
}

bool SerialReceiver::openPort()
{
    boost::system::error_code ec;

    serial_.open(port_name_, ec);
    if (ec) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open port %s", port_name_.c_str());
        return false;
    }

    serial_.set_option(boost::asio::serial_port_base::baud_rate(baud_rate_));
    serial_.set_option(boost::asio::serial_port_base::character_size(8));
    serial_.set_option(boost::asio::serial_port_base::parity(boost::asio::serial_port_base::parity::none));
    serial_.set_option(boost::asio::serial_port_base::stop_bits(boost::asio::serial_port_base::stop_bits::one));
    serial_.set_option(boost::asio::serial_port_base::flow_control(boost::asio::serial_port_base::flow_control::none));

    running = true;
    read_thread = std::thread(&SerialReceiver::readLoop, this);

    RCLCPP_INFO(this->get_logger(), "Serial port opened successfully: %s", port_name_.c_str());
    return true;
}

void SerialReceiver::closePort()
{
    running = false;
    if (read_thread.joinable()) {
        read_thread.join();
    }

    boost::system::error_code ec;
    serial_.close(ec);
}

// 20바이트 단위 패킷을 연속적으로 읽음
void SerialReceiver::readLoop()
{
    std::vector<uint8_t> buffer(20);

    while (running) {
        boost::system::error_code ec;
        size_t len = serial_.read_some(boost::asio::buffer(buffer), ec);

        if (!ec && len == 20) {
            // 체크섬과 헤더 검증 후 퍼블리시
            std::vector<int32_t> right_loadcell, left_loadcell;
            if (parseFrame(buffer, right_loadcell, left_loadcell))
            {
                std::stringstream ss;
                ss << "Right LC: ";
                for (auto v : right_loadcell) ss << v << " ";
                ss << "| Left LC: ";
                for (auto v : left_loadcell) ss << v << " ";

                auto msg = std_msgs::msg::String();
                msg.data = ss.str();

                RCLCPP_INFO(this->get_logger(), "loadcell_row_data : %s", msg.data.c_str());
                SerialReceiver2uiPub->publish(msg);

                // CSV 파일에 데이터 저장
                writeToCSV(right_loadcell, left_loadcell);
            }
        } else if (ec) {
            RCLCPP_ERROR(this->get_logger(), "Serial read error: %s", ec.message().c_str());
        }
    }
}

// 20바이트 패킷 검증 + 파싱
bool SerialReceiver::parseFrame(const std::vector<uint8_t>& packet,
                                std::vector<int32_t>& right_loadcell,
                                std::vector<int32_t>& left_loadcell)
{
    const int expectedLength = 20;
    if (packet.size() != expectedLength) return false;
    if ((uint8_t)packet[0] != 0xCC || (uint8_t)packet[1] != 0xDD) return false;

    // 체크섬 검증
    uint8_t cnt_tx = packet[18];
    uint8_t inv_cnt_tx = packet[19];
    if ((uint8_t)(cnt_tx & 0xFF) != (uint8_t)(~inv_cnt_tx & 0xFF)) {
        RCLCPP_WARN(this->get_logger(), "Checksum error!");
        return false;
    }

    // 오른쪽 로드셀 값 파싱
    right_loadcell.clear();
    for (int i = 0; i < 4; ++i) {
        int idIndex = 2 + i * 4;
        uint8_t lsb = packet[idIndex + 1];
        uint8_t mid = packet[idIndex + 2];
        uint8_t msb = packet[idIndex + 3];

        int32_t raw_value = (msb << 16) | (mid << 8) | lsb;
        raw_value ^= 0x800000;

        // 그 다음 부호 확장 수행
        if (raw_value & 0x00800000) {
            raw_value |= 0xFF000000;
        }

        right_loadcell.push_back(raw_value);
    }

    // 왼쪽 로드셀은 0으로 채움
    left_loadcell = {0, 0, 0, 0};

    return true;
}

void SerialReceiver::initCSVFile()
{
    // 현재 시간으로 파일명 생성
    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);
    std::stringstream filename;
    filename << "loadcell_data_"
             << std::put_time(std::localtime(&time_t_now), "%Y%m%d_%H%M%S")
             << ".csv";

    csv_file_.open(filename.str(), std::ios::out);

    if (csv_file_.is_open()) {
        // CSV 헤더 작성
        csv_file_ << "timestamp,right_lc_1,right_lc_2,right_lc_3,right_lc_4,"
                  << "left_lc_1,left_lc_2,left_lc_3,left_lc_4\n";
        RCLCPP_INFO(this->get_logger(), "CSV file created: %s", filename.str().c_str());
    } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to create CSV file: %s", filename.str().c_str());
    }
}

void SerialReceiver::writeToCSV(const std::vector<int32_t>& right_loadcell,
                                const std::vector<int32_t>& left_loadcell)
{
    if (!csv_file_.is_open()) return;

    // 현재 타임스탬프 (밀리초 단위)
    auto now = std::chrono::system_clock::now();
    auto duration = now.time_since_epoch();
    auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();

    csv_file_ << millis;

    // Right loadcell 데이터
    for (const auto& val : right_loadcell) {
        csv_file_ << "," << val;
    }

    // Left loadcell 데이터
    for (const auto& val : left_loadcell) {
        csv_file_ << "," << val;
    }

    csv_file_ << "\n";
    csv_file_.flush(); // 즉시 디스크에 쓰기
}
