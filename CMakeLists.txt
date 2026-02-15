cmake_minimum_required(VERSION 3.5)
project(loadcell_serial_reader)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)

include_directories(include)

add_executable(serial_receiver_node src/main.cpp src/SerialReceiver.cpp)
ament_target_dependencies(serial_receiver_node rclcpp std_msgs)
target_link_libraries(serial_receiver_node Boost::system pthread)

install(TARGETS serial_receiver_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
