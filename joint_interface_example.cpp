/**
# Copyright (c) 2012-2026 Murilo Marques Marinho
#
#    This file is part of sas_ur_control_template.
#
#    sas_ur_control_template is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 3 of the License, or
#    (at your option) any later version.
#
#    sas_ur_control_template is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_ur_control_template.  If not, see <https://www.gnu.org/licenses/>.
#
# #######################################################################################
#
#   Author: Murilo M. Marinho, email: murilomarinho@ieee.org
#   Based on `joint_interface_example.cpp` from `sas_robot_driver_kuka`
#
# #######################################################################################
**/
#include <array>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/byte_multi_array.hpp>
#include <sas_core/sas_clock.hpp>
#include <sas_common/sas_common.hpp>
#include <sas_robot_driver/sas_robot_driver_client.hpp>
#include <dqrobotics/utils/DQ_Math.h>

using namespace DQ_robotics;

#include<signal.h>
static std::atomic_bool kill_this_process(false);
void sig_int_handler(int)
{
    kill_this_process = true;
}

int main(int argc, char** argv)
{
    if(signal(SIGINT, sig_int_handler) == SIG_ERR)
    {
        throw std::runtime_error("::Error setting the signal int handler.");
    }

    rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    auto node = std::make_shared<rclcpp::Node>("sas_robot_driver_ur_joint_space_example_node_cpp");

    std::string robot_topic_name;
    sas::get_ros_optional_parameter(node, "robot_topic_name", robot_topic_name, std::string("ur_1_sim"));

    // 1 ms clock
    sas::Clock clock{0.001};
    clock.init();

    //Set the communication thread to be realtime with SCHED_FIFO.
    sched_param sch;
    int policy;
    pthread_getschedparam(pthread_self(), &policy, &sch);
    sch.sched_priority = 20;
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sch)) {
        std::cout << "Failed to setschedparam: " << std::strerror(errno) << '\n';
    }

    // Initialize the RobotDriverClient
    sas::RobotDriverClient rdi(node, robot_topic_name);

    // Wait for RobotDriverClient to be enabled
    while(!rdi.is_enabled() && !kill_this_process)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        rclcpp::spin_some(node);
    }

    // Get topic information
    RCLCPP_INFO_STREAM(node->get_logger(),"topic_prefix = " << rdi.get_topic_prefix());

    // Tool GPIO is handled by sas_robot_driver_ur itself: it subscribes to <topic_prefix>/set/tool_gpio
    // (std_msgs/msg/ByteMultiArray, exactly 2 elements, 0 or 1) when tool_gpio_enable is true.
    const std::string tool_gpio_topic = rdi.get_topic_prefix() + "/set/tool_gpio";
    auto tool_gpio_publisher = node->create_publisher<std_msgs::msg::ByteMultiArray>(tool_gpio_topic, 1);
    RCLCPP_INFO_STREAM(node->get_logger(),"Publishing tool GPIO commands on " << tool_gpio_topic);

    // Read the values sent by the RobotDriverServer
    auto joint_positions = rdi.get_joint_positions();
    RCLCPP_INFO_STREAM(node->get_logger(),"joint positions = " << joint_positions);

    std::array<bool, 2> tool_gpios = {false, false};
    RCLCPP_INFO_STREAM(node->get_logger(),"Tool gpios " << tool_gpios[0] << " " << tool_gpios[1]);

    uint32_t tool_counter = 0;
    uint32_t tool_limit = 500;
    size_t loop_limit = 10000;
    
    uint8_t joint_to_move = 5;

    // For some iterations. Note that this can be stopped with CTRL+C.
    for(auto i=0;i<5000;++i)
    {
        clock.update_and_sleep();

        // Move the joints
        auto target_joint_positions = joint_positions + 0.5*Eigen::VectorXd::Ones(joint_positions.size())*deg2rad(10.0 * sin(i / (50.0 * pi)));
        rdi.send_target_joint_positions(target_joint_positions);

        tool_counter++;
        if(tool_counter==tool_limit){

            // Toggle both pins at once. This is the case that needs two RTDE writes in the driver.
            std::get<0>(tool_gpios) = !std::get<0>(tool_gpios);
            std::get<1>(tool_gpios) = !std::get<1>(tool_gpios);
            // rdi.send_tool_gpio(tool_gpios);
            
            std_msgs::msg::ByteMultiArray tool_gpio_msg;
            tool_gpio_msg.data = {static_cast<uint8_t>(tool_gpios[0]), static_cast<uint8_t>(tool_gpios[1])};
            tool_gpio_publisher->publish(tool_gpio_msg);
            RCLCPP_INFO_STREAM(node->get_logger(),"Tool gpios " << tool_gpios[0] << " " << tool_gpios[1]);

            tool_counter = 0;
        }

        rclcpp::spin_some(node);
    }

    // Statistics
    RCLCPP_INFO_STREAM(node->get_logger(),"Statistics for the entire loop");

    RCLCPP_INFO_STREAM(node->get_logger(),"  Mean computation time: " << clock.get_statistics(
                                               sas::Statistics::Mean, sas::Clock::TimeType::Computational));
    RCLCPP_INFO_STREAM(node->get_logger(),"  Mean idle time: " << clock.get_statistics(
                                               sas::Statistics::Mean, sas::Clock::TimeType::Idle));
    RCLCPP_INFO_STREAM(node->get_logger(),"  Mean effective thread sampling time: " << clock.get_statistics(
                                               sas::Statistics::Mean, sas::Clock::TimeType::EffectiveSampling));

}
