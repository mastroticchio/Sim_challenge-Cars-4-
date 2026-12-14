// ####################### Standard includes ############################
#include <cstdio>
#include <exception>

#include <rclcpp/rclcpp.hpp>

// ####################### Packages includes ############################
#include "control/control_node.hpp"

int main(int argc, char *argv[])
{
    // Force flush of the stdout buffer.
    setvbuf(stdout, NULL, _IONBF, BUFSIZ);

    // Initialize global resources
    rclcpp::init(argc, argv);

    int exit_code = 0;
    try {
        rclcpp::NodeOptions options;

        // Create and spin the control node
        auto control_node = std::make_shared<control::ControlNode>(options);
        rclcpp::spin(control_node);
    } catch (const std::exception &e) {
        // v4.4: configuration / file errors (missing racing line, bad CSV cell, invalid parameter...) are
        // reported as a clear FATAL message instead of an uncaught exception -> std::terminate.
        RCLCPP_FATAL(rclcpp::get_logger("base_software_control"), "Control node aborted: %s", e.what());
        exit_code = 1;
    } catch (...) {
        RCLCPP_FATAL(rclcpp::get_logger("base_software_control"), "Control node aborted: unknown exception");
        exit_code = 1;
    }

    if (rclcpp::ok()) {
        rclcpp::shutdown();
    }
    return exit_code;
}
