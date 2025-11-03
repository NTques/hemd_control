//
// Created by antique on 10/7/25.
//

#include "hemd/hemd_system_hardware.h"
#include "hemd/control/exceptions.h"


namespace hemd
{
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn HemdSystemHardware::on_init(
        const hardware_interface::HardwareComponentInterfaceParams& params)
    {
        if (hardware_interface::SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS)
        {
            return hardware_interface::CallbackReturn::ERROR;
        }

        for (const hardware_interface::ComponentInfo& joint : info_.joints)
        {
            if (joint.command_interfaces.size() != 1)
            {
                RCLCPP_FATAL(
                    get_logger(), "Joint '%s' has %zu command interfaces found. 1 expected.",
                    joint.name.c_str(), joint.command_interfaces.size());
                return hardware_interface::CallbackReturn::ERROR;
            }

            if (joint.command_interfaces[0].name != hardware_interface::HW_IF_VELOCITY)
            {
                RCLCPP_FATAL(
                    get_logger(), "Joint '%s' have %s command interfaces found. '%s' expected.",
                    joint.name.c_str(), joint.command_interfaces[0].name.c_str(),
                    hardware_interface::HW_IF_VELOCITY);
                return hardware_interface::CallbackReturn::ERROR;
            }

            if (joint.state_interfaces.size() != 2)
            {
                RCLCPP_FATAL(
                    get_logger(), "Joint '%s' has %zu state interface. 2 expected.", joint.name.c_str(),
                    joint.state_interfaces.size());
                return hardware_interface::CallbackReturn::ERROR;
            }

            if (joint.state_interfaces[0].name != hardware_interface::HW_IF_POSITION)
            {
                RCLCPP_FATAL(
                    get_logger(), "Joint '%s' have '%s' as first state interface. '%s' expected.",
                    joint.name.c_str(), joint.state_interfaces[0].name.c_str(),
                    hardware_interface::HW_IF_POSITION);
                return hardware_interface::CallbackReturn::ERROR;
            }

            if (joint.state_interfaces[1].name != hardware_interface::HW_IF_VELOCITY)
            {
                RCLCPP_FATAL(
                    get_logger(), "Joint '%s' have '%s' as second state interface. '%s' expected.",
                    joint.name.c_str(), joint.state_interfaces[1].name.c_str(),
                    hardware_interface::HW_IF_VELOCITY);
                return hardware_interface::CallbackReturn::ERROR;
            }
        }

        // load parameters
        std::string i2c_dev = info_.hardware_parameters["i2c_dev"];
        int i2c_addr = std::stoi(info_.hardware_parameters["i2c_addr"], nullptr, 16);
        int motor_type = std::stoi(info_.hardware_parameters["motor_type"]);
        _pulse_per_rotation = std::stoi(info_.hardware_parameters["pulse_per_rotation"]);
        _use_encoder_reset = stob(info_.hardware_parameters["use_encoder_reset"]);
        _min_speed_value = std::stoi(info_.hardware_parameters["min_speed_value"]);
        _reverted = stob(info_.hardware_parameters["reverted"]);

        for (int i = 0; i < 4; i++)
        {
            std::string joint_name = info_.hardware_parameters[std::to_string(i)];
            if (!joint_name.empty())
            {
                _joint_channels.insert(std::pair(i, joint_name));
                _encoder_trackers.insert(std::pair(i, EncoderTracker(_pulse_per_rotation, _reverted)));
                RCLCPP_INFO(get_logger(), "%d: %s", i, joint_name.c_str());
            }
        }
        RCLCPP_INFO(get_logger(), "\ni2c_dev: %s\n"
                    "i2c_addr: %u\n"
                    "motor_type: %d\n"
                    "pulse_per_rotation: %d\n"
                    "use_encoder_reset: %s\n"
                    "min_speed_value: %d\n"
                    "reverted: %s",
                    i2c_dev.c_str(), i2c_addr, motor_type, _pulse_per_rotation,
                    _use_encoder_reset ? "true" : "false", _min_speed_value, _reverted ? "true" : "false");

        // initialize motor driver
        _driver = std::make_shared<hemd::MotorDriver>(i2c_dev, i2c_addr, motor_type);
        /*_pid_controller = std::make_shared<PIDController>(0.5, 0.01, 0.05, -100, 100);
        _pid_controller->set_control_callback([this](std::array<int, 4> cmd_vel)
        {
            if (_reverted)
            {
                _driver->write_motor_pwm(-cmd_vel[0], -cmd_vel[1], -cmd_vel[2], -cmd_vel[3]);
                // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200, "PWM(%d, %d)", -cmd_vel[0], -cmd_vel[1]);
            } else
            {
                _driver->write_motor_pwm(cmd_vel[0], cmd_vel[1], cmd_vel[2], cmd_vel[3]);
            }
        });*/

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn HemdSystemHardware::on_configure(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        try
        {
            _driver->close_device();
            usleep(10000);
            _driver->open_device();
            usleep(10000);
            if (_use_encoder_reset)
            {
                _driver->reset_encoder();
                usleep(10000);
            }

            for (auto& [index, tracker] : _encoder_trackers)
            {
                tracker.reset();
            }
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(get_logger(), "I2CDeviceOpenFailed: %s", e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn HemdSystemHardware::on_activate(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        try
        {
            _driver->write_motor_speed();
            usleep(10000);
            // _pid_controller->start();
        }
        catch (const hemd::exception::I2CWriteError& e)
        {
            RCLCPP_ERROR(get_logger(), "Failed to stop motors: %s", e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn HemdSystemHardware::on_deactivate(
        const rclcpp_lifecycle::State& /*previous_state*/)
    {
        try
        {
            _driver->write_motor_speed();
            usleep(10000);
            // _pid_controller->stop();
        }
        catch (const hemd::exception::I2CWriteError& e)
        {
            RCLCPP_ERROR(get_logger(), "Failed to stop motors: %s", e.what());
            return hardware_interface::CallbackReturn::ERROR;
        }

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::CallbackReturn HemdSystemHardware::on_cleanup(const rclcpp_lifecycle::State& /*previous_state*/)
    {
        _driver->close_device();
        // _pid_controller->stop();

        return hardware_interface::CallbackReturn::SUCCESS;
    }

    hardware_interface::return_type HemdSystemHardware::read(const rclcpp::Time& /*time*/,
                                                             const rclcpp::Duration& period)
    {
        try
        {
            std::array<int32_t, 4> encoder = _driver->read_encoder();
            for (auto& [index, name] : _joint_channels)
            {
                auto& tracker = _encoder_trackers.at(index);
                int32_t encoder_pulse = encoder.at(index);

                std::string pos_joint_name = name + "/" + hardware_interface::HW_IF_POSITION;
                std::string vel_joint_name = name + "/" + hardware_interface::HW_IF_VELOCITY;

                tracker.update(encoder_pulse, period);
                set_state(pos_joint_name, tracker.rotation());
                set_state(vel_joint_name, tracker.velocity());
            }
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(get_logger(), "Failed to read encoders: %s", e.what());
            return hardware_interface::return_type::ERROR;
        }

        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type HemdSystemHardware::write(const rclcpp::Time& /*time*/,
                                                              const rclcpp::Duration& /*period*/)
    {
        try
        {
            uint8_t cmd_vel[4]{0, 0, 0, 0};
            for (auto& [index, name] : _joint_channels)
            {
                std::string cmd_name = name + "/" + hardware_interface::HW_IF_VELOCITY;
                double vel_rad_per_sec = get_command(cmd_name);
                double pulse_per_sec = (vel_rad_per_sec / (2.0 * M_PI)) * _pulse_per_rotation;
                double pulse_per_10ms = pulse_per_sec * 0.01;

                if (pulse_per_10ms > 0 && pulse_per_10ms < _min_speed_value)
                {
                    pulse_per_10ms = _min_speed_value;
                }
                else if (pulse_per_10ms < 0 && pulse_per_10ms > -_min_speed_value)
                {
                    pulse_per_10ms = -_min_speed_value;
                }

                if (_reverted)
                {
                    cmd_vel[index] = static_cast<int>(-pulse_per_10ms);
                } else
                {
                    cmd_vel[index] = static_cast<int>(pulse_per_10ms);
                }
            }

            _driver->write_motor_speed(cmd_vel);

            /*double setpoints[4] = {0, 0, 0, 0};
            double measured_values[4] = {0, 0, 0, 0};

            for (auto& [index, name] : _joint_channels)
            {
                std::string joint_name = name + "/" + hardware_interface::HW_IF_VELOCITY;
                double setpoint = get_command(joint_name);
                double measured = get_state(joint_name);

                if (index == 0)
                {
                    // RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200, "Target(%.2f, %.2f)", setpoint, measured);
                }

                setpoints[index] = setpoint;
                measured_values[index] = measured;
            }

            _pid_controller->update(setpoints, measured_values);*/
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(get_logger(), "Failed to control motors: %s", e.what());
            return hardware_interface::return_type::ERROR;
        }

        return hardware_interface::return_type::OK;
    }

    bool HemdSystemHardware::stob(const std::string& s)
    {
        std::istringstream(s) >> std::boolalpha;
        bool b;
        std::istringstream(s) >> std::boolalpha >> b;

        return b;
    }
} // hemd

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(hemd::HemdSystemHardware, hardware_interface::SystemInterface)
