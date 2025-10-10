//
// Created by antique on 10/7/25.
//

#ifndef HEMD_HW_HEMD_SYSTEM_INTERFACE_H
#define HEMD_HW_HEMD_SYSTEM_INTERFACE_H

#include "hemd/motor_driver.h"
#include "hemd/encoder_tracker.h"
#include "hemd/pulse_width_modulator.h"

#include <hardware_interface/system_interface.hpp>
#include <map>

namespace hemd
{
    class HemdSystemHardware : public hardware_interface::SystemInterface
    {
    public:
        RCLCPP_SHARED_PTR_DEFINITIONS(HemdSystemHardware)

        CallbackReturn on_init(const hardware_interface::HardwareInfo& hardware_info) override;
        CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
        CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
        CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;
        CallbackReturn on_cleanup(const rclcpp_lifecycle::State& previous_state) override;

        hardware_interface::return_type read(const rclcpp::Time& time, const rclcpp::Duration& period) override;
        hardware_interface::return_type write(const rclcpp::Time&, const rclcpp::Duration&) override;

    protected:
        std::map<int, std::string> _joint_channels;
        int _pulse_per_rotation;
        bool _use_encoder_reset;
        bool _reverted;

        std::shared_ptr<MotorDriver> _driver;
        std::map<int, EncoderTracker> _encoder_trackers;

        bool stob(const std::string& s);
    };
} // hemd_hw

#endif //HEMD_HW_HEMD_SYSTEM_INTERFACE_H
