//
// Created by antique on 10/8/25.
//

#ifndef HEMD_HW_ENCODER_TRACKER_H
#define HEMD_HW_ENCODER_TRACKER_H

#include <rclcpp/duration.hpp>
#include <cstdint>

namespace hemd
{
    class EncoderTracker
    {
    public:
        explicit EncoderTracker(int ticks_per_rev, bool reverted = false);

        void update(int32_t ticks, const rclcpp::Duration &period);
        void reset();

        double rotation() const;
        double velocity() const;

    private:
        uint32_t _ticks_per_rev;
        int32_t _prev_tick;
        bool _reverted;

        double _rotation;
        double _velocity;
    };
} // hemd

#endif //HEMD_HW_ENCODER_TRACKER_H