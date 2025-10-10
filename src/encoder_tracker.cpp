//
// Created by antique on 10/8/25.
//

#include "hemd/encoder_tracker.h"
#include <cmath>

namespace hemd
{
    EncoderTracker::EncoderTracker(int ticks_per_rev, bool reverted) : _ticks_per_rev(ticks_per_rev), _prev_tick(0),
                                                                       _reverted(reverted)
    {
    }

    void EncoderTracker::update(int32_t ticks, const rclcpp::Duration& period)
    {
        int delta = ticks - _prev_tick;

        if (delta > std::numeric_limits<int32_t>::max() / 2)
            delta -= std::numeric_limits<int32_t>::max();
        else if (delta < std::numeric_limits<int32_t>::min() / 2)
            delta += std::numeric_limits<int32_t>::max();

        double delta_rad = (static_cast<double>(delta) / _ticks_per_rev) * 2.0 * M_PI;

        if (_reverted)
        {
            _rotation -= delta_rad;
        } else
        {
            _rotation += delta_rad;
        }
        _velocity = delta_rad / period.seconds();

        _prev_tick = ticks;
    }

    void EncoderTracker::reset()
    {
        _prev_tick = 0;
        _rotation = 0.0;
        _velocity = 0.0;
    }

    double EncoderTracker::rotation() const
    {
        return _rotation;
    }

    double EncoderTracker::velocity() const
    {
        return _velocity;
    }
} // hemd
