//
// Created by antique on 10/12/25.
//

#include "hemd/control/pid_controller.h"

#include <iomanip>
#include <iostream>

#include <utility>

namespace hemd
{
    PIDController::PIDController(double kp, double ki, double kd, int min, int max) : _running(false)
    {
        _pids.fill(PID(kp, ki, kd, min, max));
        _setpoints.fill(0.0);
        _measured.fill(0.0);
    }

    void PIDController::start()
    {
        if (_running)
        {
            return;
        }

        _running = true;
        _thread = std::thread(&PIDController::loop, this);
    }

    void PIDController::stop()
    {
        _running = false;
        if (_thread.joinable())
        {
            _thread.join();
        }
    }

    void PIDController::set_control_callback(std::function<void(std::array<int, 4>)> callback)
    {
        _control_callback = std::move(callback);
    }


    void PIDController::update(double setpoints[4], double measured[4])
    {
        std::lock_guard lock(_mutex);

        for (size_t i = 0; i < NUM_OF_MOTORS; ++i)
        {
            _setpoints[i] = setpoints[i];
            _measured[i] = measured[i];
        }
    }

    void PIDController::loop()
    {
        const std::chrono::duration<double> dt_duration(_dt);
        auto next_pid_time = std::chrono::steady_clock::now() + dt_duration;

        const auto tx_period = std::chrono::milliseconds(1);
        auto next_tx_time = std::chrono::steady_clock::now() + tx_period;

        std::array<int, NUM_OF_MOTORS> pwm_values{};
        pwm_values.fill(0);

        while (_running)
        {
            if (std::chrono::steady_clock::now() >= next_pid_time)
            {
                std::lock_guard lock(_mutex);

                for (size_t i = 0; i < NUM_OF_MOTORS; ++i)
                {
                    double setpoint = _setpoints[i];
                    double measured = _measured[i];

                    pwm_values[i] = _pids[i].calculate(setpoint, measured);
                }

                next_pid_time += dt_duration;
                if (std::chrono::steady_clock::now() >= next_pid_time)
                {
                    next_pid_time = std::chrono::steady_clock::now() + dt_duration;
                }
            }

            if (_control_callback)
            {
                _control_callback(pwm_values);
            }

            next_tx_time += tx_period;
            std::this_thread::sleep_until(next_tx_time);
        }
    }
} // hemd
