//
// Created by antique on 10/12/25.
//

#ifndef HEMD_HW_PID_CONTROLLER_H
#define HEMD_HW_PID_CONTROLLER_H

#include <array>
#include <atomic>
#include <functional>
#include <mutex>
#include <thread>

#include "hemd/control/pid.h"

#define NUM_OF_MOTORS 4

namespace hemd
{
    class PIDController
    {
    public:
        PIDController(double kp, double ki, double kd, int min, int max);

        void start();
        void stop();

        void set_control_callback(std::function<void(std::array<int, NUM_OF_MOTORS>)> callback);
        void update(double setpoints[NUM_OF_MOTORS], double measured[NUM_OF_MOTORS]);

    private:
        void loop();

    protected:
        std::thread _thread;
        std::mutex _mutex;
        std::atomic<bool> _running;

        std::array<PID, NUM_OF_MOTORS> _pids;
        std::array<double, NUM_OF_MOTORS> _setpoints, _measured;
        double _dt;

        std::function<void(std::array<int, NUM_OF_MOTORS>)> _control_callback;
    };
} // hemd

#endif //HEMD_HW_PID_CONTROLLER_H