//
// Created by antique on 10/12/25.
//

#ifndef HEMD_HW_PID_H
#define HEMD_HW_PID_H
#include <cstdint>

namespace hemd
{
    class PID
    {
    public:
        explicit PID(double kp = 0, double ki = 0, double kd = 0, int min = -100, int max = 100);

        int calculate(double setpoint, double measurement);

    protected:
        double _kp, _ki, _kd;
        int _min, _max;
        double _prev_error, _integral;
    };
} // hemd

#endif //HEMD_HW_PID_H
