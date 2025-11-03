//
// Created by antique on 10/6/25.
//

#ifndef H4EMD_HW_MOTOR_DRIVER_H
#define H4EMD_HW_MOTOR_DRIVER_H

#include <cstdint>
#include <string>
#include <array>

#define I2C_ADDR 0x34

#define ADC_BAT_ADDR                0x00
#define MOTOR_TYPE_ADDR             0x14
#define MOTOR_ENCODER_POLARITY_ADDR 0x15
#define MOTOR_FIXED_PWM_ADDR        0x1F
#define MOTOR_FIXED_SPEED_ADDR      0x33
#define MOTOR_ENCODER_TOTAL_ADDR    0x3C

#define MOTOR_TYPE_WITHOUT_ENCODER        0
#define MOTOR_TYPE_TT                     1
#define MOTOR_TYPE_N20                    2
#define MOTOR_TYPE_JGB37_520_12V_110RPM   3

#define MOTOR_TYPE_BUFFER_LENGTH 1
#define MOTOR_FIXED_CONTROL_BUFFER_LENGTH 4
#define MOTOR_ENCODER_POLARITY_BUFFER_LENGTH 1
#define MOTOR_ENCODER_TOTAL_BUFFER_LENGTH 16
#define ADC_BAT_BUFFER_LENGTH 2

#define DEFAULT_MOTOR_ENCODER_POLARITY 0

namespace hemd
{
    class MotorDriver
    {
    public:
        explicit MotorDriver(const std::string& i2c_device,
                             int i2c_addr,
                             int motor_type = MOTOR_TYPE_JGB37_520_12V_110RPM);
        ~MotorDriver();

        void open_device();
        void close_device();

        void reset_encoder();

        int read_battery_voltage();
        std::array<int32_t, 4> read_encoder();

        void write_motor_pwm(uint8_t m1 = 0, uint8_t m2 = 0, uint8_t m3 = 0, uint8_t m4 = 0);
        void write_motor_pwm(uint8_t data[4]);
        void write_motor_speed(uint8_t m1 = 0, uint8_t m2 = 0, uint8_t m3 = 0, uint8_t m4 = 0);
        void write_motor_speed(uint8_t data[4]);

    protected:
        std::string _i2c_dev;
        int _i2c_addr;
        uint8_t _motor_type;

        int _fd;

        void read_data(uint8_t reg, uint8_t* data, size_t len);
        void write_data(uint8_t reg, const uint8_t* data, size_t len);
    };
} // h4emd

#endif //H4EMD_HW_MOTOR_DRIVER_H
