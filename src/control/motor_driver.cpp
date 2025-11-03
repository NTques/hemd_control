//
// Created by antique on 10/6/25.
//

#include "hemd/control/motor_driver.h"
#include "hemd/control/exceptions.h"

#include <array>
#include <vector>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <termio.h>
#include <unistd.h>

#include <linux/i2c-dev.h>

namespace hemd
{
    MotorDriver::MotorDriver(const std::string& i2c_device, int i2c_addr, int motor_type) : _i2c_dev(i2c_device),
        _i2c_addr(i2c_addr), _motor_type(motor_type), _fd(-1)
    {
    }

    MotorDriver::~MotorDriver()
    {
        close_device();
    }

    void MotorDriver::open_device()
    {
        if (_fd < 0)
        {
            _fd = open(_i2c_dev.c_str(), O_RDWR);
            if (_fd < 0)
            {
                throw exception::I2CConnectionError("Failed to open " + _i2c_dev + ".");
            }
        }

        if (ioctl(_fd, I2C_SLAVE, _i2c_addr) < 0)
        {
            close_device();
            throw exception::I2CSetSlaveError("Can not find address (" + std::to_string(_i2c_addr) + ".");
        }

        try
        {
            // initialize motor type and encoder periority
            write_data(MOTOR_TYPE_ADDR, &_motor_type, MOTOR_TYPE_BUFFER_LENGTH);
            usleep(10000);

            const uint8_t polarity = 0;
            write_data(MOTOR_ENCODER_POLARITY_ADDR, &polarity, MOTOR_ENCODER_POLARITY_BUFFER_LENGTH);
            usleep(10000);
        }
        catch (const exception::I2CWriteError& /*e*/)
        {
            throw exception::I2CWriteError("Failed to initialize motor driver.");
        }
    }

    void MotorDriver::close_device()
    {
        if (_fd >= 0)
        {
            close(_fd);
        }
    }

    void MotorDriver::reset_encoder()
    {
        uint32_t clear_encoder[4] = {0x00, 0x00, 0x00, 0x00};
        write_data(MOTOR_ENCODER_TOTAL_ADDR, reinterpret_cast<uint8_t*>(clear_encoder),
                   MOTOR_ENCODER_TOTAL_BUFFER_LENGTH);
    }

    int MotorDriver::read_battery_voltage()
    {
        uint8_t buf[ADC_BAT_BUFFER_LENGTH];
        read_data(ADC_BAT_ADDR, buf, ADC_BAT_BUFFER_LENGTH);

        return buf[0] + (buf[1] << 8); // mV
    }

    std::array<int32_t, 4> MotorDriver::read_encoder()
    {
        std::array<int32_t, 4> buf{};
        read_data(MOTOR_ENCODER_TOTAL_ADDR, reinterpret_cast<uint8_t*>(buf.data()),
                  MOTOR_ENCODER_TOTAL_BUFFER_LENGTH);
        return buf;
    }

    void MotorDriver::write_motor_pwm(uint8_t m1, uint8_t m2, uint8_t m3, uint8_t m4)
    {
        uint8_t buf[MOTOR_FIXED_CONTROL_BUFFER_LENGTH] = {m1, m2, m3, m4};
        write_data(MOTOR_FIXED_PWM_ADDR, buf, MOTOR_FIXED_CONTROL_BUFFER_LENGTH);
    }

    void MotorDriver::write_motor_pwm(uint8_t data[4])
    {
        write_data(MOTOR_FIXED_PWM_ADDR, data, MOTOR_FIXED_CONTROL_BUFFER_LENGTH);
    }

    void MotorDriver::write_motor_speed(uint8_t m1, uint8_t m2, uint8_t m3, uint8_t m4)
    {
        uint8_t buf[MOTOR_FIXED_CONTROL_BUFFER_LENGTH] = {m1, m2, m3, m4};
        write_data(MOTOR_FIXED_SPEED_ADDR, buf, MOTOR_FIXED_CONTROL_BUFFER_LENGTH);
    }

    void MotorDriver::write_motor_speed(uint8_t data[4])
    {
        write_data(MOTOR_FIXED_SPEED_ADDR, data, MOTOR_FIXED_CONTROL_BUFFER_LENGTH);
    }

    void MotorDriver::read_data(uint8_t reg, uint8_t* data, size_t len)
    {
        if (write(_fd, &reg, 1) != 1)
        {
            throw exception::I2CReadError("i2c register (" + std::to_string(reg) + ") is not exist.");
        }

        if (read(_fd, data, len) != static_cast<ssize_t>(len))
        {
            throw exception::I2CReadError("I2C read failed.");
        }
    }

    void MotorDriver::write_data(uint8_t reg, const uint8_t* data, size_t len)
    {
        std::vector<uint8_t> buf(len + 1);
        buf[0] = reg;
        memcpy(buf.data() + 1, data, len);

        if (write(_fd, buf.data(), len + 1) != static_cast<ssize_t>(len + 1))
        {
            throw exception::I2CWriteError("I2C write failed.");
        }
    }
} // hemd
