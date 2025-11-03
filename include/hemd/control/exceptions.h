//
// Created by antique on 10/6/25.
//

#ifndef H4EMD_HW_EXCEPTIONS_H
#define H4EMD_HW_EXCEPTIONS_H

#include <exception>
#include <stdexcept>
#include <string>

namespace hemd::exception
{
    class HEMDException : public std::runtime_error
    {
    public:
        explicit HEMDException(const std::string& description) : std::runtime_error(description)
        {
        }
    };

    class I2CConnectionError : public HEMDException
    {
    public:
        explicit I2CConnectionError(const std::string& description) : HEMDException(description)
        {
        }
    };

    class I2CSetSlaveError : public HEMDException
    {
    public:
        explicit I2CSetSlaveError(const std::string& description) : HEMDException(description)
        {
        }
    };

    class I2CReadError : public HEMDException
    {
    public:
        explicit I2CReadError(const std::string& description) : HEMDException(description)
        {
        }
    };

    class I2CWriteError : public HEMDException
    {
    public:
        explicit I2CWriteError(const std::string& description) : HEMDException(description)
        {
        }
    };
} // h4emd::exception

#endif //H4EMD_HW_EXCEPTIONS_H
