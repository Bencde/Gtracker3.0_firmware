/*
 * BME280.c
 *
 *  Created on: Nov 5, 2026
 *      Author: bencd
 */


#include "BME280.h"
#include <math.h>
#include <stddef.h>
#include <string.h>


/* License for the embedded Bosch SensorAPI code:
Copyright (c) 2020 Bosch Sensortec GmbH. All rights reserved.

BSD-3-Clause

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

1. Redistributions of source code must retain the above copyright
    notice, this list of conditions and the following disclaimer.

2. Redistributions in binary form must reproduce the above copyright
    notice, this list of conditions and the following disclaimer in the
    documentation and/or other materials provided with the distribution.

3. Neither the name of the copyright holder nor the names of its
    contributors may be used to endorse or promote products derived from
    this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
"AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT,
STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING
IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.

License for the original STM32 adapter code and its public header:

MIT License

Copyright (c) 2026 GPStracker3.0 contributors

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
*/

/* Private Bosch definitions */
#ifndef _BME280_DEFS_H
#define _BME280_DEFS_H

/* header includes */

#if !defined(UINT8_C) && !defined(INT8_C)
#define INT8_C(x)    S8_C(x)
#define UINT8_C(x)   U8_C(x)
#endif

#if !defined(UINT16_C) && !defined(INT16_C)
#define INT16_C(x)   S16_C(x)
#define UINT16_C(x)  U16_C(x)
#endif

#if !defined(INT32_C) && !defined(UINT32_C)
#define INT32_C(x)   S32_C(x)
#define UINT32_C(x)  U32_C(x)
#endif

#if !defined(INT64_C) && !defined(UINT64_C)
#define INT64_C(x)   S64_C(x)
#define UINT64_C(x)  U64_C(x)
#endif

#ifndef NULL
#ifdef __cplusplus
#define NULL         0
#else
#define NULL         ((void *) 0)
#endif
#endif

#ifndef BME280_64BIT_ENABLE /*< Check if 64-bit integer (using BME280_64BIT_ENABLE) is enabled */
#ifndef BME280_32BIT_ENABLE /*< Check if 32-bit integer (using BME280_32BIT_ENABLE) is enabled */
#ifndef BME280_DOUBLE_ENABLE /*< If any of the integer data types not enabled then enable BME280_DOUBLE_ENABLE */
#define BME280_DOUBLE_ENABLE
#endif
#endif
#endif

#ifndef TRUE
#define TRUE                                      UINT8_C(1)
#endif
#ifndef FALSE
#define FALSE                                     UINT8_C(0)
#endif

#ifndef BME280_INTF_RET_TYPE
#define BME280_INTF_RET_TYPE                      int8_t
#endif

#ifndef BME280_INTF_RET_SUCCESS
#define BME280_INTF_RET_SUCCESS                   INT8_C(0)
#endif

#define BME280_OK                                 INT8_C(0)

#define BME280_E_NULL_PTR                         INT8_C(-1)
#define BME280_E_COMM_FAIL                        INT8_C(-2)
#define BME280_E_INVALID_LEN                      INT8_C(-3)
#define BME280_E_DEV_NOT_FOUND                    INT8_C(-4)
#define BME280_E_SLEEP_MODE_FAIL                  INT8_C(-5)
#define BME280_E_NVM_COPY_FAILED                  INT8_C(-6)

#define BME280_W_INVALID_OSR_MACRO                INT8_C(1)

#define BME280_CHIP_ID                            UINT8_C(0x60)

#define BME280_I2C_ADDR_PRIM                      UINT8_C(0x76)
#define BME280_I2C_ADDR_SEC                       UINT8_C(0x77)

#define BME280_REG_CHIP_ID                        UINT8_C(0xD0)
#define BME280_REG_RESET                          UINT8_C(0xE0)
#define BME280_REG_TEMP_PRESS_CALIB_DATA          UINT8_C(0x88)
#define BME280_REG_HUMIDITY_CALIB_DATA            UINT8_C(0xE1)
#define BME280_REG_CTRL_HUM                       UINT8_C(0xF2)
#define BME280_REG_STATUS                         UINT8_C(0xF3)
#define BME280_REG_PWR_CTRL                       UINT8_C(0xF4)
#define BME280_REG_CTRL_MEAS                      UINT8_C(0xF4)
#define BME280_REG_CONFIG                         UINT8_C(0xF5)
#define BME280_REG_DATA                           UINT8_C(0xF7)

#define BME280_LEN_TEMP_PRESS_CALIB_DATA          UINT8_C(26)
#define BME280_LEN_HUMIDITY_CALIB_DATA            UINT8_C(7)
#define BME280_LEN_P_T_H_DATA                     UINT8_C(8)

#define BME280_POWERMODE_SLEEP                    UINT8_C(0x00)
#define BME280_POWERMODE_FORCED                   UINT8_C(0x01)
#define BME280_POWERMODE_NORMAL                   UINT8_C(0x03)

#define BME280_SENSOR_MODE_MSK                    UINT8_C(0x03)
#define BME280_SENSOR_MODE_POS                    UINT8_C(0x00)

#define BME280_SOFT_RESET_COMMAND                 UINT8_C(0xB6)

#define BME280_STATUS_IM_UPDATE                   UINT8_C(0x01)
#define BME280_STATUS_MEAS_DONE                   UINT8_C(0x08)

#define BME280_PRESS                              UINT8_C(1)
#define BME280_TEMP                               UINT8_C(1 << 1)
#define BME280_HUM                                UINT8_C(1 << 2)
#define BME280_ALL                                UINT8_C(0x07)

#define BME280_SEL_OSR_PRESS                      UINT8_C(1)
#define BME280_SEL_OSR_TEMP                       UINT8_C(1 << 1)
#define BME280_SEL_OSR_HUM                        UINT8_C(1 << 2)
#define BME280_SEL_FILTER                         UINT8_C(1 << 3)
#define BME280_SEL_STANDBY                        UINT8_C(1 << 4)
#define BME280_SEL_ALL_SETTINGS                   UINT8_C(0x1F)

#define BME280_NO_OVERSAMPLING                    UINT8_C(0x00)
#define BME280_OVERSAMPLING_1X                    UINT8_C(0x01)
#define BME280_OVERSAMPLING_2X                    UINT8_C(0x02)
#define BME280_OVERSAMPLING_4X                    UINT8_C(0x03)
#define BME280_OVERSAMPLING_8X                    UINT8_C(0x04)
#define BME280_OVERSAMPLING_16X                   UINT8_C(0x05)
#define BME280_OVERSAMPLING_MAX                   UINT8_C(16)

#define BME280_CTRL_HUM_MSK                       UINT8_C(0x07)
#define BME280_CTRL_HUM_POS                       UINT8_C(0x00)
#define BME280_CTRL_PRESS_MSK                     UINT8_C(0x1C)
#define BME280_CTRL_PRESS_POS                     UINT8_C(0x02)
#define BME280_CTRL_TEMP_MSK                      UINT8_C(0xE0)
#define BME280_CTRL_TEMP_POS                      UINT8_C(0x05)

#define BME280_MEAS_OFFSET                        UINT16_C(1250)
#define BME280_MEAS_DUR                           UINT16_C(2300)
#define BME280_PRES_HUM_MEAS_OFFSET               UINT16_C(575)
#define BME280_MEAS_SCALING_FACTOR                UINT16_C(1000)
#define BME280_STARTUP_DELAY                      UINT16_C(2000)

#define BME280_MAX_LEN                            UINT8_C(10)

#define BME280_STANDBY_TIME_0_5_MS                (0x00)
#define BME280_STANDBY_TIME_62_5_MS               (0x01)
#define BME280_STANDBY_TIME_125_MS                (0x02)
#define BME280_STANDBY_TIME_250_MS                (0x03)
#define BME280_STANDBY_TIME_500_MS                (0x04)
#define BME280_STANDBY_TIME_1000_MS               (0x05)
#define BME280_STANDBY_TIME_10_MS                 (0x06)
#define BME280_STANDBY_TIME_20_MS                 (0x07)

#define BME280_STANDBY_MSK                        UINT8_C(0xE0)
#define BME280_STANDBY_POS                        UINT8_C(0x05)

#define BME280_12_BIT_SHIFT                       UINT8_C(12)
#define BME280_8_BIT_SHIFT                        UINT8_C(8)
#define BME280_4_BIT_SHIFT                        UINT8_C(4)

#define BME280_FILTER_COEFF_OFF                   (0x00)
#define BME280_FILTER_COEFF_2                     (0x01)
#define BME280_FILTER_COEFF_4                     (0x02)
#define BME280_FILTER_COEFF_8                     (0x03)
#define BME280_FILTER_COEFF_16                    (0x04)

#define BME280_FILTER_MSK                         UINT8_C(0x1C)
#define BME280_FILTER_POS                         UINT8_C(0x02)

#define BME280_CONCAT_BYTES(msb, lsb)             (((uint16_t)msb << 8) | (uint16_t)lsb)

#define BME280_SET_BITS(reg_data, bitname, data) \
    ((reg_data & ~(bitname##_MSK)) | \
     ((data << bitname##_POS) & bitname##_MSK))

#define BME280_SET_BITS_POS_0(reg_data, bitname, data) \
    ((reg_data & ~(bitname##_MSK)) | \
     (data & bitname##_MSK))

#define BME280_GET_BITS(reg_data, bitname)        ((reg_data & (bitname##_MSK)) >> \
                                                   (bitname##_POS))
#define BME280_GET_BITS_POS_0(reg_data, bitname)  (reg_data & (bitname##_MSK))

enum bme280_intf {

    BME280_SPI_INTF,

    BME280_I2C_INTF
};

typedef BME280_INTF_RET_TYPE (*bme280_read_fptr_t)(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr);

typedef BME280_INTF_RET_TYPE (*bme280_write_fptr_t)(uint8_t reg_addr, const uint8_t *reg_data, uint32_t len,
                                                    void *intf_ptr);

typedef void (*bme280_delay_us_fptr_t)(uint32_t period, void *intf_ptr);

struct bme280_calib_data
{

    uint16_t dig_t1;

    int16_t dig_t2;

    int16_t dig_t3;

    uint16_t dig_p1;

    int16_t dig_p2;

    int16_t dig_p3;

    int16_t dig_p4;

    int16_t dig_p5;

    int16_t dig_p6;

    int16_t dig_p7;

    int16_t dig_p8;

    int16_t dig_p9;

    uint8_t dig_h1;

    int16_t dig_h2;

    uint8_t dig_h3;

    int16_t dig_h4;

    int16_t dig_h5;

    int8_t dig_h6;

    int32_t t_fine;
};

#ifdef BME280_DOUBLE_ENABLE
struct bme280_data
{

    double pressure;

    double temperature;

    double humidity;
};
#else
struct bme280_data
{

    uint32_t pressure;

    int32_t temperature;

    uint32_t humidity;
};
#endif

struct bme280_uncomp_data
{

    uint32_t pressure;

    uint32_t temperature;

    uint32_t humidity;
};

struct bme280_settings
{

    uint8_t osr_p;

    uint8_t osr_t;

    uint8_t osr_h;

    uint8_t filter;

    uint8_t standby_time;
};

struct bme280_dev
{

    uint8_t chip_id;

    enum bme280_intf intf;

    void *intf_ptr;

    BME280_INTF_RET_TYPE intf_rslt;

    bme280_read_fptr_t read;

    bme280_write_fptr_t write;

    bme280_delay_us_fptr_t delay_us;

    struct bme280_calib_data calib_data;
};

#endif /* _BME280_DEFS_H */

/* Private Bosch declarations */
#ifndef _BME280_H
#define _BME280_H

#ifdef __cplusplus
extern "C" {
#endif

/* Header includes */

static int8_t bme280_init(struct bme280_dev *dev);

static int8_t bme280_set_regs(uint8_t *reg_addr, const uint8_t *reg_data, uint32_t len, struct bme280_dev *dev);

static int8_t bme280_get_regs(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, struct bme280_dev *dev);

static int8_t bme280_set_sensor_settings(uint8_t desired_settings,
                                  const struct bme280_settings *settings,
                                  struct bme280_dev *dev);

static int8_t bme280_set_sensor_mode(uint8_t sensor_mode, struct bme280_dev *dev);

static int8_t bme280_get_sensor_mode(uint8_t *sensor_mode, struct bme280_dev *dev);

static int8_t bme280_soft_reset(struct bme280_dev *dev);

static int8_t bme280_get_sensor_data(uint8_t sensor_comp, struct bme280_data *comp_data, struct bme280_dev *dev);

static int8_t bme280_compensate_data(uint8_t sensor_comp,
                              const struct bme280_uncomp_data *uncomp_data,
                              struct bme280_data *comp_data,
                              struct bme280_calib_data *calib_data);

static int8_t bme280_cal_meas_delay(uint32_t *max_delay, const struct bme280_settings *settings);

#ifdef __cplusplus
}
#endif /* End of CPP guard */
#endif /* _BME280_H */

/* Embedded Bosch SensorAPI implementation */
/* To identify osr settings selected by user */
#define OVERSAMPLING_SETTINGS    UINT8_C(0x07)

/* To identify filter and standby settings selected by user */
#define FILTER_STANDBY_SETTINGS  UINT8_C(0x18)

static int8_t put_device_to_sleep(struct bme280_dev *dev);

static int8_t write_power_mode(uint8_t sensor_mode, struct bme280_dev *dev);

static int8_t null_ptr_check(const struct bme280_dev *dev);

static void interleave_reg_addr(const uint8_t *reg_addr, uint8_t *temp_buff, const uint8_t *reg_data, uint32_t len);

static int8_t get_calib_data(struct bme280_dev *dev);

static void parse_temp_press_calib_data(const uint8_t *reg_data, struct bme280_dev *dev);

static void parse_humidity_calib_data(const uint8_t *reg_data, struct bme280_dev *dev);

static uint8_t are_settings_changed(uint8_t sub_settings, uint8_t desired_settings);

static int8_t set_osr_humidity_settings(const struct bme280_settings *settings, struct bme280_dev *dev);

static int8_t set_osr_settings(uint8_t desired_settings, const struct bme280_settings *settings,
                               struct bme280_dev *dev);

static int8_t set_osr_press_temp_settings(uint8_t desired_settings,
                                          const struct bme280_settings *settings,
                                          struct bme280_dev *dev);

static void fill_osr_press_settings(uint8_t *reg_data, const struct bme280_settings *settings);

static void fill_osr_temp_settings(uint8_t *reg_data, const struct bme280_settings *settings);

static int8_t set_filter_standby_settings(uint8_t desired_settings,
                                          const struct bme280_settings *settings,
                                          struct bme280_dev *dev);

static void fill_filter_settings(uint8_t *reg_data, const struct bme280_settings *settings);

static void fill_standby_settings(uint8_t *reg_data, const struct bme280_settings *settings);

static void parse_device_settings(const uint8_t *reg_data, struct bme280_settings *settings);

static void parse_sensor_data(const uint8_t *reg_data, struct bme280_uncomp_data *uncomp_data);

static int8_t reload_device_settings(const struct bme280_settings *settings, struct bme280_dev *dev);

#ifdef BME280_DOUBLE_ENABLE

static double compensate_pressure(const struct bme280_uncomp_data *uncomp_data,
                                  const struct bme280_calib_data *calib_data);

static double compensate_humidity(const struct bme280_uncomp_data *uncomp_data,
                                  const struct bme280_calib_data *calib_data);

static double compensate_temperature(const struct bme280_uncomp_data *uncomp_data,
                                     struct bme280_calib_data *calib_data);

#else

static int32_t compensate_temperature(const struct bme280_uncomp_data *uncomp_data,
                                      struct bme280_calib_data *calib_data);

static uint32_t compensate_pressure(const struct bme280_uncomp_data *uncomp_data,
                                    const struct bme280_calib_data *calib_data);

static uint32_t compensate_humidity(const struct bme280_uncomp_data *uncomp_data,
                                    const struct bme280_calib_data *calib_data);

#endif

static int8_t bme280_init(struct bme280_dev *dev)
{
    int8_t rslt;
    uint8_t chip_id = 0;

    /* Read the chip-id of bme280 sensor */
    rslt = bme280_get_regs(BME280_REG_CHIP_ID, &chip_id, 1, dev);

    /* Check for chip id validity */
    if (rslt == BME280_OK)
    {
        if (chip_id == BME280_CHIP_ID)
        {
            dev->chip_id = chip_id;

            /* Reset the sensor */
            rslt = bme280_soft_reset(dev);

            if (rslt == BME280_OK)
            {
                /* Read the calibration data */
                rslt = get_calib_data(dev);
            }
        }
        else
        {
            rslt = BME280_E_DEV_NOT_FOUND;
        }
    }

    return rslt;
}

static int8_t bme280_get_regs(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, struct bme280_dev *dev)
{
    int8_t rslt;

    /* Check for null pointer in the device structure */
    rslt = null_ptr_check(dev);

    if ((rslt == BME280_OK) && (reg_data != NULL))
    {
        /* If interface selected is SPI */
        if (dev->intf != BME280_I2C_INTF)
        {
            reg_addr = reg_addr | 0x80;
        }

        /* Read the data */
        dev->intf_rslt = dev->read(reg_addr, reg_data, len, dev->intf_ptr);

        /* Check for communication error */
        if (dev->intf_rslt != BME280_INTF_RET_SUCCESS)
        {
            rslt = BME280_E_COMM_FAIL;
        }
    }
    else
    {
        rslt = BME280_E_NULL_PTR;
    }

    return rslt;
}

static int8_t bme280_set_regs(uint8_t *reg_addr, const uint8_t *reg_data, uint32_t len, struct bme280_dev *dev)
{
    int8_t rslt;
    uint8_t temp_buff[20]; /* Typically not to write more than 10 registers */
    uint32_t temp_len;
    uint32_t reg_addr_cnt;

    if (len > BME280_MAX_LEN)
    {
        len = BME280_MAX_LEN;
    }

    /* Check for null pointer in the device structure */
    rslt = null_ptr_check(dev);

    /* Check for arguments validity */
    if ((rslt == BME280_OK) && (reg_addr != NULL) && (reg_data != NULL))
    {
        if (len != 0)
        {
            temp_buff[0] = reg_data[0];

            /* If interface selected is SPI */
            if (dev->intf != BME280_I2C_INTF)
            {
                for (reg_addr_cnt = 0; reg_addr_cnt < len; reg_addr_cnt++)
                {
                    reg_addr[reg_addr_cnt] = reg_addr[reg_addr_cnt] & 0x7F;
                }
            }

            /* Burst write mode */
            if (len > 1)
            {
                /* Interleave register address w.r.t data for
                 * burst write
                 */
                interleave_reg_addr(reg_addr, temp_buff, reg_data, len);
                temp_len = ((len * 2) - 1);
            }
            else
            {
                temp_len = len;
            }

            dev->intf_rslt = dev->write(reg_addr[0], temp_buff, temp_len, dev->intf_ptr);

            /* Check for communication error */
            if (dev->intf_rslt != BME280_INTF_RET_SUCCESS)
            {
                rslt = BME280_E_COMM_FAIL;
            }
        }
        else
        {
            rslt = BME280_E_INVALID_LEN;
        }
    }
    else
    {
        rslt = BME280_E_NULL_PTR;
    }

    return rslt;
}

static int8_t bme280_set_sensor_settings(uint8_t desired_settings,
                                  const struct bme280_settings *settings,
                                  struct bme280_dev *dev)
{
    int8_t rslt;
    uint8_t sensor_mode;

    if (settings != NULL)
    {
        rslt = bme280_get_sensor_mode(&sensor_mode, dev);

        if ((rslt == BME280_OK) && (sensor_mode != BME280_POWERMODE_SLEEP))
        {
            rslt = put_device_to_sleep(dev);
        }

        if (rslt == BME280_OK)
        {
            /* Check if user wants to change oversampling
             * settings
             */
            if (are_settings_changed(OVERSAMPLING_SETTINGS, desired_settings))
            {
                rslt = set_osr_settings(desired_settings, settings, dev);
            }

            /* Check if user wants to change filter and/or
             * standby settings
             */
            if ((rslt == BME280_OK) && are_settings_changed(FILTER_STANDBY_SETTINGS, desired_settings))
            {
                rslt = set_filter_standby_settings(desired_settings, settings, dev);
            }
        }
    }
    else
    {
        rslt = BME280_E_NULL_PTR;
    }

    return rslt;
}

static int8_t bme280_set_sensor_mode(uint8_t sensor_mode, struct bme280_dev *dev)
{
    int8_t rslt;
    uint8_t last_set_mode;

    rslt = bme280_get_sensor_mode(&last_set_mode, dev);

    /* If the sensor is not in sleep mode put the device to sleep
     * mode
     */
    if ((rslt == BME280_OK) && (last_set_mode != BME280_POWERMODE_SLEEP))
    {
        rslt = put_device_to_sleep(dev);
    }

    /* Set the power mode */
    if (rslt == BME280_OK)
    {
        rslt = write_power_mode(sensor_mode, dev);
    }

    return rslt;
}

static int8_t bme280_get_sensor_mode(uint8_t *sensor_mode, struct bme280_dev *dev)
{
    int8_t rslt;

    if (sensor_mode != NULL)
    {
        /* Read the power mode register */
        rslt = bme280_get_regs(BME280_REG_PWR_CTRL, sensor_mode, 1, dev);

        /* Assign the power mode to variable */
        *sensor_mode = BME280_GET_BITS_POS_0(*sensor_mode, BME280_SENSOR_MODE);
    }
    else
    {
        rslt = BME280_E_NULL_PTR;
    }

    return rslt;
}

static int8_t bme280_soft_reset(struct bme280_dev *dev)
{
    int8_t rslt;
    uint8_t reg_addr = BME280_REG_RESET;
    uint8_t status_reg = 0;
    uint8_t try_run = 5;

    /* 0xB6 is the soft reset command */
    uint8_t soft_rst_cmd = BME280_SOFT_RESET_COMMAND;

    /* Write the soft reset command in the sensor */
    rslt = bme280_set_regs(&reg_addr, &soft_rst_cmd, 1, dev);

    if (rslt == BME280_OK)
    {
        /* If NVM not copied yet, Wait for NVM to copy */
        do
        {
            /* As per data sheet - Table 1, startup time is 2 ms. */
            dev->delay_us(BME280_STARTUP_DELAY, dev->intf_ptr);
            rslt = bme280_get_regs(BME280_REG_STATUS, &status_reg, 1, dev);

        } while ((rslt == BME280_OK) && (try_run--) && (status_reg & BME280_STATUS_IM_UPDATE));

        if (status_reg & BME280_STATUS_IM_UPDATE)
        {
            rslt = BME280_E_NVM_COPY_FAILED;
        }
    }

    return rslt;
}

static int8_t bme280_get_sensor_data(uint8_t sensor_comp, struct bme280_data *comp_data, struct bme280_dev *dev)
{
    int8_t rslt;

    /* Array to store the pressure, temperature and humidity data read from
     * the sensor
     */
    uint8_t reg_data[BME280_LEN_P_T_H_DATA] = { 0 };
    struct bme280_uncomp_data uncomp_data = { 0 };

    if (comp_data != NULL)
    {
        /* Read the pressure and temperature data from the sensor */
        rslt = bme280_get_regs(BME280_REG_DATA, reg_data, BME280_LEN_P_T_H_DATA, dev);

        if (rslt == BME280_OK)
        {
            /* Parse the read data from the sensor */
            parse_sensor_data(reg_data, &uncomp_data);

            /* Compensate the pressure and/or temperature and/or
             * humidity data from the sensor
             */
            rslt = bme280_compensate_data(sensor_comp, &uncomp_data, comp_data, &dev->calib_data);
        }
    }
    else
    {
        rslt = BME280_E_NULL_PTR;
    }

    return rslt;
}

static int8_t bme280_compensate_data(uint8_t sensor_comp,
                              const struct bme280_uncomp_data *uncomp_data,
                              struct bme280_data *comp_data,
                              struct bme280_calib_data *calib_data)
{
    int8_t rslt = BME280_OK;

    if ((uncomp_data != NULL) && (comp_data != NULL) && (calib_data != NULL))
    {
        /* Initialize to zero */
        comp_data->temperature = 0;
        comp_data->pressure = 0;
        comp_data->humidity = 0;

        /* If pressure or temperature component is selected */
        if (sensor_comp & (BME280_PRESS | BME280_TEMP | BME280_HUM))
        {
            /* Compensate the temperature data */
            comp_data->temperature = compensate_temperature(uncomp_data, calib_data);
        }

        if (sensor_comp & BME280_PRESS)
        {
            /* Compensate the pressure data */
            comp_data->pressure = compensate_pressure(uncomp_data, calib_data);
        }

        if (sensor_comp & BME280_HUM)
        {
            /* Compensate the humidity data */
            comp_data->humidity = compensate_humidity(uncomp_data, calib_data);
        }
    }
    else
    {
        rslt = BME280_E_NULL_PTR;
    }

    return rslt;
}

static int8_t bme280_cal_meas_delay(uint32_t *max_delay, const struct bme280_settings *settings)
{
    int8_t rslt = BME280_OK;
    uint8_t temp_osr;
    uint8_t pres_osr;
    uint8_t hum_osr;

    /* Array to map OSR config register value to actual OSR */
    uint8_t osr_sett_to_act_osr[] = { 0, 1, 2, 4, 8, 16 };

    if ((settings != NULL) && (max_delay != NULL))
    {
        /* Mapping osr settings to the actual osr values e.g. 0b101 -> osr X16 */
        if (settings->osr_t <= BME280_OVERSAMPLING_16X)
        {
            temp_osr = osr_sett_to_act_osr[settings->osr_t];
        }
        else
        {
            temp_osr = BME280_OVERSAMPLING_MAX;
        }

        if (settings->osr_p <= BME280_OVERSAMPLING_16X)
        {
            pres_osr = osr_sett_to_act_osr[settings->osr_p];
        }
        else
        {
            pres_osr = BME280_OVERSAMPLING_MAX;
        }

        if (settings->osr_h <= BME280_OVERSAMPLING_16X)
        {
            hum_osr = osr_sett_to_act_osr[settings->osr_h];
        }
        else
        {
            hum_osr = BME280_OVERSAMPLING_MAX;
        }

        (*max_delay) =
            (uint32_t)((BME280_MEAS_OFFSET + (BME280_MEAS_DUR * temp_osr) +
                        ((BME280_MEAS_DUR * pres_osr) + BME280_PRES_HUM_MEAS_OFFSET) +
                        ((BME280_MEAS_DUR * hum_osr) + BME280_PRES_HUM_MEAS_OFFSET)));
    }
    else
    {
        rslt = BME280_E_NULL_PTR;
    }

    return rslt;
}

static int8_t set_osr_settings(uint8_t desired_settings, const struct bme280_settings *settings, struct bme280_dev *dev)
{
    int8_t rslt = BME280_W_INVALID_OSR_MACRO;

    if (desired_settings & BME280_SEL_OSR_HUM)
    {
        rslt = set_osr_humidity_settings(settings, dev);
    }

    if (desired_settings & (BME280_SEL_OSR_PRESS | BME280_SEL_OSR_TEMP))
    {
        rslt = set_osr_press_temp_settings(desired_settings, settings, dev);
    }

    return rslt;
}

static int8_t set_osr_humidity_settings(const struct bme280_settings *settings, struct bme280_dev *dev)
{
    int8_t rslt;
    uint8_t ctrl_hum;
    uint8_t ctrl_meas;
    uint8_t reg_addr = BME280_REG_CTRL_HUM;

    ctrl_hum = settings->osr_h & BME280_CTRL_HUM_MSK;

    /* Write the humidity control value in the register */
    rslt = bme280_set_regs(&reg_addr, &ctrl_hum, 1, dev);

    /* Humidity related changes will be only effective after a
     * write operation to ctrl_meas register
     */
    if (rslt == BME280_OK)
    {
        reg_addr = BME280_REG_CTRL_MEAS;
        rslt = bme280_get_regs(reg_addr, &ctrl_meas, 1, dev);

        if (rslt == BME280_OK)
        {
            rslt = bme280_set_regs(&reg_addr, &ctrl_meas, 1, dev);
        }
    }

    return rslt;
}

static int8_t set_osr_press_temp_settings(uint8_t desired_settings,
                                          const struct bme280_settings *settings,
                                          struct bme280_dev *dev)
{
    int8_t rslt;
    uint8_t reg_addr = BME280_REG_CTRL_MEAS;
    uint8_t reg_data;

    rslt = bme280_get_regs(reg_addr, &reg_data, 1, dev);

    if (rslt == BME280_OK)
    {
        if (desired_settings & BME280_SEL_OSR_PRESS)
        {
            fill_osr_press_settings(&reg_data, settings);
        }

        if (desired_settings & BME280_SEL_OSR_TEMP)
        {
            fill_osr_temp_settings(&reg_data, settings);
        }

        /* Write the oversampling settings in the register */
        rslt = bme280_set_regs(&reg_addr, &reg_data, 1, dev);
    }

    return rslt;
}

static int8_t set_filter_standby_settings(uint8_t desired_settings,
                                          const struct bme280_settings *settings,
                                          struct bme280_dev *dev)
{
    int8_t rslt;
    uint8_t reg_addr = BME280_REG_CONFIG;
    uint8_t reg_data;

    rslt = bme280_get_regs(reg_addr, &reg_data, 1, dev);

    if (rslt == BME280_OK)
    {
        if (desired_settings & BME280_SEL_FILTER)
        {
            fill_filter_settings(&reg_data, settings);
        }

        if (desired_settings & BME280_SEL_STANDBY)
        {
            fill_standby_settings(&reg_data, settings);
        }

        /* Write the oversampling settings in the register */
        rslt = bme280_set_regs(&reg_addr, &reg_data, 1, dev);
    }

    return rslt;
}

static void fill_filter_settings(uint8_t *reg_data, const struct bme280_settings *settings)
{
    *reg_data = BME280_SET_BITS(*reg_data, BME280_FILTER, settings->filter);
}

static void fill_standby_settings(uint8_t *reg_data, const struct bme280_settings *settings)
{
    *reg_data = BME280_SET_BITS(*reg_data, BME280_STANDBY, settings->standby_time);
}

static void fill_osr_press_settings(uint8_t *reg_data, const struct bme280_settings *settings)
{
    *reg_data = BME280_SET_BITS(*reg_data, BME280_CTRL_PRESS, settings->osr_p);
}

static void fill_osr_temp_settings(uint8_t *reg_data, const struct bme280_settings *settings)
{
    *reg_data = BME280_SET_BITS(*reg_data, BME280_CTRL_TEMP, settings->osr_t);
}

static void parse_device_settings(const uint8_t *reg_data, struct bme280_settings *settings)
{
    settings->osr_h = BME280_GET_BITS_POS_0(reg_data[0], BME280_CTRL_HUM);
    settings->osr_p = BME280_GET_BITS(reg_data[2], BME280_CTRL_PRESS);
    settings->osr_t = BME280_GET_BITS(reg_data[2], BME280_CTRL_TEMP);
    settings->filter = BME280_GET_BITS(reg_data[3], BME280_FILTER);
    settings->standby_time = BME280_GET_BITS(reg_data[3], BME280_STANDBY);
}

static void parse_sensor_data(const uint8_t *reg_data, struct bme280_uncomp_data *uncomp_data)
{
    /* Variables to store the sensor data */
    uint32_t data_xlsb;
    uint32_t data_lsb;
    uint32_t data_msb;

    /* Store the parsed register values for pressure data */
    data_msb = (uint32_t)reg_data[0] << BME280_12_BIT_SHIFT;
    data_lsb = (uint32_t)reg_data[1] << BME280_4_BIT_SHIFT;
    data_xlsb = (uint32_t)reg_data[2] >> BME280_4_BIT_SHIFT;
    uncomp_data->pressure = data_msb | data_lsb | data_xlsb;

    /* Store the parsed register values for temperature data */
    data_msb = (uint32_t)reg_data[3] << BME280_12_BIT_SHIFT;
    data_lsb = (uint32_t)reg_data[4] << BME280_4_BIT_SHIFT;
    data_xlsb = (uint32_t)reg_data[5] >> BME280_4_BIT_SHIFT;
    uncomp_data->temperature = data_msb | data_lsb | data_xlsb;

    /* Store the parsed register values for humidity data */
    data_msb = (uint32_t)reg_data[6] << BME280_8_BIT_SHIFT;
    data_lsb = (uint32_t)reg_data[7];
    uncomp_data->humidity = data_msb | data_lsb;
}

static int8_t write_power_mode(uint8_t sensor_mode, struct bme280_dev *dev)
{
    int8_t rslt;
    uint8_t reg_addr = BME280_REG_PWR_CTRL;

    /* Variable to store the value read from power mode register */
    uint8_t sensor_mode_reg_val;

    /* Read the power mode register */
    rslt = bme280_get_regs(reg_addr, &sensor_mode_reg_val, 1, dev);

    /* Set the power mode */
    if (rslt == BME280_OK)
    {
        sensor_mode_reg_val = BME280_SET_BITS_POS_0(sensor_mode_reg_val, BME280_SENSOR_MODE, sensor_mode);

        /* Write the power mode in the register */
        rslt = bme280_set_regs(&reg_addr, &sensor_mode_reg_val, 1, dev);
    }

    return rslt;
}

static int8_t put_device_to_sleep(struct bme280_dev *dev)
{
    int8_t rslt;
    uint8_t reg_data[4];
    struct bme280_settings settings;

    rslt = bme280_get_regs(BME280_REG_CTRL_HUM, reg_data, 4, dev);

    if (rslt == BME280_OK)
    {
        parse_device_settings(reg_data, &settings);
        rslt = bme280_soft_reset(dev);

        if (rslt == BME280_OK)
        {
            rslt = reload_device_settings(&settings, dev);
        }
    }

    return rslt;
}

static int8_t reload_device_settings(const struct bme280_settings *settings, struct bme280_dev *dev)
{
    int8_t rslt;

    rslt = set_osr_settings(BME280_SEL_ALL_SETTINGS, settings, dev);

    if (rslt == BME280_OK)
    {
        rslt = set_filter_standby_settings(BME280_SEL_ALL_SETTINGS, settings, dev);
    }

    return rslt;
}

#ifdef BME280_DOUBLE_ENABLE

static double compensate_temperature(const struct bme280_uncomp_data *uncomp_data, struct bme280_calib_data *calib_data)
{
    double var1;
    double var2;
    double temperature;
    double temperature_min = -40;
    double temperature_max = 85;

    var1 = (((double)uncomp_data->temperature) / 16384.0 - ((double)calib_data->dig_t1) / 1024.0);
    var1 = var1 * ((double)calib_data->dig_t2);
    var2 = (((double)uncomp_data->temperature) / 131072.0 - ((double)calib_data->dig_t1) / 8192.0);
    var2 = (var2 * var2) * ((double)calib_data->dig_t3);
    calib_data->t_fine = (int32_t)(var1 + var2);
    temperature = (var1 + var2) / 5120.0;

    if (temperature < temperature_min)
    {
        temperature = temperature_min;
    }
    else if (temperature > temperature_max)
    {
        temperature = temperature_max;
    }

    return temperature;
}

static double compensate_pressure(const struct bme280_uncomp_data *uncomp_data,
                                  const struct bme280_calib_data *calib_data)
{
    double var1;
    double var2;
    double var3;
    double pressure;
    double pressure_min = 30000.0;
    double pressure_max = 110000.0;

    var1 = ((double)calib_data->t_fine / 2.0) - 64000.0;
    var2 = var1 * var1 * ((double)calib_data->dig_p6) / 32768.0;
    var2 = var2 + var1 * ((double)calib_data->dig_p5) * 2.0;
    var2 = (var2 / 4.0) + (((double)calib_data->dig_p4) * 65536.0);
    var3 = ((double)calib_data->dig_p3) * var1 * var1 / 524288.0;
    var1 = (var3 + ((double)calib_data->dig_p2) * var1) / 524288.0;
    var1 = (1.0 + var1 / 32768.0) * ((double)calib_data->dig_p1);

    /* Avoid exception caused by division by zero */
    if (var1 > (0.0))
    {
        pressure = 1048576.0 - (double) uncomp_data->pressure;
        pressure = (pressure - (var2 / 4096.0)) * 6250.0 / var1;
        var1 = ((double)calib_data->dig_p9) * pressure * pressure / 2147483648.0;
        var2 = pressure * ((double)calib_data->dig_p8) / 32768.0;
        pressure = pressure + (var1 + var2 + ((double)calib_data->dig_p7)) / 16.0;

        if (pressure < pressure_min)
        {
            pressure = pressure_min;
        }
        else if (pressure > pressure_max)
        {
            pressure = pressure_max;
        }
    }
    else /* Invalid case */
    {
        pressure = pressure_min;
    }

    return pressure;
}

static double compensate_humidity(const struct bme280_uncomp_data *uncomp_data,
                                  const struct bme280_calib_data *calib_data)
{
    double humidity;
    double humidity_min = 0.0;
    double humidity_max = 100.0;
    double var1;
    double var2;
    double var3;
    double var4;
    double var5;
    double var6;

    var1 = ((double)calib_data->t_fine) - 76800.0;
    var2 = (((double)calib_data->dig_h4) * 64.0 + (((double)calib_data->dig_h5) / 16384.0) * var1);
    var3 = uncomp_data->humidity - var2;
    var4 = ((double)calib_data->dig_h2) / 65536.0;
    var5 = (1.0 + (((double)calib_data->dig_h3) / 67108864.0) * var1);
    var6 = 1.0 + (((double)calib_data->dig_h6) / 67108864.0) * var1 * var5;
    var6 = var3 * var4 * (var5 * var6);
    humidity = var6 * (1.0 - ((double)calib_data->dig_h1) * var6 / 524288.0);

    if (humidity > humidity_max)
    {
        humidity = humidity_max;
    }
    else if (humidity < humidity_min)
    {
        humidity = humidity_min;
    }

    return humidity;
}

#else

static int32_t compensate_temperature(const struct bme280_uncomp_data *uncomp_data,
                                      struct bme280_calib_data *calib_data)
{
    int32_t var1;
    int32_t var2;
    int32_t temperature;
    int32_t temperature_min = -4000;
    int32_t temperature_max = 8500;

    var1 = (int32_t)((uncomp_data->temperature / 8) - ((int32_t)calib_data->dig_t1 * 2));
    var1 = (var1 * ((int32_t)calib_data->dig_t2)) / 2048;
    var2 = (int32_t)((uncomp_data->temperature / 16) - ((int32_t)calib_data->dig_t1));
    var2 = (((var2 * var2) / 4096) * ((int32_t)calib_data->dig_t3)) / 16384;
    calib_data->t_fine = var1 + var2;
    temperature = (calib_data->t_fine * 5 + 128) / 256;

    if (temperature < temperature_min)
    {
        temperature = temperature_min;
    }
    else if (temperature > temperature_max)
    {
        temperature = temperature_max;
    }

    return temperature;
}
#ifndef BME280_32BIT_ENABLE /* 64 bit compensation for pressure data */

static uint32_t compensate_pressure(const struct bme280_uncomp_data *uncomp_data,
                                    const struct bme280_calib_data *calib_data)
{
    int64_t var1;
    int64_t var2;
    int64_t var3;
    int64_t var4;
    uint32_t pressure;
    uint32_t pressure_min = 3000000;
    uint32_t pressure_max = 11000000;

    var1 = ((int64_t)calib_data->t_fine) - 128000;
    var2 = var1 * var1 * (int64_t)calib_data->dig_p6;
    var2 = var2 + ((var1 * (int64_t)calib_data->dig_p5) * 131072);
    var2 = var2 + (((int64_t)calib_data->dig_p4) * 34359738368);
    var1 = ((var1 * var1 * (int64_t)calib_data->dig_p3) / 256) + ((var1 * ((int64_t)calib_data->dig_p2) * 4096));
    var3 = ((int64_t)1) * 140737488355328;
    var1 = (var3 + var1) * ((int64_t)calib_data->dig_p1) / 8589934592;

    /* To avoid divide by zero exception */
    if (var1 != 0)
    {
        var4 = 1048576 - uncomp_data->pressure;
        var4 = (((var4 * INT64_C(2147483648)) - var2) * 3125) / var1;
        var1 = (((int64_t)calib_data->dig_p9) * (var4 / 8192) * (var4 / 8192)) / 33554432;
        var2 = (((int64_t)calib_data->dig_p8) * var4) / 524288;
        var4 = ((var4 + var1 + var2) / 256) + (((int64_t)calib_data->dig_p7) * 16);
        pressure = (uint32_t)(((var4 / 2) * 100) / 128);

        if (pressure < pressure_min)
        {
            pressure = pressure_min;
        }
        else if (pressure > pressure_max)
        {
            pressure = pressure_max;
        }
    }
    else
    {
        pressure = pressure_min;
    }

    return pressure;
}
#else /* 32 bit compensation for pressure data */

static uint32_t compensate_pressure(const struct bme280_uncomp_data *uncomp_data,
                                    const struct bme280_calib_data *calib_data)
{
    int32_t var1;
    int32_t var2;
    int32_t var3;
    int32_t var4;
    uint32_t var5;
    uint32_t pressure;
    uint32_t pressure_min = 30000;
    uint32_t pressure_max = 110000;

    var1 = (((int32_t)calib_data->t_fine) / 2) - (int32_t)64000;
    var2 = (((var1 / 4) * (var1 / 4)) / 2048) * ((int32_t)calib_data->dig_p6);
    var2 = var2 + ((var1 * ((int32_t)calib_data->dig_p5)) * 2);
    var2 = (var2 / 4) + (((int32_t)calib_data->dig_p4) * 65536);
    var3 = (calib_data->dig_p3 * (((var1 / 4) * (var1 / 4)) / 8192)) / 8;
    var4 = (((int32_t)calib_data->dig_p2) * var1) / 2;
    var1 = (var3 + var4) / 262144;
    var1 = (((32768 + var1)) * ((int32_t)calib_data->dig_p1)) / 32768;

    /* Avoid exception caused by division by zero */
    if (var1)
    {
        var5 = (uint32_t)((uint32_t)1048576) - uncomp_data->pressure;
        pressure = ((uint32_t)(var5 - (uint32_t)(var2 / 4096))) * 3125;

        if (pressure < 0x80000000)
        {
            pressure = (pressure << 1) / ((uint32_t)var1);
        }
        else
        {
            pressure = (pressure / (uint32_t)var1) * 2;
        }

        var1 = (((int32_t)calib_data->dig_p9) * ((int32_t)(((pressure / 8) * (pressure / 8)) / 8192))) / 4096;
        var2 = (((int32_t)(pressure / 4)) * ((int32_t)calib_data->dig_p8)) / 8192;
        pressure = (uint32_t)((int32_t)pressure + ((var1 + var2 + calib_data->dig_p7) / 16));

        if (pressure < pressure_min)
        {
            pressure = pressure_min;
        }
        else if (pressure > pressure_max)
        {
            pressure = pressure_max;
        }
    }
    else
    {
        pressure = pressure_min;
    }

    return pressure;
}
#endif

static uint32_t compensate_humidity(const struct bme280_uncomp_data *uncomp_data,
                                    const struct bme280_calib_data *calib_data)
{
    int32_t var1;
    int32_t var2;
    int32_t var3;
    int32_t var4;
    int32_t var5;
    uint32_t humidity;
    uint32_t humidity_max = 102400;

    var1 = calib_data->t_fine - ((int32_t)76800);
    var2 = (int32_t)(uncomp_data->humidity * 16384);
    var3 = (int32_t)(((int32_t)calib_data->dig_h4) * 1048576);
    var4 = ((int32_t)calib_data->dig_h5) * var1;
    var5 = (((var2 - var3) - var4) + (int32_t)16384) / 32768;
    var2 = (var1 * ((int32_t)calib_data->dig_h6)) / 1024;
    var3 = (var1 * ((int32_t)calib_data->dig_h3)) / 2048;
    var4 = ((var2 * (var3 + (int32_t)32768)) / 1024) + (int32_t)2097152;
    var2 = ((var4 * ((int32_t)calib_data->dig_h2)) + 8192) / 16384;
    var3 = var5 * var2;
    var4 = ((var3 / 32768) * (var3 / 32768)) / 128;
    var5 = var3 - ((var4 * ((int32_t)calib_data->dig_h1)) / 16);
    var5 = (var5 < 0 ? 0 : var5);
    var5 = (var5 > 419430400 ? 419430400 : var5);
    humidity = (uint32_t)(var5 / 4096);

    if (humidity > humidity_max)
    {
        humidity = humidity_max;
    }

    return humidity;
}
#endif

static int8_t get_calib_data(struct bme280_dev *dev)
{
    int8_t rslt;
    uint8_t reg_addr = BME280_REG_TEMP_PRESS_CALIB_DATA;

    /* Array to store calibration data */
    uint8_t calib_data[BME280_LEN_TEMP_PRESS_CALIB_DATA] = { 0 };

    /* Read the calibration data from the sensor */
    rslt = bme280_get_regs(reg_addr, calib_data, BME280_LEN_TEMP_PRESS_CALIB_DATA, dev);

    if (rslt == BME280_OK)
    {
        /* Parse temperature and pressure calibration data and store
         * it in device structure
         */
        parse_temp_press_calib_data(calib_data, dev);
        reg_addr = BME280_REG_HUMIDITY_CALIB_DATA;

        /* Read the humidity calibration data from the sensor */
        rslt = bme280_get_regs(reg_addr, calib_data, BME280_LEN_HUMIDITY_CALIB_DATA, dev);

        if (rslt == BME280_OK)
        {
            /* Parse humidity calibration data and store it in
             * device structure
             */
            parse_humidity_calib_data(calib_data, dev);
        }
    }

    return rslt;
}

static void interleave_reg_addr(const uint8_t *reg_addr, uint8_t *temp_buff, const uint8_t *reg_data, uint32_t len)
{
    uint32_t index;

    for (index = 1; index < len; index++)
    {
        temp_buff[(index * 2) - 1] = reg_addr[index];
        temp_buff[index * 2] = reg_data[index];
    }
}

static void parse_temp_press_calib_data(const uint8_t *reg_data, struct bme280_dev *dev)
{
    struct bme280_calib_data *calib_data = &dev->calib_data;

    calib_data->dig_t1 = BME280_CONCAT_BYTES(reg_data[1], reg_data[0]);
    calib_data->dig_t2 = (int16_t)BME280_CONCAT_BYTES(reg_data[3], reg_data[2]);
    calib_data->dig_t3 = (int16_t)BME280_CONCAT_BYTES(reg_data[5], reg_data[4]);
    calib_data->dig_p1 = BME280_CONCAT_BYTES(reg_data[7], reg_data[6]);
    calib_data->dig_p2 = (int16_t)BME280_CONCAT_BYTES(reg_data[9], reg_data[8]);
    calib_data->dig_p3 = (int16_t)BME280_CONCAT_BYTES(reg_data[11], reg_data[10]);
    calib_data->dig_p4 = (int16_t)BME280_CONCAT_BYTES(reg_data[13], reg_data[12]);
    calib_data->dig_p5 = (int16_t)BME280_CONCAT_BYTES(reg_data[15], reg_data[14]);
    calib_data->dig_p6 = (int16_t)BME280_CONCAT_BYTES(reg_data[17], reg_data[16]);
    calib_data->dig_p7 = (int16_t)BME280_CONCAT_BYTES(reg_data[19], reg_data[18]);
    calib_data->dig_p8 = (int16_t)BME280_CONCAT_BYTES(reg_data[21], reg_data[20]);
    calib_data->dig_p9 = (int16_t)BME280_CONCAT_BYTES(reg_data[23], reg_data[22]);
    calib_data->dig_h1 = reg_data[25];
}

static void parse_humidity_calib_data(const uint8_t *reg_data, struct bme280_dev *dev)
{
    struct bme280_calib_data *calib_data = &dev->calib_data;
    int16_t dig_h4_lsb;
    int16_t dig_h4_msb;
    int16_t dig_h5_lsb;
    int16_t dig_h5_msb;

    calib_data->dig_h2 = (int16_t)BME280_CONCAT_BYTES(reg_data[1], reg_data[0]);
    calib_data->dig_h3 = reg_data[2];
    dig_h4_msb = (int16_t)(int8_t)reg_data[3] * 16;
    dig_h4_lsb = (int16_t)(reg_data[4] & 0x0F);
    calib_data->dig_h4 = dig_h4_msb | dig_h4_lsb;
    dig_h5_msb = (int16_t)(int8_t)reg_data[5] * 16;
    dig_h5_lsb = (int16_t)(reg_data[4] >> 4);
    calib_data->dig_h5 = dig_h5_msb | dig_h5_lsb;
    calib_data->dig_h6 = (int8_t)reg_data[6];
}

static uint8_t are_settings_changed(uint8_t sub_settings, uint8_t desired_settings)
{
    uint8_t settings_changed = FALSE;

    if (sub_settings & desired_settings)
    {
        /* User wants to modify this particular settings */
        settings_changed = TRUE;
    }
    else
    {
        /* User don't want to modify this particular settings */
        settings_changed = FALSE;
    }

    return settings_changed;
}

static int8_t null_ptr_check(const struct bme280_dev *dev)
{
    int8_t rslt;

    if ((dev == NULL) || (dev->read == NULL) || (dev->write == NULL) || (dev->delay_us == NULL))
    {
        /* Device structure pointer is not valid */
        rslt = BME280_E_NULL_PTR;
    }
    else
    {
        /* Device structure is fine */
        rslt = BME280_OK;
    }

    return rslt;
}

/* STM32 HAL adapter and forced-mode measurement flow. */

/* The embedded Bosch code uses its default double compensation setting.
 * A global project define selecting an integer Bosch ABI would change units
 * and structure layout. Fail at build time instead of silently mis-scaling.
 */
#if !defined(BME280_DOUBLE_ENABLE) || defined(BME280_32BIT_ENABLE) || defined(BME280_64BIT_ENABLE)
#error "Do not select Bosch integer compensation for this self-contained driver."
#endif

#define BME280_BUSY_FLAGS UINT8_C(0x09) /* status.measuring | status.im_update */
#define BME280_MODE_MASK  UINT8_C(0x03)

typedef struct
{
    I2C_HandleTypeDef *i2c;
    uint8_t address_7bit;
    uint8_t initialized;
    uint8_t measurement_pending;
    struct bme280_dev dev;
    struct bme280_settings settings;
    uint32_t measurement_us;
    uint32_t minimum_wait_ms;
    uint32_t started_at_ms;
    BME280_Diagnostics_t diagnostics;
} BME280_Context_t;

static BME280_Context_t sensor;

/* The six internal helpers described in the project plan. */
static BME280_INTF_RET_TYPE BME280_I2C_Read(uint8_t reg, uint8_t *data,
                                          uint32_t length, void *context);
static BME280_INTF_RET_TYPE BME280_I2C_Write(uint8_t reg, const uint8_t *data,
                                           uint32_t length, void *context);
static void BME280_DelayUs(uint32_t period_us, void *context);
static BME280_Status_t BME280_StartMeasurement(void);
static BME280_Status_t BME280_WaitForMeasurement(void);
static BME280_Status_t BME280_ReadData(BME280_Data_t *data);

static void BME280_ClearDiagnostics(void)
{
    sensor.diagnostics.bosch_result = BME280_OK;
    sensor.diagnostics.hal_status = HAL_OK;
    sensor.diagnostics.hal_error = HAL_I2C_ERROR_NONE;
}

static BME280_Status_t BME280_FromBosch(int8_t result)
{
    sensor.diagnostics.bosch_result = result;
    if (result == BME280_OK)
    {
        return BME280_STATUS_OK;
    }
    if (sensor.diagnostics.hal_status == HAL_TIMEOUT)
    {
        return BME280_STATUS_TIMEOUT;
    }
    if (result == BME280_E_COMM_FAIL)
    {
        return BME280_STATUS_I2C_ERROR;
    }
    if (result == BME280_E_DEV_NOT_FOUND)
    {
        return BME280_STATUS_WRONG_CHIP_ID;
    }
    return BME280_STATUS_DRIVER_ERROR;
}

/* A failed operation may have reached the sensor despite a missing ACK/STOP.
 * Reinitialization restores a known state before the next measurement.
 */
static BME280_Status_t BME280_Invalidate(BME280_Status_t result)
{
    sensor.initialized = 0U;
    sensor.measurement_pending = 0U;
    return result;
}

static BME280_INTF_RET_TYPE BME280_I2C_Read(uint8_t reg, uint8_t *data,
                                          uint32_t length, void *context)
{
    BME280_Context_t *ctx = (BME280_Context_t *)context;
    if ((ctx == NULL) || (ctx->i2c == NULL) || (data == NULL) ||
        (length == 0U) || (length > UINT16_MAX))
    {
        return (BME280_INTF_RET_TYPE)-1;
    }
    ctx->diagnostics.hal_status = HAL_I2C_Mem_Read(
        ctx->i2c, (uint16_t)((uint16_t)ctx->address_7bit << 1U),
        reg, I2C_MEMADD_SIZE_8BIT, data, (uint16_t)length,
        BME280_I2C_TIMEOUT_MS);
    ctx->diagnostics.hal_error = HAL_I2C_GetError(ctx->i2c);
    return (ctx->diagnostics.hal_status == HAL_OK) ?
        BME280_INTF_RET_SUCCESS : (BME280_INTF_RET_TYPE)-1;
}

static BME280_INTF_RET_TYPE BME280_I2C_Write(uint8_t reg, const uint8_t *data,
                                           uint32_t length, void *context)
{
    BME280_Context_t *ctx = (BME280_Context_t *)context;
    if ((ctx == NULL) || (ctx->i2c == NULL) || (data == NULL) ||
        (length == 0U) || (length > UINT16_MAX))
    {
        return (BME280_INTF_RET_TYPE)-1;
    }
    /* Legacy HAL declares a mutable pointer but does not modify TX data. */
    ctx->diagnostics.hal_status = HAL_I2C_Mem_Write(
        ctx->i2c, (uint16_t)((uint16_t)ctx->address_7bit << 1U),
        reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)data, (uint16_t)length,
        BME280_I2C_TIMEOUT_MS);
    ctx->diagnostics.hal_error = HAL_I2C_GetError(ctx->i2c);
    return (ctx->diagnostics.hal_status == HAL_OK) ?
        BME280_INTF_RET_SUCCESS : (BME280_INTF_RET_TYPE)-1;
}

static void BME280_DelayUs(uint32_t period_us, void *context)
{
    uint32_t milliseconds;
    (void)context;
    if (period_us == 0U)
    {
        return;
    }
    /* Minimum delay, rounded UP; does not require a dedicated microsecond timer.
     * Exact us timing is unnecessary for the Bosch startup/settling waits.
     * Division first avoids overflow in a (period_us + 999) expression.
     */
    milliseconds = period_us / 1000U;
    if ((period_us % 1000U) != 0U)
    {
        ++milliseconds;
    }
    HAL_Delay(milliseconds);
}

/* Read 0xF2..0xF5: ctrl_hum, status, ctrl_meas, config. */
static BME280_Status_t BME280_ReadState(uint8_t state[4])
{
    return BME280_FromBosch(bme280_get_regs(BME280_REG_CTRL_HUM, state, 4U,
                                            &sensor.dev));
}

static uint8_t BME280_ConfigMatches(const uint8_t state[4])
{
    return (uint8_t)(((state[0] & 0x07U) == sensor.settings.osr_h) &&
        (((state[2] >> 5U) & 0x07U) == sensor.settings.osr_t) &&
        (((state[2] >> 2U) & 0x07U) == sensor.settings.osr_p) &&
        (((state[3] >> 2U) & 0x07U) == sensor.settings.filter));
}

BME280_Status_t BME280_Init(I2C_HandleTypeDef *hi2c, uint8_t address_7bit)
{
    BME280_Status_t result;
    uint8_t state[4];
    if ((hi2c == NULL) ||
        ((address_7bit != BME280_ADDRESS_LOW) && (address_7bit != BME280_ADDRESS_HIGH)))
    {
        return BME280_STATUS_INVALID_ARGUMENT;
    }

    memset(&sensor, 0, sizeof(sensor));
    sensor.i2c = hi2c;
    sensor.address_7bit = address_7bit;
    sensor.dev.intf = BME280_I2C_INTF;
    sensor.dev.intf_ptr = &sensor;
    sensor.dev.read = BME280_I2C_Read;
    sensor.dev.write = BME280_I2C_Write;
    sensor.dev.delay_us = BME280_DelayUs;
    BME280_ClearDiagnostics();

    /* Supply must already be stable. This also covers power-on startup. */
    BME280_DelayUs(5000U, &sensor);
    sensor.diagnostics.hal_status = HAL_I2C_IsDeviceReady(
        hi2c, (uint16_t)((uint16_t)address_7bit << 1U), 2U, BME280_I2C_TIMEOUT_MS);
    sensor.diagnostics.hal_error = HAL_I2C_GetError(hi2c);
    if (sensor.diagnostics.hal_status != HAL_OK)
    {
        return (sensor.diagnostics.hal_status == HAL_TIMEOUT) ?
            BME280_STATUS_TIMEOUT : BME280_STATUS_I2C_ERROR;
    }

    /* Bosch checks ID=0x60, resets the device, waits for NVM, loads calibration. */
    result = BME280_FromBosch(bme280_init(&sensor.dev));
    if (result != BME280_STATUS_OK)
    {
        return result;
    }
    if (sensor.dev.calib_data.dig_p1 == 0U)
    {
        return BME280_STATUS_DATA_ERROR; /* Invalid pressure calibration divisor. */
    }

    sensor.settings.osr_t = BME280_OVERSAMPLING_1X;
    sensor.settings.osr_p = BME280_OVERSAMPLING_1X;
    sensor.settings.osr_h = BME280_OVERSAMPLING_1X;
    sensor.settings.filter = BME280_FILTER_COEFF_OFF;
    sensor.settings.standby_time = BME280_STANDBY_TIME_0_5_MS; /* Ignored in forced mode. */

    /* Bosch handles the required ctrl_hum -> ctrl_meas write order. */
    result = BME280_FromBosch(bme280_set_sensor_settings(
        BME280_SEL_ALL_SETTINGS, &sensor.settings, &sensor.dev));
    if (result != BME280_STATUS_OK)
    {
        return result;
    }
    result = BME280_FromBosch(bme280_cal_meas_delay(
        &sensor.measurement_us, &sensor.settings));
    if (result != BME280_STATUS_OK)
    {
        return result;
    }
    /* +1 ms protects against sampling HAL_GetTick() near a tick boundary.
     * All x1: Bosch maximum = 9300 us, earliest elapsed-tick threshold = 11 ms.
     */
    sensor.minimum_wait_ms = (sensor.measurement_us + 999U) / 1000U + 1U;

    result = BME280_ReadState(state);
    if (result != BME280_STATUS_OK)
    {
        return result;
    }
    if ((BME280_ConfigMatches(state) == 0U) ||
        ((state[2] & BME280_MODE_MASK) != BME280_MODE_SLEEP))
    {
        return BME280_STATUS_CONFIG_LOST;
    }
    sensor.initialized = 1U;
    return BME280_STATUS_OK;
}

static BME280_Status_t BME280_StartMeasurement(void)
{
    uint8_t state[4];
    BME280_Status_t result = BME280_ReadState(state);
    if (result != BME280_STATUS_OK)
    {
        return result;
    }
    if (BME280_ConfigMatches(state) == 0U)
    {
        return BME280_STATUS_CONFIG_LOST;
    }
    if (((state[1] & BME280_BUSY_FLAGS) != 0U) ||
        ((state[2] & BME280_MODE_MASK) != BME280_MODE_SLEEP))
    {
        return BME280_STATUS_BUSY;
    }

    result = BME280_FromBosch(bme280_set_sensor_mode(BME280_POWERMODE_FORCED,
                                                     &sensor.dev));
    if (result == BME280_STATUS_OK)
    {
        sensor.started_at_ms = HAL_GetTick();
        sensor.measurement_pending = 1U;
    }
    return result;
}

static BME280_Status_t BME280_WaitForMeasurement(void)
{
    uint8_t state[4];
    BME280_Status_t result;
    const uint32_t deadline_ms = sensor.minimum_wait_ms + BME280_MEASUREMENT_MARGIN_MS;
    for (;;)
    {
        uint32_t elapsed = (uint32_t)(HAL_GetTick() - sensor.started_at_ms);
        if (elapsed > deadline_ms)
        {
            return BME280_STATUS_TIMEOUT;
        }
        if (elapsed >= sensor.minimum_wait_ms)
        {
            result = BME280_ReadState(state);
            if (result != BME280_STATUS_OK)
            {
                return result;
            }
            if ((uint32_t)(HAL_GetTick() - sensor.started_at_ms) > deadline_ms)
            {
                return BME280_STATUS_TIMEOUT;
            }
            if (BME280_ConfigMatches(state) == 0U)
            {
                return BME280_STATUS_CONFIG_LOST;
            }
            if (((state[1] & BME280_BUSY_FLAGS) == 0U) &&
                ((state[2] & BME280_MODE_MASK) == BME280_MODE_SLEEP))
            {
                return BME280_STATUS_OK;
            }
        }
        /* Avoid mistaking the initial measuring=0 before conversion starts
         * for a completed measurement. Poll only after minimum_wait_ms.
         */
        HAL_Delay(1U);
    }
}

static BME280_Status_t BME280_ReadData(BME280_Data_t *data)
{
    struct bme280_data compensated;
    BME280_Data_t fresh;
    BME280_Status_t result;
    if (sensor.measurement_pending == 0U)
    {
        return BME280_STATUS_DRIVER_ERROR;
    }
    /* Bosch uses one 8-byte burst, then temperature-dependent compensation. */
    result = BME280_FromBosch(bme280_get_sensor_data(BME280_ALL, &compensated,
                                                     &sensor.dev));
    if (result != BME280_STATUS_OK)
    {
        return result;
    }
    if (!isfinite(compensated.temperature) || !isfinite(compensated.pressure) ||
        !isfinite(compensated.humidity) || (compensated.pressure <= 0.0))
    {
        return BME280_STATUS_DATA_ERROR;
    }
    fresh.temperature_c = (float)compensated.temperature;
    fresh.pressure_hpa = (float)(compensated.pressure / 100.0);
    fresh.humidity_percent = (float)compensated.humidity;
    *data = fresh; /* Commit only after EVERY step succeeded. */
    sensor.measurement_pending = 0U;
    return BME280_STATUS_OK;
}

BME280_Status_t BME280_ReadOnce(BME280_Data_t *data)
{
    BME280_Status_t result;
    if (data == NULL)
    {
        return BME280_STATUS_INVALID_ARGUMENT;
    }
    if (sensor.initialized == 0U)
    {
        return BME280_STATUS_NOT_INITIALIZED;
    }
    BME280_ClearDiagnostics();
    result = BME280_StartMeasurement();
    if (result == BME280_STATUS_OK)
    {
        result = BME280_WaitForMeasurement();
    }
    if (result == BME280_STATUS_OK)
    {
        result = BME280_ReadData(data);
    }
    return (result == BME280_STATUS_OK) ? result : BME280_Invalidate(result);
}

BME280_Status_t BME280_GetMode(uint8_t *mode)
{
    uint8_t value = 0U;
    BME280_Status_t result;
    if (mode == NULL)
    {
        return BME280_STATUS_INVALID_ARGUMENT;
    }
    if (sensor.initialized == 0U)
    {
        return BME280_STATUS_NOT_INITIALIZED;
    }
    BME280_ClearDiagnostics();
    result = BME280_FromBosch(bme280_get_sensor_mode(&value, &sensor.dev));
    if (result != BME280_STATUS_OK)
    {
        return BME280_Invalidate(result);
    }
    *mode = value;
    return BME280_STATUS_OK;
}

BME280_Status_t BME280_Sleep(void)
{
    uint8_t reg = BME280_REG_PWR_CTRL;
    uint8_t control;
    BME280_Status_t result;
    if (sensor.initialized == 0U)
    {
        return BME280_STATUS_NOT_INITIALIZED;
    }
    BME280_ClearDiagnostics();
    result = BME280_FromBosch(bme280_get_regs(reg, &control, 1U, &sensor.dev));
    if (result == BME280_STATUS_OK)
    {
        /* Change mode bits only. Unlike Bosch's generic mode-change path,
         * this request does not soft-reset a running measurement.
         */
        control &= (uint8_t)~BME280_MODE_MASK;
        result = BME280_FromBosch(bme280_set_regs(&reg, &control, 1U, &sensor.dev));
    }
    if (result == BME280_STATUS_OK)
    {
        sensor.started_at_ms = HAL_GetTick();
        result = BME280_WaitForMeasurement();
    }
    sensor.measurement_pending = 0U;
    return (result == BME280_STATUS_OK) ? result : BME280_Invalidate(result);
}

BME280_Diagnostics_t BME280_GetDiagnostics(void)
{
    return sensor.diagnostics;
}

void TestBME280()
{
	BME280_Data_t adat;
	BME280_Status_t status;
	char szoveg[160];
	const char *lepes = "Init";

	/* 1. Inicializalas */
	status = BME280_Init(&hi2c2, BME280_ADDRESS_LOW);

	/* 2. Egy friss meres */
	if (status == BME280_STATUS_OK)
	{
	    lepes = "ReadOnce";
	    status = BME280_ReadOnce(&adat);
	}

	/* 3. Eredmeny vagy hibajelzes */
	if (status == BME280_STATUS_OK)
	{
	    snprintf(szoveg, sizeof(szoveg),
	             "BME280 OK: T=%.2f C | P=%.2f hPa | RH=%.2f %%\r\n",
	             (double)adat.temperature_c,
	             (double)adat.pressure_hpa,
	             (double)adat.humidity_percent);
	}
	else
	{
	    BME280_Diagnostics_t diag = BME280_GetDiagnostics();

	    snprintf(szoveg, sizeof(szoveg),
	             "BME280 %s HIBA: %d | Bosch=%d HAL=%d I2C=0x%08lX\r\n",
	             lepes,
	             (int)status,
	             (int)diag.bosch_result,
	             (int)diag.hal_status,
	             (unsigned long)diag.hal_error);
	}

	HAL_UART_Transmit(&huart1, (uint8_t *)szoveg,
	                  (uint16_t)strlen(szoveg), 1000);
}

