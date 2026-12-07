#ifndef HW_H_
#define HW_H_

#include "hal.h"

extern stm32_gpio_t test_gpio_b;
extern stm32_gpio_t test_gpio_c;
extern stm32_gpio_t test_gpio_fb_sda;
extern stm32_gpio_t test_gpio_fb_scl;
extern stm32_gpio_t test_gpio_ext_sda;
extern stm32_gpio_t test_gpio_ext_scl;

// Primary internal IMU on hardware SPI with DRDY + I2C fallback (matches duet_xs pattern + DRDY)
#define IMU_DEV						IMU_DEV_LSM6DS3
#define IMU_COM						IMU_COM_SPI_HW
#define IMU_SPI_DEV					SPID3
#define IMU_SPI_AF					GPIO_AF_SPI3
#define IMU_SPI_NSS_GPIO			(&test_gpio_b)
#define IMU_SPI_NSS_PIN				12
#define IMU_SPI_SCK_GPIO			(&test_gpio_c)
#define IMU_SPI_SCK_PIN				10
#define IMU_SPI_MOSI_GPIO			(&test_gpio_c)
#define IMU_SPI_MOSI_PIN			12
#define IMU_SPI_MISO_GPIO			(&test_gpio_c)
#define IMU_SPI_MISO_PIN			11
#define IMU_DRDY_GPIO				(&test_gpio_c)
#define IMU_DRDY_PIN				9

#define IMU_FALLBACK_COM			IMU_COM_I2C_BB
#define IMU_FALLBACK_I2C_SDA_GPIO	(&test_gpio_fb_sda)
#define IMU_FALLBACK_I2C_SDA_PIN	9
#define IMU_FALLBACK_I2C_SCL_GPIO	(&test_gpio_fb_scl)
#define IMU_FALLBACK_I2C_SCL_PIN	8

// External COMM I2C pins (distinct from fallback pins)
#define HW_I2C_SDA_PORT				(&test_gpio_ext_sda)
#define HW_I2C_SDA_PIN				7
#define HW_I2C_SCL_PORT				(&test_gpio_ext_scl)
#define HW_I2C_SCL_PIN				6

#endif /* HW_H_ */
