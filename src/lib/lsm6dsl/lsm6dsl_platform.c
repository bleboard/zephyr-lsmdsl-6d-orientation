#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include "lsm6dsl_reg.h"

#define IMU_NODE DT_NODELABEL(lsm6ds3tr_c)

/* Platform-specific data structure */
typedef struct
{
    const struct device *i2c_dev;
    uint8_t i2c_addr;
} platform_handle_t;

static platform_handle_t platform_handle;

/**
 * @brief  Write generic device register (platform dependent)
 *
 * @param  handle    customizable argument. In this examples is used in
 *                   order to select the correct sensor bus handler.
 * @param  reg       register to write
 * @param  bufp      pointer to data to write in register reg
 * @param  len       number of consecutive register to write
 * @return           0 on success, negative error code otherwise
 */
int32_t platform_write(void *handle, uint8_t reg, const uint8_t *bufp, uint16_t len)
{
    platform_handle_t *h = (platform_handle_t *)handle;
    int ret;

    if (len == 1)
    {
        ret = i2c_reg_write_byte(h->i2c_dev, h->i2c_addr, reg, *bufp);
    }
    else
    {
        ret = i2c_burst_write(h->i2c_dev, h->i2c_addr, reg, bufp, len);
    }

    return ret;
}

/**
 * @brief  Read generic device register (platform dependent)
 *
 * @param  handle    customizable argument. In this examples is used in
 *                   order to select the correct sensor bus handler.
 * @param  reg       register to read
 * @param  bufp      pointer to buffer that store the data read
 * @param  len       number of consecutive register to read
 * @return           0 on success, negative error code otherwise
 */
int32_t platform_read(void *handle, uint8_t reg, uint8_t *bufp, uint16_t len)
{
    platform_handle_t *h = (platform_handle_t *)handle;
    int ret;

    if (len == 1)
    {
        ret = i2c_reg_read_byte(h->i2c_dev, h->i2c_addr, reg, bufp);
    }
    else
    {
        ret = i2c_burst_read(h->i2c_dev, h->i2c_addr, reg, bufp, len);
    }

    return ret;
}

/**
 * @brief  platform specific delay (platform dependent)
 *
 * @param  ms        delay in ms
 */
void platform_delay(uint32_t ms)
{
    k_msleep(ms);
}

/**
 * @brief  Initialize platform handle
 *
 * @return           0 on success, negative error code otherwise
 */
int platform_init(stmdev_ctx_t *dev_ctx)
{
    /* Get I2C device */
    platform_handle.i2c_dev = DEVICE_DT_GET(DT_BUS(IMU_NODE));
    if (!device_is_ready(platform_handle.i2c_dev))
    {
        printk("I2C device not ready\n");
        return -ENODEV;
    }

    /* Get I2C address from device tree */
    platform_handle.i2c_addr = DT_REG_ADDR(IMU_NODE);

    /* Initialize the driver interface */
    dev_ctx->write_reg = platform_write;
    dev_ctx->read_reg = platform_read;
    dev_ctx->mdelay = platform_delay;
    dev_ctx->handle = &platform_handle;

    printk("LSM6DSL platform initialized (I2C addr: 0x%02X)\n",
           platform_handle.i2c_addr);

    return 0;
}