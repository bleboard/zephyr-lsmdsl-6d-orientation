#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>

#include "lib/lsm6dsl/lsm6dsl_platform.h"
#include "lsm6dsl_reg.h"

LOG_MODULE_REGISTER(imu_service, CONFIG_LOG_DEFAULT_LEVEL);

#define DEVICE_NAME CONFIG_BT_DEVICE_NAME
#define DEVICE_NAME_LEN (sizeof(DEVICE_NAME) - 1)

#define IMU_NODE DT_NODELABEL(lsm6ds3tr_c)

static struct bt_uuid_128 service_uuid = BT_UUID_INIT_128(
    BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef0ULL));

static struct bt_uuid_128 char_uuid = BT_UUID_INIT_128(
    BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef1ULL));

/* STM driver context */
static stmdev_ctx_t dev_ctx;

/* Forward decl for work handler */
static void imu_orientation_work_handler(struct k_work *work);

/* Work item to handle orientation in thread context */
static K_WORK_DEFINE(imu_orientation_work, imu_orientation_work_handler);

/* Semaphore signaled when orientation changes */
static K_SEM_DEFINE(orient_sem, 0, 1);

/* GPIO interrupt callback */
static struct gpio_callback imu_cb_data;

/* Simple enum for 6D orientation states */
enum orientation_state
{
    ORIENTATION_UNKNOWN = 0,
    ORIENTATION_X_LOW,
    ORIENTATION_X_HIGH,
    ORIENTATION_Y_LOW,
    ORIENTATION_Y_HIGH,
    ORIENTATION_Z_LOW,
    ORIENTATION_Z_HIGH,
};

static enum orientation_state current_orientation = ORIENTATION_UNKNOWN;
static enum orientation_state prev_orientation = ORIENTATION_UNKNOWN;

static ssize_t read(struct bt_conn *conn,
                    const struct bt_gatt_attr *attr,
                    void *buf, uint16_t len, uint16_t offset);

static void ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value);
static void orientation_updated(void);

/* GATT service definition */
BT_GATT_SERVICE_DEFINE(custom_svc,
                       BT_GATT_PRIMARY_SERVICE(&service_uuid.uuid),

                       /* Add NOTIFY to properties */
                       BT_GATT_CHARACTERISTIC(&char_uuid.uuid,
                                              BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                                              BT_GATT_PERM_READ,
                                              read, NULL, &current_orientation),

                       /* CCC descriptor so the central can subscribe to notifications */
                       BT_GATT_CCC(ccc_cfg_changed, (BT_GATT_PERM_READ | BT_GATT_PERM_WRITE)));

/* Advertising data: flags + our custom service UUID */
static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, DEVICE_NAME, DEVICE_NAME_LEN),
};

/* Read callback: return current value */
static ssize_t read(struct bt_conn *conn,
                    const struct bt_gatt_attr *attr,
                    void *buf, uint16_t len, uint16_t offset)
{
    const uint8_t *value = attr->user_data;
    return bt_gatt_attr_read(conn, attr, buf, len, offset,
                             value, sizeof(*value));
}

static void ccc_cfg_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
    ARG_UNUSED(attr);
    bool notify_enabled = (value == BT_GATT_CCC_NOTIFY);
    LOG_INF("Notify %s.\n", (notify_enabled ? "enabled" : "disabled"));
}

void orientation_updated(void)
{
    int err = bt_gatt_notify(NULL, &custom_svc.attrs[1],
                             &current_orientation,
                             sizeof(current_orientation));
    if (err)
    {
        LOG_WRN("bt_gatt_notify failed (err %d), enable notifications\n", err);
    }
}

static const char *orientation_to_str(enum orientation_state o)
{
    switch (o)
    {
    case ORIENTATION_X_LOW:
        return "-X (XL)";
    case ORIENTATION_X_HIGH:
        return "+X (XH)";
    case ORIENTATION_Y_LOW:
        return "-Y (YL)";
    case ORIENTATION_Y_HIGH:
        return "+Y (YH)";
    case ORIENTATION_Z_LOW:
        return "-Z (ZL)";
    case ORIENTATION_Z_HIGH:
        return "+Z (ZH)";
    default:
        return "UNKNOWN";
    }
}

/* Interrupt handler: run in ISR context, just schedule work */
static void imu_interrupt_handler(const struct device *dev,
                                  struct gpio_callback *cb,
                                  uint32_t pins)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(cb);
    ARG_UNUSED(pins);

    /* Defer the actual sensor read to a work item */
    k_work_submit(&imu_orientation_work);
}

/* Configure the IMU INT1 pin as a GPIO interrupt input */
static int setup_imu_interrupt(void)
{
    static const struct gpio_dt_spec imu_int =
        GPIO_DT_SPEC_GET(IMU_NODE, irq_gpios);

    if (!gpio_is_ready_dt(&imu_int))
    {
        LOG_ERR("GPIO device not ready");
        return -ENODEV;
    }

    LOG_INF("Setting up IMU interrupt on pin %d", imu_int.pin);

    int ret = gpio_pin_configure_dt(&imu_int, GPIO_INPUT | GPIO_PULL_DOWN);
    if (ret)
    {
        LOG_ERR("Failed to configure GPIO: %d", ret);
        return ret;
    }

    ret = gpio_pin_interrupt_configure_dt(&imu_int, GPIO_INT_EDGE_RISING);
    if (ret)
    {
        LOG_ERR("Failed to configure interrupt: %d", ret);
        return ret;
    }

    gpio_init_callback(&imu_cb_data, imu_interrupt_handler, BIT(imu_int.pin));
    gpio_add_callback(imu_int.port, &imu_cb_data);

    return 0;
}

/* Configure IMU only for 6D orientation detection (no FIFO, no gyro, etc.) */
static int configure_imu_orientation(void)
{
    uint8_t rst;

    /* Software reset */
    lsm6dsl_reset_set(&dev_ctx, 1);
    do
    {
        lsm6dsl_reset_get(&dev_ctx, &rst);
    } while (rst);

    /* Block data update */
    lsm6dsl_block_data_update_set(&dev_ctx, 1);

    /* Enable accelerometer: ±2 g, 26 Hz (sufficient for orientation) */
    lsm6dsl_xl_full_scale_set(&dev_ctx, LSM6DSL_2g);
    lsm6dsl_xl_data_rate_set(&dev_ctx, LSM6DSL_XL_ODR_26Hz);

    /* Set 6D orientation threshold (angle depends on your needs) */
    lsm6dsl_6d_threshold_set(&dev_ctx, LSM6DSL_DEG_60);

    /* Route 6D orientation interrupt to INT1 */
    lsm6dsl_int1_route_t int1_route;
    lsm6dsl_pin_int1_route_get(&dev_ctx, &int1_route);

    /* Disable wake-up interrupt, enable 6D orientation on INT1 */
    int1_route.int1_wu = 0;
    int1_route.int1_6d = PROPERTY_ENABLE;

    lsm6dsl_pin_int1_route_set(&dev_ctx, int1_route);

    /* Configure interrupt pin behavior */
    lsm6dsl_pin_mode_set(&dev_ctx, LSM6DSL_PUSH_PULL);
    lsm6dsl_pin_polarity_set(&dev_ctx, LSM6DSL_ACTIVE_HIGH);
    lsm6dsl_int_notification_set(&dev_ctx, LSM6DSL_INT_PULSED);

    LOG_INF("IMU configured for 6D orientation interrupt");
    return 0;
}

/* Work handler: runs when a 6D event is triggered */
static void imu_orientation_work_handler(struct k_work *work)
{
    ARG_UNUSED(work);

    /* Reading all_sources clears the interrupt inside the IMU */
    lsm6dsl_all_sources_t all_source;
    lsm6dsl_all_sources_get(&dev_ctx, &all_source);

    enum orientation_state new_orientation = ORIENTATION_UNKNOWN;

    if (all_source.d6d_src.xl)
    {
        new_orientation = ORIENTATION_X_LOW;
    }
    else if (all_source.d6d_src.xh)
    {
        new_orientation = ORIENTATION_X_HIGH;
    }
    else if (all_source.d6d_src.yl)
    {
        new_orientation = ORIENTATION_Y_LOW;
    }
    else if (all_source.d6d_src.yh)
    {
        new_orientation = ORIENTATION_Y_HIGH;
    }
    else if (all_source.d6d_src.zl)
    {
        new_orientation = ORIENTATION_Z_LOW;
    }
    else if (all_source.d6d_src.zh)
    {
        new_orientation = ORIENTATION_Z_HIGH;
    }
    else
    {
        /* Not a valid 6D event (or spurious interrupt) */
        return;
    }

    if (new_orientation == current_orientation)
    {
        /* No change */
        return;
    }
    current_orientation = new_orientation;
    prev_orientation = new_orientation;

    LOG_INF("6D orientation changed: %s -> %s",
            orientation_to_str(prev_orientation),
            orientation_to_str(current_orientation));

    orientation_updated();

    /* Signal the thread that orientation changed */
    k_sem_give(&orient_sem);
}

int main(void)
{
    LOG_INF("LSM6DSL 6D Orientation Detection Example");

    /* Initialize platform (sets up dev_ctx read/write, bus, etc.) */
    if (platform_init(&dev_ctx) != 0)
    {
        LOG_ERR("Failed to initialize LSM6DSL platform");
        return -1;
    }

    /* Allow sensor to power up */
    k_msleep(100);

    /* Configure IMU for 6D orientation only */
    if (configure_imu_orientation() != 0)
    {
        LOG_ERR("Failed to configure IMU orientation");
        return -1;
    }

    /* Setup external GPIO interrupt for INT1 pin */
    if (setup_imu_interrupt() != 0)
    {
        LOG_ERR("Failed to setup IMU interrupt");
        return -1;
    }

    int err;
    err = bt_enable(NULL);
    if (err)
    {
        LOG_ERR("Bluetooth init failed (err %d)\n", err);
        return -1;
    }

    err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1, ad, ARRAY_SIZE(ad), NULL, 0);
    if (err)
    {
        LOG_ERR("Advertising failed to start (err %d)\n", err);
        return -1;
    }

    /* Main loop: block until a 6D orientation event occurs */
    while (1)
    {
        /* Wait forever for orientation change */
        k_sem_take(&orient_sem, K_FOREVER);

        LOG_INF("Current orientation: %s",
                orientation_to_str(current_orientation));
    }

    return 0;
}