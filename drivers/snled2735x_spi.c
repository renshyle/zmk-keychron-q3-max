#define DT_DRV_COMPAT sonix_snled2735x_spi

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/led.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(snled2735x);

#define WAKEUP_TIME K_USEC(128)

#define PAGE_SHIFT 8
#define PAGE0 (0 << PAGE_SHIFT)
#define PAGE1 (1 << PAGE_SHIFT)
#define PAGE3 (3 << PAGE_SHIFT)
#define PAGE4 (4 << PAGE_SHIFT)

// Bytes per one CB in the register
#define REG_LED_CONTROL_CB_WIDTH 2
#define REG_LED_OPEN_CB_WIDTH 2
#define REG_LED_SHORT_CB_WIDTH 2
#define REG_PWM_CB_WIDTH 16
#define REG_LED_TUNE_CB_WIDTH 1

#define MAX_CBS 12
#define MAX_CAS 16

#define REG_LED_CONTROL_ADDR 0
#define REG_LED_OPEN_ADDR 0x18
#define REG_LED_SHORT_ADDR 0x30
#define REG_PWM_ADDR 0
#define REG_FUNCTION_ADDR 0
#define REG_LED_TUNE_ADDR 0

#define REG_FUNCTION_SW_SHUTDOWN 0

#define HEADER_REG_WRITE (0 << 7)
#define HEADER_REG_READ (0 << 7)
#define HEADER_CHECKING_PATTERN 0x20
#define HEADER_PAGE(page) page

#define REG_PAGE(reg) (reg >> PAGE_SHIFT)
#define REG_ADDR(reg) (reg & 0xff)

enum snled2735x_register {
    REG_LED_CONTROL = PAGE0 | REG_LED_CONTROL_ADDR,
    REG_LED_OPEN = PAGE0 | REG_LED_OPEN_ADDR,
    REG_LED_SHORT = PAGE0 | REG_LED_SHORT_ADDR,
    REG_PWM = PAGE1 | REG_PWM_ADDR,
    REG_FUNCTION = PAGE3 | REG_FUNCTION_ADDR,
    REG_LED_TUNE = PAGE4 | REG_LED_TUNE_ADDR,
};

struct snled2735x_led {
    struct {
        uint8_t cb;
        uint8_t ca;
    } colors[3];
};

struct snled2735x_config {
    struct spi_dt_spec bus;
    struct gpio_dt_spec sdb;
    int cas;
    int cbs;
    const uint8_t *current_tunes;
    const struct snled2735x_led *leds;
    int num_leds;
};

static int snled2735x_write_register(const struct device *dev,
                                     enum snled2735x_register reg, uint8_t idx,
                                     uint8_t value)
{
    const struct snled2735x_config *config = dev->config;
    uint8_t data[3];
    int err;

    data[0] =
        HEADER_REG_WRITE | HEADER_CHECKING_PATTERN | HEADER_PAGE(REG_PAGE(reg));
    data[1] = REG_ADDR(reg) + idx;
    data[2] = value;

    struct spi_buf buf = (struct spi_buf){.buf = data, .len = 3};
    struct spi_buf_set buf_set;
    buf_set.count = 1;
    buf_set.buffers = &buf;
    err = spi_write_dt(&config->bus, &buf_set);

    if (err) {
        LOG_ERR("failed to write to snled2735x register\n");
        return err;
    }

    return 0;
}

static int snled2735x_set_led_pwm(const struct device *dev, uint8_t b,
                                  uint8_t a, uint8_t duty)
{
    return snled2735x_write_register(dev, REG_PWM, b * REG_PWM_CB_WIDTH + a,
                                     duty);
}

static int snled2735x_hw_sleep(const struct device *dev, bool sleep)
{
    const struct snled2735x_config *config = dev->config;
    int err = gpio_pin_configure_dt(&config->sdb, sleep ? GPIO_OUTPUT_INACTIVE
                                                        : GPIO_OUTPUT_ACTIVE);

    if (err) {
        return err;
    }

    if (!sleep) {
        k_sleep(WAKEUP_TIME);
    }

    return 0;
}

static int snled2735x_spi_init(const struct device *dev)
{
    const struct snled2735x_config *config = dev->config;
    int err;

    if (!spi_is_ready_dt(&config->bus) || !gpio_is_ready_dt(&config->sdb)) {
        return -ENODEV;
    }

    err = snled2735x_hw_sleep(dev, false);

    if (err) {
        return err;
    }

    err = snled2735x_write_register(dev, REG_FUNCTION, REG_FUNCTION_SW_SHUTDOWN,
                                    1);

    if (err) {
        return err;
    }

    // Setup the current tune register
    for (int b = 0; b < config->cbs; b++) {
        err = snled2735x_write_register(dev, REG_LED_TUNE, b,
                                        config->current_tunes[b]);

        if (err) {
            return err;
        }
    }

    // A cached version of the LED control registers
    uint8_t led_control[REG_LED_CONTROL_CB_WIDTH * MAX_CBS] = {0};

    // Figure out which LEDs need to be enabled
    for (int i = 0; i < config->num_leds; i++) {
        const struct snled2735x_led *led = &config->leds[i];

        for (int i = 0; i < 3; i++) {
            uint8_t b = led->colors[i].cb - 1;
            uint8_t a = led->colors[i].ca - 1;
            uint8_t idx = b * REG_LED_CONTROL_CB_WIDTH + a / 8;

            led_control[idx] |= 1 << (a % 8);
        }
    }

    // Let there be light
    for (int i = 0; i < REG_LED_CONTROL_CB_WIDTH * MAX_CBS; i++) {

        err =
            snled2735x_write_register(dev, REG_LED_CONTROL, i, led_control[i]);

        if (err) {
            return err;
        }
    }

    // Initialize the LEDs to off
    for (int i = 0; i < config->num_leds; i++) {
        const struct snled2735x_led *led = &config->leds[i];

        for (int i = 0; i < 3; i++) {
            uint8_t b = led->colors[i].cb - 1;
            uint8_t a = led->colors[i].ca - 1;
            err = snled2735x_set_led_pwm(dev, b, a, 0);

            if (err) {
                return err;
            }
        }
    }

    return 0;
}

static int snled_set_brightness(const struct device *dev, uint32_t led_idx,
                                uint8_t value)
{
    const struct snled2735x_config *config = dev->config;

    const struct snled2735x_led *led = &config->leds[led_idx];

    for (int i = 0; i < 3; i++) {
        uint8_t b = led->colors[i].cb - 1;
        uint8_t a = led->colors[i].ca - 1;
        int err = snled2735x_set_led_pwm(dev, b, a, value);

        if (err) {
            return err;
        }
    }

    return 0;
}

static int snled_led_on(const struct device *dev, uint32_t led) { return 0; }

static int snled_led_off(const struct device *dev, uint32_t led) { return 0; }

static DEVICE_API(led, led_snled2735x_api) = {
    .on = snled_led_on,
    .off = snled_led_off,
    .set_brightness = snled_set_brightness,
};

#define SNLED2735X_DEVICE(idx)                                                 \
    static const struct snled2735x_config snled2735x_##idx##_config = {        \
        .bus = SPI_DT_SPEC_INST_GET(                                           \
            idx, SPI_OP_MODE_MASTER | SPI_TRANSFER_MSB | SPI_WORD_SET(8), 0),  \
        .sdb = GPIO_DT_SPEC_INST_GET_BY_IDX(idx, sdb_gpios, 0),                \
        .cbs = DT_INST_PROP(idx, cbs),                                         \
        .cas = DT_INST_PROP(idx, cas),                                         \
        .current_tunes = (const uint8_t[]) DT_INST_PROP(idx, current_tunes),   \
        .leds =                                                                \
            (const struct snled2735x_led *) (const uint8_t[]) DT_INST_PROP(    \
                idx, leds),                                                    \
        .num_leds =                                                            \
            DT_INST_PROP_LEN(idx, leds) / sizeof(struct snled2735x_led),       \
    };                                                                         \
                                                                               \
    BUILD_ASSERT(DT_INST_PROP(idx, cbs) <= MAX_CBS,                            \
                 "the driver supports a max of 16 CBs");                       \
    BUILD_ASSERT(DT_INST_PROP(idx, cas) <= MAX_CAS,                            \
                 "the driver supports a max of 12 CAs");                       \
    BUILD_ASSERT(                                                              \
        DT_INST_PROP_LEN(idx, current_tunes) == DT_INST_PROP(idx, cbs),        \
        "current-tunes must contain exactly one element for each CB channel"); \
                                                                               \
    DEVICE_DT_INST_DEFINE(idx, snled2735x_spi_init, NULL, NULL,                \
                          &snled2735x_##idx##_config, POST_KERNEL,             \
                          90 /* CONFIG_LED_STRIP_INIT_PRIORITY */,             \
                          &led_snled2735x_api);

DT_INST_FOREACH_STATUS_OKAY(SNLED2735X_DEVICE)
