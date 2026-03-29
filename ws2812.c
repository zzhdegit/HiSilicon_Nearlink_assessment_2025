#include "pinctrl.h"
#include "watchdog.h"
#include "tcxo.h"
#include "gpio.h"
#include "hal_gpio.h"
#include "soc_osal.h"
#include "app_init.h"
#include "common_def.h"
#include "osal_debug.h"
#include "spi.h"
#include "chip_core_irq.h"


#define SPI_BUS_ID      0
#define SPI_FREQ_MHZ    3       // 每bit时长约333ns，4bit约1.33μs ≈ WS2812 1位周期
#define SPI_SCK_PIN     7
#define SPI_MOSI_PIN    9
//#define SPI_CS_PIN      8
#define SPI_PIN_MODE    3

// 4bit 编码: 0 -> 1000, 1 -> 1110
static const uint8_t ws2812_bit4_encode[2] = {0x8, 0xE}; // 0b1000, 0b1110

void ws2812_spi_init_pins(void)
{
    uapi_pin_set_mode(SPI_SCK_PIN, SPI_PIN_MODE);
    uapi_pin_set_mode(SPI_MOSI_PIN, SPI_PIN_MODE);
    //uapi_pin_set_mode(SPI_CS_PIN, 0); // GPIO模式
    //uapi_gpio_set_dir(SPI_CS_PIN, GPIO_DIRECTION_OUTPUT);
    //uapi_gpio_set_val(SPI_CS_PIN, GPIO_LEVEL_HIGH);
}

void ws2812_spi_master_init(void)
{
    spi_attr_t config = {0};
    spi_extra_attr_t ext_config = {0};

    config.is_slave = false;
    config.slave_num = 1;
    config.bus_clk = 32000000;
    config.freq_mhz = SPI_FREQ_MHZ;
    config.clk_polarity = 1;
    config.clk_phase = 1;
    config.frame_format = 0;
    config.spi_frame_format = HAL_SPI_FRAME_FORMAT_STANDARD;
    config.frame_size = HAL_SPI_FRAME_SIZE_8;
    config.tmod = 0;
    config.sste = 1;

    ext_config.qspi_param.wait_cycles = 0x10;

    int ret = uapi_spi_init(SPI_BUS_ID, &config, &ext_config);
    if (ret != 0) {
        printf("SPI init failed: %x\r\n", ret);
    } else {
        printf("SPI init success\r\n");
    }
}

// 将一个 WS2812 颜色（24bit GRB）编码为 96bit（12字节）
static void ws2812_encode_color_4bit(uint8_t *buf, uint32_t color24)
{
    uint8_t grb[3];
    grb[0] = (color24 >> 8) & 0xFF;   // G
    grb[1] = (color24 >> 16) & 0xFF;  // R
    grb[2] = color24 & 0xFF;          // B

    int bit_pos = 0;
    memset(buf, 0, 12);  // 清空

    for (int i = 0; i < 3; i++) {
        for (int bit = 7; bit >= 0; bit--) {
            uint8_t bit_val = (grb[i] >> bit) & 0x01;
            uint8_t code = ws2812_bit4_encode[bit_val];

            for (int b = 3; b >= 0; b--) {
                uint8_t code_bit = (code >> b) & 0x01;
                int byte_index = bit_pos / 8;
                int bit_index = 7 - (bit_pos % 8);
                if (code_bit)
                    buf[byte_index] |= (1 << bit_index);
                else
                    buf[byte_index] &= ~(1 << bit_index);
                bit_pos++;
            }
        }
    }
}

// 发送单个 LED 的颜色数据（12字节）
void ws2812_send_single_color(uint32_t color)
{
    uint8_t spi_tx_buf[12] = {0}; // GRB共24bit，每bit转4bit，共96bit = 12字节
    ws2812_encode_color_4bit(spi_tx_buf, color);

    spi_xfer_data_t xfer = {
        .tx_buff = spi_tx_buf,
        .tx_bytes = sizeof(spi_tx_buf),
        .rx_buff = NULL,
        .rx_bytes = 0,
    };

    //uapi_gpio_set_val(SPI_CS_PIN, GPIO_LEVEL_LOW);
    int ret = uapi_spi_master_write(SPI_BUS_ID, &xfer, 0xFFFFFFFF);
    //uapi_gpio_set_val(SPI_CS_PIN, GPIO_LEVEL_HIGH);

    if (ret != 0) {
        printf("SPI write failed: %x\r\n", ret);
    }
}

// 一次性发送多个 LED 的颜色数据
void ws2812_send_all_colors(uint32_t *colors, uint16_t led_num)
{
    if (colors == NULL || led_num == 0) return;

    // 每个灯 12 字节
    uint8_t spi_tx_buf[led_num * 12];
    memset(spi_tx_buf, 0, sizeof(spi_tx_buf));

    for (uint16_t i = 0; i < led_num; i++) {
        ws2812_encode_color_4bit(&spi_tx_buf[i * 12], colors[i]);
    }

    spi_xfer_data_t xfer = {
        .tx_buff = spi_tx_buf,
        .tx_bytes = sizeof(spi_tx_buf),
        .rx_buff = NULL,
        .rx_bytes = 0,
    };

    int ret = uapi_spi_master_write(SPI_BUS_ID, &xfer, 0xFFFFFFFF);
    if (ret != 0) {
        printf("SPI write failed: %x\r\n", ret);
    }
}
