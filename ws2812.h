#ifndef WS2812_H
#define WS2812_H

#ifdef __cplusplus
extern "C" {
#endif

void ws2812_spi_init_pins(void);

void ws2812_spi_master_init(void);

void ws2812_send_single_color(uint32_t color);

void ws2812_send_all_colors(uint32_t *colors, uint16_t led_num);

#ifdef __cplusplus
}
#endif

#endif 
