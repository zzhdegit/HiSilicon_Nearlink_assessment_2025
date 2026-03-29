/*
 * Copyright (c) HiSilicon (Shanghai) Technologies Co., Ltd. 2023-2023. All rights reserved.
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "pinctrl.h"
#include "watchdog.h"
#include "tcxo.h"
#include "gpio.h"
#include "hal_gpio.h"
#include "soc_osal.h"
#include "app_init.h"
#include "common_def.h"
#include "i2c.h"
#include "osal_debug.h"
#include "ssd1306_fonts.h"
#include "ssd1306.h"
#include "spi.h"
#include "adc.h"
#include "adc_porting.h"
#include "timer.h"
#include "chip_core_irq.h"
#include "systick.h"
#include <stdio.h>
#include "hcsr04.h"
#include "pwm.h"
#include "ws2812.h"
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
#define TRICOLORED_TASK_PRIO 24
#define TRICOLORED_TASK_STACK_SIZE 0x2000
#define BSP_LED_0 5
#define BSP_LED_MODE 4
#define BUTTON0_GPIO 1
#define BUTTON1_GPIO 14
#define BUTTON2_GPIO 2
#define BUTTON3_GPIO 3

#define PWM_CHANNEL 2//channel和group要一起改，改成一样的
#define PWM_GROUP_ID 2
#define CONFIG_PWM_PIN 10
#define CONFIG_PWM_PIN_MODE 1
static int g_ledState0 = 0;
static int g_ledState1 = 0;
extern errcode_t uapi_tcxo_delay_count(uint16_t ticks_delay);

void one_num5(void)
{
    uapi_reg_setbit(0x44028030, 5); // 0x44028030代表GPIO电平拉高寄存器，5代表GPIO5，将gpio5拉高,可以参考platform_core.h
    uapi_tcxo_delay_count(8);
    uapi_reg_setbit(0x44028034, 5); // 0x44028034代表GPIO电平拉低寄存器，5代表GPIO5，将gpio5拉低,可以参考platform_core.h
    uapi_tcxo_delay_us(2);
}

void zero_num5(void)
{
    uint32_t preg5 = 0;
    preg5 = preg5;
    uapi_reg_setbit(0x44028030, 5);
    for (int i = 0; i < 7; i++) {
        // 由于uapi_tcxo_delay_us在低于1us以后，延时不准确，通过测试发现读一次寄存器大概50ns
        uapi_reg_read32(0x44028030, preg5);
    }
    uapi_reg_setbit(0x44028034, 5);
    uapi_tcxo_delay_us(2);
}

void ws2812_send_color5(uint8_t g, uint8_t r, uint8_t b)
{
    // 依次发送 G、R、B 每个字节的每一位（高位在前）
    for (int i = 7; i >= 0; i--) {
        if ((g >> i) & 0x01) {
            one_num5();
        } else {
            zero_num5();
        }
    }

    for (int i = 7; i >= 0; i--) {
        if ((r >> i) & 0x01) {
            one_num5();
        } else {
            zero_num5();
        }
    }

    for (int i = 7; i >= 0; i--) {
        if ((b >> i) & 0x01) {
            one_num5();
        } else {
            zero_num5();
        }
    }
}
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

#define TIMER_INDEX                 1     // 使用 TIMER1
#define TIMER_IRQN                  TIMER_1_IRQN
#define TIMER_DELAY_1000US          1000000  // 延时 1 秒
#define TIMER_PRIO                  1     // 中断优先级


static timer_handle_t g_timer1 = NULL;
static volatile int ticker1_start = 0;
static volatile int ticker1_flag = 0;
uint16_t voltage5 = 0;
float dis =0;

static void timer1_callback(uintptr_t data)
{
    (void)data;
    ticker1_flag = 0;
    osal_printk("Timer1\r\n");

    uapi_timer_stop(g_timer1);
    uapi_timer_delete(g_timer1);
    g_timer1 = NULL;
}

static timer_handle_t g_timer2 = NULL;
static volatile int ticker2_start = 0;
static volatile int ticker2_flag = 0;

static void timer2_callback(uintptr_t data)
{
    (void)data;
    ticker2_flag = 0;
    osal_printk("Timer2\r\n");

    uapi_timer_stop(g_timer2);
    uapi_timer_delete(g_timer2);
    g_timer2 = NULL;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
#define CONFIG_I2C_SCL_MASTER_PIN 15
#define CONFIG_I2C_SDA_MASTER_PIN 16
#define CONFIG_I2C_MASTER_PIN_MODE 2
#define I2C_MASTER_ADDR 0x0
#define I2C_SLAVE1_ADDR 0x38
#define I2C_SET_BANDRATE 400000

void app_i2c_init_pin(void)
{
    uapi_pin_set_mode(CONFIG_I2C_SCL_MASTER_PIN, CONFIG_I2C_MASTER_PIN_MODE);
    uapi_pin_set_mode(CONFIG_I2C_SDA_MASTER_PIN, CONFIG_I2C_MASTER_PIN_MODE);
}
void oleddisplay(void)
{
    char buffer5[32];
    sprintf(buffer5, "pin12=%dmv", voltage5); 
    ssd1306_SetCursor(0, 21);
    ssd1306_DrawString(buffer5, Font_7x10, White);

    ssd1306_UpdateScreen();
}
////////////////////////////////////////////////////////////////////////
// 宏定义区，调整这里参数可以控制灯数和效果细节
// HSV 转 RGB，输出格式为 WS2812 的 GRB 24bit
// h: 色相 0-255，s: 饱和度 0-255，v: 亮度 0-255
static uint32_t hsv_to_rgb(uint16_t h, uint8_t s, uint8_t v)
{
    uint8_t region = h / 43;           // 0-5 六个区间
    uint8_t remainder = (h - (region * 43)) * 6;

    uint8_t p = (v * (255 - s)) >> 8;
    uint8_t q = (v * (255 - ((s * remainder) >> 8))) >> 8;
    uint8_t t = (v * (255 - ((s * (255 - remainder)) >> 8))) >> 8;

    uint8_t r, g, b;

    switch (region) {
        case 0: r = v; g = t; b = p; break;
        case 1: r = q; g = v; b = p; break;
        case 2: r = p; g = v; b = t; break;
        case 3: r = p; g = q; b = v; break;
        case 4: r = t; g = p; b = v; break;
        default: r = v; g = p; b = q; break;
    }
    return ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;  // WS2812 GRB 顺序
}

// hsv_to_rgb_all 其实功能和上面一样，可以直接调用 hsv_to_rgb
static uint32_t hsv_to_rgb_all(uint16_t h, uint8_t s, uint8_t v)
{
    return hsv_to_rgb(h, s, v);
}

#define LED_NUM                     16   // 总灯珠数
#define WS2812_SINGLEWAY_LED_NUM    LED_NUM
#define WS2812_COLORFLOW_LED_NUM    LED_NUM
#define WS2812_FLOW_ALL_LED_NUM     LED_NUM

#define WS2812_COLORFLOW_SPEED      3    // 彩色流水灯位置移动速度
#define WS2812_COLORFLOW_HUE_STEP   5    // 彩色流水灯色相步进（色彩渐变间隔）

#define WS2812_FLOW_ALL_SPEED       3    // 全体流水灯颜色流动速度
#define WS2812_FLOW_ALL_HUE_STEP    10   // 全体流水灯色相步进（色彩渐变间隔）


// 往复渐变流水灯
void ws2812_gradient_running_light(void)
{
    static int pos = 0;   // 当前亮点位置
    static int dir = 1;   // 方向：1 = 正向，-1 = 反向

    uint32_t colors[LED_NUM];

    for (int i = 0; i < LED_NUM; i++) {
        uint8_t brightness = 0;

        int dist = i - pos;
        if (dist < 0) dist = -dist;

        if (dist == 0)       brightness = 255;
        else if (dist == 1)  brightness = 150;
        else if (dist == 2)  brightness = 60;
        else                 brightness = 0;

        // 红色渐变，GRB格式，红色在中间
        colors[i] = ((uint32_t)brightness << 8);
    }

    ws2812_send_all_colors(colors, LED_NUM);
    osal_mdelay(1);

    pos += dir;
    if (pos >= LED_NUM - 1) dir = -1;
    if (pos <= 0)           dir = 1;
}

// 单向渐变流水灯（环形衔接拖尾）
void ws2812_effect_singleway_gradient(void)
{
    static int position = 0;

    uint32_t colors[LED_NUM];

    for (int i = 0; i < LED_NUM; i++) {
        uint8_t brightness = 0;
        int dist = (i - position + LED_NUM) % LED_NUM;

        if (dist == 0)       brightness = 255;
        else if (dist == 1)  brightness = 150;
        else if (dist == 2)  brightness = 60;
        else                 brightness = 0;

        colors[i] = ((uint32_t)brightness << 8);
    }

    ws2812_send_all_colors(colors, LED_NUM);
    osal_mdelay(1);

    position = (position + 1) % LED_NUM;
}

// 彩色渐变流水灯
void ws2812_effect_colorflow(void)
{
    static int position = 0;
    static int hue_offset = 0;

    uint32_t colors[LED_NUM];

    for (int i = 0; i < LED_NUM; i++) {
        int dist = (i - position + LED_NUM) % LED_NUM;

        uint8_t brightness;
        if (dist == 0)       brightness = 255;
        else if (dist == 1)  brightness = 180;
        else if (dist == 2)  brightness = 120;
        else if (dist == 3)  brightness = 60;
        else                 brightness = 0;

        uint8_t hue = (hue_offset + i * WS2812_COLORFLOW_HUE_STEP) % 256;
        colors[i] = hsv_to_rgb(hue, 255, brightness);
    }

    ws2812_send_all_colors(colors, LED_NUM);
    osal_mdelay(1);

    position = (position + 1) % LED_NUM;
    hue_offset = (hue_offset + 2) % 256;
}

// 同时运行的渐变流水灯（彩虹跑马灯）
void ws2812_effect_all_flow(uint8_t allbright)
{
    static uint16_t hue_offset_all = 0;
    uint32_t colors[LED_NUM];
    colors[0] = 0xff0000;
    for (int i = 1; i < LED_NUM; i++) {
        uint8_t hue = (hue_offset_all + i * WS2812_FLOW_ALL_HUE_STEP) % 256;
        colors[i] = hsv_to_rgb_all(hue, 255, allbright);
    }

    ws2812_send_all_colors(colors, LED_NUM);
    osal_mdelay(1);

    hue_offset_all = (hue_offset_all + 10) % 256;
}

#define LED_NUM 16

// 颜色定义：红、绿、蓝、黄、紫、青、白等，24bit GRB格式
static const uint32_t color_table[] = {
    0x00FF00, // 绿色  (G=0xFF,R=0,B=0)
    0xFF0000, // 红色  (R=0xFF,G=0,B=0)
    0x0000FF, // 蓝色  (B=0xFF,G=0,R=0)
    0x00FFFF, // 青色
    0xFF00FF, // 紫色
    0xFFFF00, // 黄色
    0xFFFFFF, // 白色
    0x000000  // 关灯
};

#define COLOR_COUNT (sizeof(color_table) / sizeof(color_table[0]))

// 简单流水灯函数，颜色沿LED逐个往前流动
void ws2812_simple_flow(void)
{
    static int start_pos = 0;
    uint32_t colors[LED_NUM];

    for (int i = 0; i < LED_NUM; i++) {
        // 按顺序循环颜色表
        int color_index = (start_pos + i) % COLOR_COUNT;
        colors[i] = color_table[color_index];
    }

    ws2812_send_all_colors(colors, LED_NUM);
    osal_mdelay(1);

    start_pos = (start_pos + 1) % COLOR_COUNT;
}


//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
//////////////////////////                                                  ///////////////////////////////////////////////////////////////////////////////////
//////////////////////////                                                  ///////////////////////////////////////////////////////////////////////////////////
//////////////////////////                                                  ///////////////////////////////////////////////////////////////////////////////////
//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


static int tricolored_task(const char *arg)
{
    UNUSED(arg);
////////////////////////////////////////////////初始化oled
    uint32_t baudrate = I2C_SET_BANDRATE;
    uint32_t hscode = I2C_MASTER_ADDR;
    app_i2c_init_pin();
    errcode_t ret = uapi_i2c_master_init(1, baudrate, hscode);
    if (ret != 0) {
        printf("i2c init failed, ret = %0x\r\n", ret);
    }
    ssd1306_Init();
    ssd1306_Fill(Black);
///////////////////////////////////////////////////////////////初始化按键输入

    uapi_pin_set_mode(BUTTON0_GPIO, HAL_PIO_FUNC_GPIO);
    gpio_select_core(BUTTON0_GPIO, CORES_APPS_CORE);
    uapi_gpio_set_dir(BUTTON0_GPIO, GPIO_DIRECTION_INPUT);
    uapi_pin_set_pull(BUTTON0_GPIO,PIN_PULL_TYPE_DOWN);

    uapi_pin_set_mode(BUTTON1_GPIO, HAL_PIO_FUNC_GPIO);
    gpio_select_core(BUTTON1_GPIO, CORES_APPS_CORE);
    uapi_gpio_set_dir(BUTTON1_GPIO, GPIO_DIRECTION_INPUT);
    uapi_pin_set_pull(BUTTON1_GPIO,PIN_PULL_TYPE_DOWN);

    uapi_pin_set_mode(BUTTON2_GPIO, HAL_PIO_FUNC_GPIO);
    gpio_select_core(BUTTON2_GPIO, CORES_APPS_CORE);
    uapi_gpio_set_dir(BUTTON2_GPIO, GPIO_DIRECTION_INPUT);
    uapi_pin_set_pull(BUTTON2_GPIO,PIN_PULL_TYPE_DOWN);

    uapi_pin_set_mode(BUTTON3_GPIO, HAL_PIO_FUNC_GPIO);
    gpio_select_core(BUTTON3_GPIO, CORES_APPS_CORE);
    uapi_gpio_set_dir(BUTTON3_GPIO, GPIO_DIRECTION_INPUT);
    uapi_pin_set_pull(BUTTON3_GPIO,PIN_PULL_TYPE_DOWN);

    uapi_pin_set_mode(8, HAL_PIO_FUNC_GPIO);
    gpio_select_core(8, CORES_APPS_CORE);
    uapi_gpio_set_dir(8, GPIO_DIRECTION_INPUT);
    uapi_pin_set_pull(8,PIN_PULL_TYPE_DOWN);

    uapi_pin_set_mode(6, HAL_PIO_FUNC_GPIO);
    gpio_select_core(6, CORES_APPS_CORE);
    uapi_gpio_set_dir(6, GPIO_DIRECTION_INPUT);
    uapi_pin_set_pull(6,PIN_PULL_TYPE_DOWN);

    uapi_pin_set_mode(7, HAL_PIO_FUNC_GPIO);
    gpio_select_core(7, CORES_APPS_CORE);
    uapi_gpio_set_dir(7, GPIO_DIRECTION_INPUT);
    uapi_pin_set_pull(7,PIN_PULL_TYPE_DOWN);

    uapi_pin_set_mode(11, HAL_PIO_FUNC_GPIO);
    gpio_select_core(11, CORES_APPS_CORE);
    uapi_gpio_set_dir(11, GPIO_DIRECTION_INPUT);
    uapi_pin_set_pull(11,PIN_PULL_TYPE_DOWN);

    uapi_timer_init();
    uapi_timer_adapter(TIMER_INDEX, TIMER_IRQN, TIMER_PRIO);
    ws2812_spi_init_pins();
    ws2812_spi_master_init();

    uapi_adc_init(ADC_CLOCK_NONE);/////////// 0-gpio7 // 1-gpio8 // 2-gpio9 // 3-gpio10 // 4-gpio11 // 5-gpio12
    /*Hcsr04Init();

    pwm_config_t cfg_no_repeat = {20000,
                                  10000, // 高电平持续tick 时间 = tick * (1/32000000)
                                  0,     // 相位偏移位
                                  1,     // 发多少个波形
                                  true}; // 是否循环

    uapi_pin_set_mode(CONFIG_PWM_PIN, CONFIG_PWM_PIN_MODE);
    uapi_pwm_init();

    uapi_pwm_open(PWM_CHANNEL, &cfg_no_repeat);
    uint8_t channel_id = PWM_CHANNEL;
    uapi_pwm_set_group(PWM_GROUP_ID, &channel_id, 1); // 每个通道对应一个bit位
    uapi_pwm_start(PWM_GROUP_ID);
    */
    uapi_pin_set_mode(BSP_LED_0, BSP_LED_MODE);
    uapi_gpio_set_dir(BSP_LED_0, GPIO_DIRECTION_OUTPUT);
    uapi_reg_setbit(0x44028034, 5);
    uapi_tcxo_delay_us(500); // 初始化三色灯，等待三色灯正常工作，延时需要大于80us，
    //uint64_t h=0;
    /*while (1) {
        //ws2812_simple_flow();
        //ws2812_effect_colorflow();//多色五个灯
        //ws2812_effect_all_flow();//多色全部亮起
        //ws2812_effect_singleway_gradient();//单向
        //ws2812_gradient_running_light();//往复
        
        ws2812_send_single_color(hsv_to_rgb(h%256,255,255));
        h++;
        osal_mdelay(100); // 控制速度
        uapi_watchdog_kick();
    }*/
    uint32_t yans =0;
    while (1) {
        uapi_watchdog_kick();
        uapi_tcxo_delay_ms(100);
        int val0 = uapi_gpio_get_val(BUTTON0_GPIO);
        int val1 = uapi_gpio_get_val(BUTTON1_GPIO);
        ticker1_start = uapi_gpio_get_val(BUTTON2_GPIO);
        ticker2_start = uapi_gpio_get_val(BUTTON3_GPIO);
        int switch1 = uapi_gpio_get_val(8);
        int switch2 = uapi_gpio_get_val(6);
        int switch3 = uapi_gpio_get_val(13);
        int switch4 = uapi_gpio_get_val(11);
        
        adc_port_read(5, &voltage5);
       //dis = GetDistance();
       
        if(switch1==0){
            if (val0 == 1) { 
            g_ledState0 = !g_ledState0;
            printf("Button0\r\n");
            while (uapi_gpio_get_val(BUTTON0_GPIO) == 1) {
                uapi_watchdog_kick();      
                uapi_tcxo_delay_ms(10);     
            }
        }
        if (val1 == 1) { 
            g_ledState1 = !g_ledState1;
            printf("Button1\r\n");
            while (uapi_gpio_get_val(BUTTON1_GPIO) == 1) {
                uapi_watchdog_kick();       
                uapi_tcxo_delay_ms(10);     
            }
        }
         
        if(val0==1){
            yans=0xff0000;
        }
        if(val1==1){
            yans=0x00ff00;
        }
        if(ticker1_start==1){
            yans=0x0000ff;
        }
        if(ticker2_start ==1){
            while(1){
                yans=0xff0000;
                ws2812_send_single_color(yans);
                uapi_tcxo_delay_ms(500);
                val0 = uapi_gpio_get_val(BUTTON0_GPIO);
                val1 = uapi_gpio_get_val(BUTTON1_GPIO);
                ticker1_start = uapi_gpio_get_val(BUTTON2_GPIO);
                switch1 = uapi_gpio_get_val(8);
                if(val0==1||val1==1||ticker1_start==1||switch1==1){
                    break;
                }
                uapi_tcxo_delay_ms(500);
                val0 = uapi_gpio_get_val(BUTTON0_GPIO);
                val1 = uapi_gpio_get_val(BUTTON1_GPIO);
                ticker1_start = uapi_gpio_get_val(BUTTON2_GPIO);
                switch1 = uapi_gpio_get_val(8);
                if(val0==1||val1==1||ticker1_start==1||switch1==1){
                    break;
                }
                yans=0x00ff00;
                ws2812_send_single_color(yans);
                uapi_tcxo_delay_ms(500);
                val0 = uapi_gpio_get_val(BUTTON0_GPIO);
                val1 = uapi_gpio_get_val(BUTTON1_GPIO);
                ticker1_start = uapi_gpio_get_val(BUTTON2_GPIO);
                switch1 = uapi_gpio_get_val(8);
                if(val0==1||val1==1||ticker1_start==1||switch1==1){
                    break;
                }
                uapi_tcxo_delay_ms(500);
                val0 = uapi_gpio_get_val(BUTTON0_GPIO);
                val1 = uapi_gpio_get_val(BUTTON1_GPIO);
                ticker1_start = uapi_gpio_get_val(BUTTON2_GPIO);
                switch1 = uapi_gpio_get_val(8);
                if(val0==1||val1==1||ticker1_start==1||switch1==1){
                    break;
                }
                yans=0x0000ff;
                ws2812_send_single_color(yans);
                uapi_tcxo_delay_ms(500);
                val0 = uapi_gpio_get_val(BUTTON0_GPIO);
                val1 = uapi_gpio_get_val(BUTTON1_GPIO);
                ticker1_start = uapi_gpio_get_val(BUTTON2_GPIO);
                switch1 = uapi_gpio_get_val(8);
                if(val0==1||val1==1||ticker1_start==1||switch1==1){
                    break;
                }
                uapi_tcxo_delay_ms(500);
                val0 = uapi_gpio_get_val(BUTTON0_GPIO);
                val1 = uapi_gpio_get_val(BUTTON1_GPIO);
                ticker1_start = uapi_gpio_get_val(BUTTON2_GPIO);
                switch1 = uapi_gpio_get_val(8);
                if(val0==1||val1==1||ticker1_start==1||switch1==1){
                    break;
                }
            }
        }

        ws2812_send_single_color(yans);
        

        }
        if(switch2==0){
            ws2812_effect_all_flow(255);
        }
        int bri=0;
        int bright4;
        if(switch3==0){
            
            while(1){
                s3bg:
                bri=0;       
                uint32_t bright = (bri << 16) | (bri  << 8) | bri ;
                ws2812_send_single_color(0xff0000);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                uapi_tcxo_delay_ms(100);
                
                switch3 = uapi_gpio_get_val(13);
                if(switch3==1){
                    break;
                }
                bri=50;
                bright = (bri << 16) | (bri  << 8) | bri ;
                ws2812_send_single_color(0xff0000);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                uapi_tcxo_delay_ms(100);
                
                switch3 = uapi_gpio_get_val(13);
                if(switch3==1){
                    break;
                }
                bri=100;
                bright = (bri << 16) | (bri  << 8) | bri ;
                ws2812_send_single_color(0xff0000);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                uapi_tcxo_delay_ms(100);
                
                switch3 = uapi_gpio_get_val(13);
                if(switch3==1){
                    break;
                }
                bri=150;
                bright = (bri << 16) | (bri  << 8) | bri ;
                ws2812_send_single_color(0xff0000);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                uapi_tcxo_delay_ms(100);
                
                switch3 = uapi_gpio_get_val(13);
                if(switch3==1){
                    break;
                }
                bri=200;
                bright = (bri << 16) | (bri  << 8) | bri ;
                ws2812_send_single_color(0xff0000);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                uapi_tcxo_delay_ms(100);
                
                switch3 = uapi_gpio_get_val(13);
                if(switch3==1){
                    break;
                }
                bri=250;
                bright = (bri << 16) | (bri  << 8) | bri ;
                ws2812_send_single_color(0xff0000);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                uapi_tcxo_delay_ms(100);
                
                switch3 = uapi_gpio_get_val(13);
                if(switch3==1){
                    break;
                }
                bri=200;       
                bright = (bri << 16) | (bri  << 8) | bri ;
                ws2812_send_single_color(0xff0000);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                uapi_tcxo_delay_ms(100);
                
                switch3 = uapi_gpio_get_val(13);
                if(switch3==1){
                    break;
                }
                bri=150;
                bright = (bri << 16) | (bri  << 8) | bri ;
                ws2812_send_single_color(0xff0000);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                uapi_tcxo_delay_ms(100);
                
                switch3 = uapi_gpio_get_val(13);
                if(switch3==1){
                    break;
                }
                bri=100;
                bright = (bri << 16) | (bri  << 8) | bri ;
                ws2812_send_single_color(0xff0000);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                uapi_tcxo_delay_ms(100);
                
                switch3 = uapi_gpio_get_val(13);
                if(switch3==1){
                    break;
                }
                bri=50;
                bright = (bri << 16) | (bri  << 8) | bri ;
                ws2812_send_single_color(0xff0000);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                ws2812_send_single_color(bright);
                uapi_tcxo_delay_ms(100);
                
                switch3 = uapi_gpio_get_val(13);
                if(switch3==1){
                    break;
                }
                goto s3bg;

            }
        }
        if(switch4==0){
            while(1){
                adc_port_read(5, &voltage5);
                uapi_watchdog_kick();
                bright4 = (voltage5%10 << 16) | (voltage5%10  << 8) | voltage5%10 ;
                ws2812_send_single_color(0xff0000);
                ws2812_send_single_color(bright4);
                ws2812_send_single_color(bright4);
                ws2812_send_single_color(bright4);
                ws2812_send_single_color(bright4);
                ws2812_send_single_color(bright4);
                ws2812_send_single_color(bright4);
                ws2812_send_single_color(bright4);
                ws2812_send_single_color(bright4);
                ws2812_send_single_color(bright4);
                uapi_tcxo_delay_ms(100);    
                ssd1306_ClearOLED();
                oleddisplay();

                switch4 = uapi_gpio_get_val(11);

                if(switch4==1){
                    break;
                }
                

            }

            }
            ////////////////////////////////////////////////////////////////////////////////////
        while(0){
        if (val0 == 1) { 
            g_ledState0 = !g_ledState0;
            printf("Button0\r\n");
            while (uapi_gpio_get_val(BUTTON0_GPIO) == 1) {
                uapi_watchdog_kick();      
                uapi_tcxo_delay_ms(10);     
            }
        }
        if (val1 == 1) { 
            g_ledState1 = !g_ledState1;
            printf("Button1\r\n");
            while (uapi_gpio_get_val(BUTTON1_GPIO) == 1) {
                uapi_watchdog_kick();       
                uapi_tcxo_delay_ms(10);     
            }
        }
         
        if (ticker1_start == 1 && g_timer1 == NULL) {
            osal_printk("ticker1_start\r\n");
            ticker1_flag = 1;
            uapi_timer_create(TIMER_INDEX, &g_timer1);
            uapi_timer_start(g_timer1, TIMER_DELAY_1000US, timer1_callback, 0);
            ticker1_start = 0;
        }

        if (ticker2_start == 1 && g_timer2 == NULL) {
            osal_printk("ticker2_start\r\n");
            ticker2_flag = 1;
            uapi_timer_create(TIMER_INDEX, &g_timer2);
            uapi_timer_start(g_timer2, TIMER_DELAY_1000US, timer2_callback, 0);
            ticker2_start = 0;
        }
        int yans =0;
        if(val0==1){
            yans=1;
        }
        if(val1==1){
            yans=2;
        }
        if(ticker1_start==1){
            yans=3;
        }
        ws2812_effect_all_flow(yans);
     
        uint8_t l0 = 255;
        uint8_t l1 = 255*g_ledState1;
        uint8_t l2 = 255*ticker1_flag;
        uint8_t l3 = 255*ticker2_flag;
        uint8_t l4 = 255*g_ledState0;
        uint8_t l5 = (uint8_t)((255 * voltage5) / 3300);
        uint8_t l6 = 255-l5;

        uint8_t spiR = l5;
        uint8_t spiG = l0;
        uint8_t spiB = 255-l5;
        uint32_t anin = (spiG << 16) | (spiR << 8) | spiB;  // 拼接成 GRB 格式
        uint32_t di1 = (l1 << 16) | (l1 << 8) | l0;
        uint32_t di2 = (l2 << 16) | (l0 << 8) | l0;
        uint32_t di3 = (l0 << 16) | (l3 << 8) | l0;
        uint32_t di4 = (l0 << 16) | (l0 << 8) | l4;
///////////////////////////////////////////////////////////////////////////////////////////////////////
        ssd1306_ClearOLED();
        oleddisplay();
///////////////////////////////////////////////////////////////////////////////////////////////////////
        uapi_reg_setbit(0x44028034, 5);
        uapi_tcxo_delay_us(500);
        if(0){ws2812_send_color5(l1,l1,l0);ws2812_send_color5(l2,l0,l0);ws2812_send_color5(l0,l3,l0);ws2812_send_color5(l0,l0,l4);ws2812_send_color5(l0,l5,l6);
        }
        uapi_tcxo_delay_us(500);     

        
        while (0) {
            ws2812_send_single_color(di1); 
            ws2812_send_single_color(di2); 
            ws2812_send_single_color(di3); 
            ws2812_send_single_color(di4); 
            ws2812_send_single_color(anin);
            uapi_tcxo_delay_us(500); 
        } /*else {
            ws2812_send_single_color(-di1); 
            ws2812_send_single_color(-di2); 
            ws2812_send_single_color(-di3); 
            ws2812_send_single_color(-di4); 
            ws2812_send_single_color(-anin);
            uapi_tcxo_delay_us(500); 
        }   */
        /*
        if(ticker1_flag == 1){
            uapi_reg_setbit(0x44028034, 5);
            uapi_tcxo_delay_us(500);
            ws2812_send_color5(111,111,111);ws2812_send_color5(000,111,111);ws2812_send_color5(111,111,000);
            uapi_tcxo_delay_us(500);
        }
        */}
    }

    return 0;
}

static void blinky_entry(void)
{
    osal_task *task_handle = NULL;
    osal_kthread_lock();
    task_handle = osal_kthread_create((osal_kthread_handler)tricolored_task, 0, "TricoloredTask", TRICOLORED_TASK_STACK_SIZE);
    if (task_handle != NULL) {
        osal_kthread_set_priority(task_handle, TRICOLORED_TASK_PRIO);
        osal_kfree(task_handle);
    }
}

/* Run the blinky_entry. */
app_run(blinky_entry);