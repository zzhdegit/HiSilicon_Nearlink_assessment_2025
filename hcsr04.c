#include "hcsr04.h"
#include "pinctrl.h"
#include "common_def.h"
#include "soc_osal.h"
#include "gpio.h"
#include "systick.h"
#include "osal_debug.h"
#include "watchdog.h"
#include "app_init.h"
#include <stdio.h>

#define Trig 0   // Trig 引脚
#define Echo 6   // Echo 引脚

// 初始化引脚
void Hcsr04Init(void)
{
    uapi_pin_set_mode(Trig, HAL_PIO_FUNC_GPIO);
    uapi_gpio_set_dir(Trig, GPIO_DIRECTION_OUTPUT);
    uapi_gpio_set_val(Trig, GPIO_LEVEL_LOW);

    uapi_pin_set_mode(Echo, HAL_PIO_FUNC_GPIO);
    uapi_gpio_set_dir(Echo, GPIO_DIRECTION_INPUT);
}

// 获取测距（单位：cm）
float GetDistance(void)
{
    uint64_t start_time = 0, end_time = 0;
    uint64_t timeout_start = uapi_systick_get_us();

    // 发送10us以上高电平
    uapi_gpio_set_val(Trig, GPIO_LEVEL_HIGH);
    uapi_systick_delay_us(100);
    uapi_gpio_set_val(Trig, GPIO_LEVEL_LOW);

    while (uapi_gpio_get_val(Echo) == GPIO_LEVEL_LOW) {
        if (uapi_systick_get_us() - timeout_start > 30000) return -1;
    }
    start_time = uapi_systick_get_us();


    while (uapi_gpio_get_val(Echo) == GPIO_LEVEL_HIGH) {
        if (uapi_systick_get_us() - start_time > 30000) return -1;
    }
    end_time = uapi_systick_get_us();

    // 计算距离（单位：cm）
    float distance = (end_time - start_time) * 0.0346f / 2.0f;
    return distance;
}

