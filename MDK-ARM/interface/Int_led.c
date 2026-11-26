#include "int_led.h"


void Int_led_on(LED_Struct *led)
{
    //直接修改引脚为低电平
    HAL_GPIO_WritePin(led->port, led->pin, GPIO_PIN_RESET);
}


void Int_led_off(LED_Struct *led)
{
    //直接修改引脚为高电平
    HAL_GPIO_WritePin(led->port, led->pin, GPIO_PIN_SET);
}

void Int_led_toggle(LED_Struct *led)
{
    //翻转引脚的电平
    HAL_GPIO_TogglePin(led->port, led->pin);
}


