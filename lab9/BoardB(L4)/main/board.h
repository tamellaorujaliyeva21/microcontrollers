#include <stdint.h>
#include "driver/gpio.h"

#define BUTTON_IO_NUM           CONFIG_BUTTON_IO_NUM

void board_init(void);
void board_rgb_set(uint8_t onoff);   // add this line
