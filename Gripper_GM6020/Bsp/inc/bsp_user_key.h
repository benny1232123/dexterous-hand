#ifndef __BSP_USER_KEY_H__
#define __BSP_USER_KEY_H__

#include "gpio.h"

#define BUTTON_NOT_PRESSED      0
#define KEY_EVT_SHORT           1
#define KEY_EVT_LONG            2

#define KEY_LONG_PRESS_MS       1000

typedef enum
{
    NO_DETECT,
    DETECTING,
    DETECTED,
    LONG_FIRED
}KeyState;

int8_t  BSP_UserKey_Detect(void);
uint8_t BSP_UserKey_TakeEvent(void);
#endif
