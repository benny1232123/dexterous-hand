#include "bsp_user_key.h"

KeyState keyState = NO_DETECT;
uint32_t overTick = 0;
static uint32_t pressTick = 0;
/* counters, not a cleared flag: KeyTask writes these, the 1 kHz control ISR reads them,
   and a byte write is atomic so no event can be swallowed by a read-clear race */
static volatile uint8_t evtShort = 0;
static volatile uint8_t evtLong  = 0;

/* Short press is decided on release (before the long-press threshold), a long press
   fires while still held, and LONG_FIRED swallows the release so one physical press
   yields exactly one event. */
int8_t BSP_UserKey_Detect(void)
{
    GPIO_PinState pinSta;
    uint32_t nowTick = HAL_GetTick();

    pinSta = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_15);

    if (keyState == NO_DETECT)
    {
        if (pinSta == GPIO_PIN_RESET)
        {
            keyState = DETECTING;
            pressTick = nowTick;
            overTick = nowTick + 100;//0.1s
        }
    }
    else if (keyState == DETECTING)
    {
        if ((int32_t)(nowTick - overTick) >= 0)
        {
            if (pinSta == GPIO_PIN_RESET)
            {
                keyState = DETECTED;
            }
            else
            {
                keyState = NO_DETECT;
            }
        }
    }
    else if (keyState == DETECTED)
    {
        if (pinSta == GPIO_PIN_SET)
        {
            keyState = NO_DETECT;
            evtShort++;
            return KEY_EVT_SHORT;
        }
        if ((nowTick - pressTick) >= KEY_LONG_PRESS_MS)
        {
            keyState = LONG_FIRED;
            evtLong++;
            return KEY_EVT_LONG;
        }
    }
    else if (keyState == LONG_FIRED)
    {
        if (pinSta == GPIO_PIN_SET)
        {
            keyState = NO_DETECT;
        }
    }
    return BUTTON_NOT_PRESSED;
}

/* Called from the 1 kHz control ISR only; one pending event per tick. */
uint8_t BSP_UserKey_TakeEvent(void)
{
    static uint8_t seenShort = 0;
    static uint8_t seenLong  = 0;

    if (evtShort != seenShort)
    {
        seenShort = evtShort;
        return KEY_EVT_SHORT;
    }
    if (evtLong != seenLong)
    {
        seenLong = evtLong;
        return KEY_EVT_LONG;
    }
    return BUTTON_NOT_PRESSED;
}
