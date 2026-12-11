#ifndef GRIPPER_TASK_H
#define GRIPPER_TASK_H

#include "cmsis_os.h"

#ifdef __cplusplus
extern "C" {
#endif

void GripperTask_Entry(void const *argument);

/* 1 kHz control step, called from the TIM1 update interrupt */
void GripperControl_OnTimer(void);

/* Emergency jog from the host: each 'L' (-1) / 'R' (+1) byte re-arms a 150 ms
   window; the control ISR advances the target while the stream stays alive.
   Called from the USB interrupt, must not block. */
void GripperJog_Command(int8_t dir);

#ifdef __cplusplus
}
#endif

#endif /* GRIPPER_TASK_H */
