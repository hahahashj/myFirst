#ifndef __TRAIL_H
#define __TRAIL_H

#include "ti_msp_dl_config.h"

void Trail_Init(void);
int Trail_Task(void);
void handle_button_press(void);

// -- NEW: Extern declarations for global state variables --
extern volatile int g_target_laps;
extern volatile bool g_run_completed;

#endif