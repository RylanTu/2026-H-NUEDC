#ifndef __ZDT_AUTO_HOME_H
#define __ZDT_AUTO_HOME_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
	ZDT_HOME_IDLE = 0,
	ZDT_HOME_STARTUP_WAIT,
	ZDT_HOME_STOP_SENT,
	ZDT_HOME_ENABLE_SENT,
	ZDT_HOME_RETURNING,
	ZDT_HOME_ZERO_SENT,
	ZDT_HOME_FINAL_ENABLE_SENT,
	ZDT_HOME_READY,
	ZDT_HOME_FAULT
} ZDT_AutoHomeState_t;

void ZDT_AutoHomeInit(uint32_t now_ms);
void ZDT_AutoHomeService(uint32_t now_ms);
ZDT_AutoHomeState_t ZDT_AutoHomeGetState(void);
bool ZDT_AutoHomeIsReady(void);

#endif
