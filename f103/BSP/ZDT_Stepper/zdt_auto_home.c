#include "zdt_auto_home.h"

#include "zdt_config.h"
#include "zdt_motor.h"

static ZDT_AutoHomeState_t s_home_state = ZDT_HOME_IDLE;
static uint32_t s_home_deadline_ms = 0U;

static bool ZDT_TimeReached(uint32_t now_ms, uint32_t deadline_ms)
{
	/* 有符号差值写法可正确处理 uint32_t 毫秒计数回绕。 */
	return ((int32_t)(now_ms - deadline_ms) >= 0);
}

static void ZDT_HomeFault(void)
{
	(void)ZDT_MotorStopNow();
	s_home_state = ZDT_HOME_FAULT;
}

static void ZDT_FinishHome(uint32_t now_ms)
{
	if (!ZDT_MotorResetPositionZero())
	{
		ZDT_HomeFault();
		return;
	}
	s_home_deadline_ms = now_ms + ZDT_COMMAND_GAP_MS;
	s_home_state = ZDT_HOME_ZERO_SENT;
}

void ZDT_AutoHomeInit(uint32_t now_ms)
{
	s_home_deadline_ms = now_ms + ZDT_STARTUP_DELAY_MS;
	s_home_state = ZDT_HOME_STARTUP_WAIT;
}

void ZDT_AutoHomeService(uint32_t now_ms)
{
	switch (s_home_state)
	{
		case ZDT_HOME_STARTUP_WAIT:
			if (ZDT_TimeReached(now_ms, s_home_deadline_ms))
			{
				if (!ZDT_MotorStopNow())
				{
					ZDT_HomeFault();
					break;
				}
				s_home_deadline_ms = now_ms + ZDT_COMMAND_GAP_MS;
				s_home_state = ZDT_HOME_STOP_SENT;
			}
			break;

		case ZDT_HOME_STOP_SENT:
			if (ZDT_TimeReached(now_ms, s_home_deadline_ms))
			{
				if (!ZDT_MotorEnable(true))
				{
					ZDT_HomeFault();
					break;
				}
				s_home_deadline_ms = now_ms + ZDT_COMMAND_GAP_MS;
				s_home_state = ZDT_HOME_ENABLE_SENT;
			}
			break;

		case ZDT_HOME_ENABLE_SENT:
			if (ZDT_TimeReached(now_ms, s_home_deadline_ms))
			{
				if (!ZDT_MotorTriggerNearestHome())
				{
					ZDT_HomeFault();
					break;
				}
				s_home_deadline_ms = now_ms + ZDT_HOME_FIXED_WAIT_MS;
				s_home_state = ZDT_HOME_RETURNING;
			}
			break;

		case ZDT_HOME_RETURNING:
			if (ZDT_TimeReached(now_ms, s_home_deadline_ms))
			{
				ZDT_FinishHome(now_ms);
			}
			break;

		case ZDT_HOME_ZERO_SENT:
			if (ZDT_TimeReached(now_ms, s_home_deadline_ms))
			{
				if (!ZDT_MotorEnable(true))
				{
					ZDT_HomeFault();
					break;
				}
				s_home_deadline_ms = now_ms + ZDT_COMMAND_GAP_MS;
				s_home_state = ZDT_HOME_FINAL_ENABLE_SENT;
			}
			break;

		case ZDT_HOME_FINAL_ENABLE_SENT:
			if (ZDT_TimeReached(now_ms, s_home_deadline_ms))
			{
				s_home_state = ZDT_HOME_READY;
			}
			break;

		case ZDT_HOME_IDLE:
		case ZDT_HOME_READY:
		case ZDT_HOME_FAULT:
		default:
			break;
	}
}

ZDT_AutoHomeState_t ZDT_AutoHomeGetState(void)
{
	return s_home_state;
}

bool ZDT_AutoHomeIsReady(void)
{
	return (s_home_state == ZDT_HOME_READY);
}
