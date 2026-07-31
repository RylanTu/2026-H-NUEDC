#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "zdt_auto_home.h"

enum
{
	CALL_STOP = 1,
	CALL_ENABLE,
	CALL_HOME,
	CALL_ZERO
};

static int s_calls[16];
static int s_call_count;
static int s_fail_call;

#define CHECK(x) do { if (!(x)) { \
	fprintf(stderr, "line %d failed: %s\n", __LINE__, #x); exit(1); \
} } while (0)

static bool Record(int call)
{
	++s_call_count;
	s_calls[s_call_count - 1] = call;
	return (s_call_count != s_fail_call);
}

bool ZDT_MotorStopNow(void) { return Record(CALL_STOP); }
bool ZDT_MotorEnable(bool enable)
{
	CHECK(enable);
	return Record(CALL_ENABLE);
}
bool ZDT_MotorTriggerNearestHome(void) { return Record(CALL_HOME); }
bool ZDT_MotorResetPositionZero(void) { return Record(CALL_ZERO); }

static void TestNormal(void)
{
	s_call_count = 0;
	s_fail_call = 0;
	ZDT_AutoHomeInit(0U);

	ZDT_AutoHomeService(599U);
	CHECK(s_call_count == 0);
	ZDT_AutoHomeService(600U);
	CHECK(s_calls[0] == CALL_STOP);
	ZDT_AutoHomeService(620U);
	CHECK(s_calls[1] == CALL_ENABLE);
	ZDT_AutoHomeService(640U);
	CHECK(s_calls[2] == CALL_HOME);
	ZDT_AutoHomeService(4639U);
	CHECK(s_call_count == 3);
	ZDT_AutoHomeService(4640U);
	CHECK(s_calls[3] == CALL_ZERO);
	ZDT_AutoHomeService(4660U);
	CHECK(s_calls[4] == CALL_ENABLE);
	ZDT_AutoHomeService(4680U);
	CHECK(ZDT_AutoHomeIsReady());
}

static void TestFault(void)
{
	s_call_count = 0;
	s_fail_call = 1;
	ZDT_AutoHomeInit(0U);
	ZDT_AutoHomeService(600U);
	CHECK(ZDT_AutoHomeGetState() == ZDT_HOME_FAULT);
}

int main(void)
{
	TestNormal();
	TestFault();
	puts("ZDT auto-home tests passed");
	return 0;
}
