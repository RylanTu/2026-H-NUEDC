#include "IMU660RA.h"

#define IMU660RA_DISPLAY_DIVIDER    (2U)

static volatile uint8 _display_ready;
static volatile uint8 _runtime_ready;
static uint8          _layout_drawn;

/* Draw a float value at (x,y) — used only after data area is pre-cleared */
static void IMU660RA_DrawFloat(u8 x, u8 y, float val, u8 size)
{
    u8  x_pos = x;
    int int_part, dec_part;

    if (val < 0.0f)
    {
        OLED_ShowChar(x_pos, y, '-', size);
        x_pos += size / 2;
        val = -val;
    }

    int_part = (int)val;
    dec_part = (int)((val - int_part) * 100.0f + 0.5f);

    if (dec_part >= 100)
    {
        dec_part = 0;
        int_part++;
    }

    OLED_ShowNum(x_pos, y, (u32)int_part, 3, size);
    x_pos += (size / 2) * 3;
    OLED_ShowChar(x_pos, y, '.', size);
    x_pos += size / 2;

    if (dec_part < 10)
    {
        OLED_ShowChar(x_pos, y, '0', size);
        x_pos += size / 2;
    }
    OLED_ShowNum(x_pos, y, (u32)dec_part, 2, size);
}

/* Clear old data area with spaces, then draw new value */
static void IMU660RA_UpdateValue(u8 x, u8 y, float val, u8 size)
{
    /* 8 spaces at size=12 → 48px wide, covers the full float area */
    OLED_ShowString(x, y, (u8 *)"        ", size);
    IMU660RA_DrawFloat(x, y, val, size);
}

/* PIT callback: run attitude update every 5ms, signal display at ~100Hz */
static void IMU660RA_PitHandler(uint32 event, void *ptr)
{
    static uint8 divider = 0;

    (void)event;
    (void)ptr;

    imu660ra_attitude_update();

    if (!_runtime_ready)
    {
        if (imu660ra_attitude_is_ready())
        {
            _runtime_ready = 1;
        }
        return;
    }

    divider++;
    if (divider >= IMU660RA_DISPLAY_DIVIDER)
    {
        divider = 0;
        _display_ready = 1;
    }
}

uint8 IMU660RA_Init(void)
{
    _runtime_ready = 0;
    _display_ready = 0;
    _layout_drawn  = 0;

    /* Initialize OLED */
    OLED_Init();
#ifdef IMU660RA_OLED_FLIP
    OLED_DisplayTurn(1);
#endif
    OLED_Clear();
    OLED_ShowString(0, 0, (u8 *)"IMU660RA INIT...", 12);
    OLED_Refresh();

    /* Initialize IMU660RA sensor */
    if (imu660ra_init())
    {
        OLED_Clear();
        OLED_ShowString(0, 16, (u8 *)"IMU ERR", 12);
        OLED_Refresh();
        return 1;
    }

    OLED_ShowString(0, 16, (u8 *)"CALIBRATING...", 12);
    OLED_Refresh();

    /* Initialize attitude fusion engine */
    imu660ra_attitude_init(IMU660RA_ATTITUDE_DEFAULT_SAMPLE_RATE_HZ);

    /* Start PIT timer for periodic attitude update */
    pit_us_init(PIT_TIM_G12, IMU660RA_ATTITUDE_UPDATE_PERIOD_US,
                IMU660RA_PitHandler, NULL);

    return 0;
}

void IMU660RA_Display(void)
{
    imu660ra_attitude_angle_struct angle;

    if (!_display_ready)
    {
        return;
    }
    _display_ready = 0;

    /* Draw static layout exactly once after gyro calibration finishes */
    if (_runtime_ready && !_layout_drawn)
    {
        _layout_drawn = 1;
        OLED_Clear();
        OLED_ShowString(0,  0, (u8 *)"=== IMU660RA ===", 12);
        OLED_ShowString(0, 18, (u8 *)"ROLL :", 12);
        OLED_ShowString(0, 32, (u8 *)"PITCH:", 12);
        OLED_ShowString(0, 46, (u8 *)"YAW  :", 12);
        OLED_Refresh();
    }

    /* Do not update values until static layout is on screen */
    if (!_layout_drawn)
    {
        return;
    }

    imu660ra_attitude_get_euler(&angle);

    /* Clear & redraw only the floating-point data area — no full-page clear */
    IMU660RA_UpdateValue(48, 18, angle.roll,  12);
    IMU660RA_UpdateValue(48, 32, angle.pitch, 12);
    IMU660RA_UpdateValue(48, 46, angle.yaw,   12);

    OLED_Refresh();
}
