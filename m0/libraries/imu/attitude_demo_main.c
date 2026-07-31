#include "zf_common_headfile.h"
#include "imu660ra_attitude.h"

static void attitude_demo_show_layout(void);
static void attitude_demo_show_error(const char *message);

int attitude_demo_main(void)
{
    uint8 imu_init_state = 0;

    oled_init();
    oled_clear();
    oled_show_string(0, 0, "IMU660RA init...");

    imu_init_state = imu660ra_init();
    if (imu_init_state)
    {
        attitude_demo_show_error("IMU660RA ERR");
        return 1;
    }

    imu660ra_attitude_init(IMU660RA_ATTITUDE_DEFAULT_SAMPLE_RATE_HZ);
    attitude_demo_show_layout();

    while (1)
    {
        imu660ra_attitude_update();
        oled_show_float(48, 0,  imu660ra_attitude_roll,  7, 2);
        oled_show_float(48, 16, imu660ra_attitude_pitch, 7, 2);
        oled_show_float(48, 32, imu660ra_attitude_yaw,   7, 2);
        system_delay_ms(IMU660RA_ATTITUDE_UPDATE_PERIOD_MS);
    }
}

static void attitude_demo_show_layout(void)
{
    oled_clear();
    oled_show_string(0, 0,  "ROLL :");
    oled_show_string(0, 16, "PITCH:");
    oled_show_string(0, 32, "YAW  :");
}

static void attitude_demo_show_error(const char *message)
{
    oled_clear();
    oled_show_string(0, 0, "ERROR:");
    oled_show_string(0, 16, message);
}