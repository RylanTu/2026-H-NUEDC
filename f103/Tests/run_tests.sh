#!/usr/bin/env sh
set -eu

test_dir=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
project_dir=$(CDPATH= cd -- "$test_dir/.." && pwd)
home_test_exe=$(mktemp "${TMPDIR:-/tmp}/zdt_home_test.XXXXXX")
imu_test_exe=$(mktemp "${TMPDIR:-/tmp}/imu_attitude_test.XXXXXX")
driver_test_exe=$(mktemp "${TMPDIR:-/tmp}/mpu_driver_test.XXXXXX")
trap 'rm -f "$home_test_exe" "$imu_test_exe" "$driver_test_exe"' EXIT HUP INT TERM

cc -std=c99 -Wall -Wextra -Werror \
	-I"$project_dir/BSP/ZDT_Stepper" \
	"$project_dir/BSP/ZDT_Stepper/zdt_auto_home.c" \
	"$test_dir/test_zdt_auto_home.c" \
	-o "$home_test_exe"

"$home_test_exe"

cc -std=c99 -Wall -Wextra -Werror \
	-I"$project_dir/BSP/MPU6050" \
	-I"$project_dir/System" \
	"$project_dir/BSP/MPU6050/imu_attitude.c" \
	"$test_dir/test_imu_attitude.c" \
	-lm \
	-o "$imu_test_exe"

"$imu_test_exe"

cc -std=c99 -Wall -Wextra -Werror \
	-I"$project_dir/BSP/MPU6050" \
	-I"$project_dir/System" \
	"$project_dir/BSP/MPU6050/mpu6050_driver.c" \
	"$test_dir/test_mpu6050_driver.c" \
	-o "$driver_test_exe"

"$driver_test_exe"
