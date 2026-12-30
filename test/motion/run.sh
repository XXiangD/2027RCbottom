#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
bin=$(mktemp /tmp/volleyball-motion-test.XXXXXX)
trap 'rm -f "$bin"' EXIT
cc -std=c11 "${MOTION_TEST_OPT:--O2}" -Wall -Wextra -Werror \
  -ICore/application test/motion/test_motion.c \
  Core/application/position_controller.c Core/application/motion_profile.c -lm -o "$bin"
"$bin"

cc -std=c11 "${MOTION_TEST_OPT:--O2}" -Wall -Wextra -Werror \
  -ICore/application test/motion/test_response.c Core/application/response_test.c -lm -o "$bin"
"$bin"

cc -std=c11 "${MOTION_TEST_OPT:--O2}" -Wall -Wextra -Werror \
  -DMOTION_AUTO_ENABLED=0 -ICore/application test/motion/test_interlock.c \
  Core/application/position_controller.c Core/application/motion_profile.c -lm -o "$bin"
"$bin"
cc -std=c11 "${MOTION_TEST_OPT:--O2}" -Wall -Wextra -Werror \
  -include test/motion/host_shim.h -ICore/application -ICore/Inc \
  -IDrivers/CMSIS/Device/ST/STM32F4xx/Include \
  test/motion/test_swerve.c Core/application/swerve_module.c \
  Core/application/swerve_chassis.c Core/Src/pid.c -lm -o "$bin"
"$bin"
cc -std=c11 "${MOTION_TEST_OPT:--O2}" -Wall -Wextra -Werror \
  -DSKIP_BMI088 -include test/motion/robot_host_shim.h \
  -ICore/application -ICore/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc \
  test/motion/test_route.c Core/application/robot_control.c \
  Core/application/position_controller.c Core/application/motion_profile.c -lm -o "$bin"
"$bin" nominal
"$bin" slow
"$bin" stall
"$bin" low-gain
"$bin" half-gain
"$bin" manual
"$bin" vision
# 新增：单独检查视觉待命舵角和模式切换。
"$bin" standby
"$bin" rolling

cc -std=c11 "${MOTION_TEST_OPT:--O2}" -Wall -Wextra -Werror \
  -DVISION_NO_OPS_RESPONSE_TEST=1 -DSKIP_BMI088 -include test/motion/robot_host_shim.h \
  -ICore/application -ICore/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc \
  test/motion/test_route.c Core/application/robot_control.c Core/application/response_test.c \
  Core/application/position_controller.c Core/application/motion_profile.c -lm -o "$bin"
"$bin" response

cc -std=c11 "${MOTION_TEST_OPT:--O2}" -Wall -Wextra -Werror \
  -ICore/application test/motion/test_vision_launch.c \
  Core/application/position_controller.c Core/application/motion_profile.c -lm -o "$bin"
"$bin"
