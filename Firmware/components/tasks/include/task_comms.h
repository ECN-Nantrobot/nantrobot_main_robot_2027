#pragma once

#define IMU_PERIOD_MS       10
#define ODOM_PERIOD_MS      20
#define GRIPPER_PERIOD_MS   50

void task_comms(void* pvParams);