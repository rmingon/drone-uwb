#pragma once

bool imu_init(void);
bool imu_ready(void);
bool imu_read(float gyro_dps[3], float accel_g[3]);
