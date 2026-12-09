// File: Smartwatch_OS/main/qmi8658.h
// Minimal QMI8658 6-axis IMU driver (accelerometer + gyroscope) on the board's shared I2C bus.
#ifndef QMI8658_H
#define QMI8658_H

#include <stdbool.h>

bool qmi8658_init(void);                              // finds the chip (0x6B / 0x6A), starts accel + gyro
bool qmi8658_read(float acc_g[3], float gyr_dps[3]);  // accel in g, gyro in degrees/second
void qmi8658_deinit(void);                            // sensors off, I2C device released

#endif
