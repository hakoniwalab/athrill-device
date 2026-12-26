/*
 * The scans of the Gazebo link's LiDAR (board/gazebo/README.md, "A LiDAR").
 * libhako_sensor_device_gz exports the function below: a device of another machine in the
 * same process reads the scans with it, for example the model of a LiDAR on that machine's UART.
 * SPDX-License-Identifier: MIT
 */
#ifndef HAKO_SENSOR_GZ_LIDAR_H
#define HAKO_SENSOR_GZ_LIDAR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HAKO_GZ_LIDAR_MAX_SAMPLES 4096U	/* in a turn */
#define HAKO_GZ_LIDAR_MAX_CHANNELS 128U
#define HAKO_GZ_LIDAR_MAX_RAYS 65536U	/* samples times channels */
#define HAKO_GZ_LIDAR_READ_SCAN_SYMBOL "hako_sensor_gz_lidar_read_scan_v1"

/* What a scan is. All its rays are cast at one moment, time_usec of the vehicle's machine. */
typedef struct {
	uint64_t sequence;	/* 0 for the first scan, then one more for each */
	uint64_t time_usec;
	uint32_t samples;	/* directions around the sensor's z axis */
	uint32_t channels;	/* one for a 2D LiDAR */
	float angle_min_rad;	/* the first sample, counterclockwise from the sensor's x axis */
	float angle_step_rad;
	float elevation_min_rad;	/* the lowest channel, up from the sensor's x-y plane */
	float elevation_step_rad;
	float range_min_m;
	float range_max_m;
} HakoGzLidarScan;

/* The scan with this number: 1 when it was copied, 0 when it is not there yet, and -1 when it is
 * gone (the last 16 are kept), there is no LiDAR, or ranges has no room for samples * channels
 * distances. ranges[channel * samples + sample] is a distance in metres, infinity for nothing
 * within the range. Any thread may call it. */
typedef int (*HakoGzLidarReadScan)(uint64_t sequence, HakoGzLidarScan *scan, float *ranges, uint32_t capacity);

#ifdef __cplusplus
}
#endif

#endif
