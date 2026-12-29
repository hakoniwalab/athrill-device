/* SPDX-License-Identifier: MIT */
#include "ev3_runtime.h"

#include <math.h>
#include <string.h>

static const char *const sensor_fields[] = {
	[TOUCH_1] = "pressed", [TOUCH_2] = "pressed", [COLOUR] = "reflected,ambient,red,green,blue",
	[GYRO] = "angle_deg,rate_dps", [ULTRASONIC] = "distance_m"
};

sint32 ev3_runtime_open_trace(Ev3Runtime *runtime, const AthrillDeviceCreateArgs *args)
{
	const char *path = ev3_setting(args, "DEVICE_CONFIG_EV3_TRACE_FILE");
	if (!path) {
		return 0;
	}
	FILE *trace = fopen(path, "w");
	if (!trace) {
		fprintf(stderr, "ev3: cannot write DEVICE_CONFIG_EV3_TRACE_FILE %s\n", path);
		return -1;
	}
	runtime->trace = trace;
	fprintf(trace, "time_usec");
	for (unsigned i = 0; i < EV3_PORTS; i++) {
		if (runtime->config.motors[i]) {
			int port = 'A' + i;
			fprintf(trace, ",%c_duty,%c_brake,%c_coast,%c_target_rad_s,%c_angle_rad,%c_speed_rad_s",
				port, port, port, port, port, port);
		}
	}
	for (unsigned i = 0; i < EV3_PORTS; i++) {
		SensorKind kind = runtime->config.sensors[i];
		if (kind) {
			const char *field = sensor_fields[kind];
			while (field) {
				fprintf(trace, ",%u_%.*s", i + 1, (int)strcspn(field, ","), field);
				field = strchr(field, ',');
				if (field) {
					field++;
				}
			}
		}
	}
	if (hako_sensor_link_has_pose(runtime->link)) {
		fprintf(trace, ",x_m,y_m,z_m,roll_rad,pitch_rad,yaw_rad");
	}
	fprintf(trace, "\n");
	return 0;
}

static sint32 write_trace(Ev3Runtime *runtime, const Ev3Drive drives[], const AthrillDeviceEv3Sample *sample)
{
	FILE *trace = runtime->trace;
	fprintf(trace, "%llu", (unsigned long long)hako_sensor_link_time_usec(runtime->link));
	for (unsigned i = 0; i < EV3_PORTS; i++) {
		if (runtime->config.motors[i]) {
			const Ev3Wheel *wheel = &runtime->wheels[i];
			fprintf(trace, ",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", drives[i].duty, drives[i].brake,
				drives[i].coast, wheel->target, wheel->angle, wheel->speed);
		}
	}
	for (unsigned i = 0; i < EV3_PORTS; i++) {
		SensorKind kind = runtime->config.sensors[i];
		switch (kind) {
		case TOUCH_1:
		case TOUCH_2:
			fprintf(trace, ",%d", sample->touch[kind - TOUCH_1]);
			break;
		case COLOUR:
			fprintf(trace, ",%.17g,%.17g,%.17g,%.17g,%.17g", sample->reflected, sample->ambient,
				sample->red, sample->green, sample->blue);
			break;
		case GYRO:
			fprintf(trace, ",%.17g,%.17g", sample->angle, sample->rate);
			break;
		case ULTRASONIC:
			fprintf(trace, ",%.17g", sample->distance);
			break;
		case OPEN_PORT:
			break;
		}
	}
	if (hako_sensor_link_has_pose(runtime->link)) {
		HakoVehiclePoseSample pose;
		if (!hako_sensor_link_read_pose(runtime->link, &pose)) {
			return -1;
		}
		fprintf(trace, ",%.17g,%.17g,%.17g,%.17g,%.17g,%.17g",
			pose.x, pose.y, pose.z, pose.roll, pose.pitch, pose.yaw);
	}
	return fprintf(trace, "\n") < 0 ? -1 : 0;
}

static bool find_sensor(HakoSensorLink *link, SensorKind kind, const char *name, uint32 *index)
{
	switch (kind) {
	case TOUCH_1:
	case TOUCH_2:
		return hako_sensor_link_find_touch(link, name, index);
	case COLOUR:
		return hako_sensor_link_find_rgb_images(link, name, index);
	case GYRO:
		return hako_sensor_link_find_imu(link, name, index);
	case ULTRASONIC:
		return hako_sensor_link_find_range(link, name, index);
	case OPEN_PORT:
		return true;
	}
	return false;
}

sint32 ev3_runtime_open(Ev3Runtime *runtime, const AthrillDeviceCreateArgs *args)
{
	HakoSensorLinkConfig config = {
		.aircraft_config_path = ev3_setting(args, "DEVICE_CONFIG_EV3_MANIFEST"),
		.sensor_library_path = ev3_setting(args, "DEVICE_CONFIG_EV3_SENSOR_LIBRARY"),
		.sensor_library_function = ev3_setting(args, "DEVICE_CONFIG_EV3_SENSOR_FUNCTION"),
		.pose_body = ev3_setting(args, "DEVICE_CONFIG_EV3_BODY"),
		.runtime_commands = ev3_setting(args, "DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS"),
		.runtime_send = ev3_setting(args, "DEVICE_CONFIG_ROBOT_RUNTIME_SEND")
	};
	if (!config.aircraft_config_path || !*config.aircraft_config_path) {
		fprintf(stderr, "ev3-body: needs DEVICE_CONFIG_EV3_MANIFEST\n");
		return -1;
	}
	if (ev3_configure(args, &runtime->config, TRUE) != 0 ||
	    !hako_sensor_link_initialize(&config, &runtime->link)) {
		return -1;
	}
	if (config.pose_body && !hako_sensor_link_has_pose(runtime->link)) {
		fprintf(stderr, "ev3-body: unknown body %s\n", config.pose_body);
		return -1;
	}
	for (unsigned i = 0; i < EV3_PORTS; i++) {
		const char *name = runtime->config.sensor_names[i];
		if (!find_sensor(runtime->link, runtime->config.sensors[i], name, &runtime->sensors[i].index)) {
			fprintf(stderr, "ev3-body: port %u: unknown or incompatible sensor %s\n", i + 1, name);
			return -1;
		}
		if (runtime->config.motors[i] &&
		    !hako_sensor_link_find_wheel(runtime->link, runtime->config.motor_names[i], &runtime->wheels[i].index)) {
			return -1;
		}
	}
	return 0;
}

void ev3_runtime_close(Ev3Runtime *runtime)
{
	if (runtime->trace) {
		fclose(runtime->trace);
	}
	if (runtime->link) {
		hako_sensor_link_cleanup(runtime->link);
	}
}

static sint32 mean_rgb(const HakoRobotRuntimeRgbImagesV1 *images, double rgb[3])
{
	if (!images->camera_count || !images->cameras) {
		return -1;
	}
	const HakoRobotRuntimeRgbCameraImageV1 *camera = images->cameras;
	uint32 width = camera->width, height = camera->height;
	if (!width || !height || !camera->rgb || camera->rgb_byte_count / 3 / width < height) {
		return -1;
	}
	/* Pixel centres in half-pixel units, measured from the middle of the image. */
	double radius = width < height ? width : height;
	double sum[3] = { 0 };
	size_t count = 0;
	for (uint32 y = 0; y < height; y++) {
		double dy = 2.0 * y + 1 - height;
		for (uint32 x = 0; x < width; x++) {
			double dx = 2.0 * x + 1 - width;
			if (dx * dx + dy * dy <= radius * radius) {
				const uint8_t *pixel = camera->rgb + 3 * ((size_t)y * width + x);
				for (unsigned c = 0; c < 3; c++) {
					sum[c] += pixel[c];
				}
				count++;
			}
		}
	}
	for (unsigned c = 0; c < 3; c++) {
		rgb[c] = sum[c] / (255.0 * count);
	}
	return 0;
}

static int32_t read_colour(HakoSensorLink *link, Ev3Sensor *sensor, AthrillDeviceEv3Sample *sample)
{
	HakoRobotRuntimeRgbImagesV1 images;
	int32_t result = hako_sensor_link_read_rgb_images(link, sensor->index, &images);
	if (result != HAKO_ROBOT_RUNTIME_OK) {
		return result;
	}
	if (!sensor->sampled || sensor->time_usec != images.sample_time_usec) {
		if (mean_rgb(&images, sensor->rgb) != 0) {
			return HAKO_ROBOT_RUNTIME_ERROR;
		}
		sensor->sampled = TRUE;
		sensor->time_usec = images.sample_time_usec;
	}
	sample->red = sensor->rgb[0];
	sample->green = sensor->rgb[1];
	sample->blue = sensor->rgb[2];
	sample->reflected = 100 * sample->red;
	return result;
}

static int32_t read_gyro(HakoSensorLink *link, Ev3Sensor *sensor, AthrillDeviceEv3Sample *sample)
{
	HakoRobotRuntimeImuV1 imu;
	int32_t result = hako_sensor_link_read_imu(link, sensor->index, &imu);
	if (result == HAKO_ROBOT_RUNTIME_OK) {
		sample->rate = -imu.angular_velocity_rad_per_sec[2] * (180 / 3.14159265358979323846);
		if (imu.sample_time_usec > sensor->time_usec) {
			sensor->angle += sample->rate * (imu.sample_time_usec - sensor->time_usec) / 1000000.0;
			sensor->time_usec = imu.sample_time_usec;
		}
	}
	sample->angle = sensor->angle;
	return result;
}

static int32_t read_sensor(Ev3Runtime *runtime, unsigned i, AthrillDeviceEv3Sample *sample)
{
	HakoSensorLink *link = runtime->link;
	Ev3Sensor *sensor = &runtime->sensors[i];
	SensorKind kind = runtime->config.sensors[i];
	HakoRobotRuntimeTouchV1 touch;
	HakoRobotRuntimeRangeV1 range;
	int32_t result;
	switch (kind) {
	case TOUCH_1:
	case TOUCH_2:
		result = hako_sensor_link_read_touch(link, sensor->index, &touch);
		if (result == HAKO_ROBOT_RUNTIME_OK) {
			sample->touch[kind - TOUCH_1] = touch.pressed != 0;
		}
		return result;
	case ULTRASONIC:
		result = hako_sensor_link_read_range_sample(link, sensor->index, &range);
		if (result == HAKO_ROBOT_RUNTIME_OK && isfinite(range.range_m) && range.range_m <= 2.55) {
			sample->distance = range.range_m;
		}
		return result;
	case COLOUR:
		return read_colour(link, sensor, sample);
	case GYRO:
		return read_gyro(link, sensor, sample);
	case OPEN_PORT:
		return HAKO_ROBOT_RUNTIME_OK;
	}
	return HAKO_ROBOT_RUNTIME_ERROR;
}

static sint32 read_state(Ev3Runtime *runtime, AthrillDeviceEv3Sample *sample, char error[EV3_ERROR_SIZE])
{
	*sample = (AthrillDeviceEv3Sample){ .distance = INFINITY };
	for (unsigned i = 0; i < EV3_PORTS; i++) {
		Ev3Wheel *wheel = &runtime->wheels[i];
		if (runtime->config.motors[i] &&
		    !hako_sensor_link_read_wheel_state(runtime->link, wheel->index, &wheel->angle, &wheel->speed)) {
			return -1;
		}
		int32_t result = read_sensor(runtime, i, sample);
		if (result != HAKO_ROBOT_RUNTIME_OK && result != HAKO_ROBOT_RUNTIME_NOT_READY) {
			snprintf(error, EV3_ERROR_SIZE, "ev3-body: sensor %u read failed (%d)", i + 1, result);
			return -1;
		}
	}
	return 0;
}

sint32 ev3_runtime_reset(Ev3Runtime *runtime, AthrillDeviceEv3Sample *sample)
{
	char error[EV3_ERROR_SIZE] = { 0 };
	for (unsigned i = 0; i < EV3_PORTS; i++) {
		Ev3Sensor *sensor = &runtime->sensors[i];
		sensor->angle = 0;
		sensor->time_usec = hako_sensor_link_time_usec(runtime->link);
		sensor->sampled = FALSE;
	}
	if (read_state(runtime, sample, error) != 0) {
		if (*error) {
			fprintf(stderr, "%s\n", error);
		}
		return -1;
	}
	return 0;
}

sint32 ev3_runtime_step(Ev3Runtime *runtime, const Ev3Drive drives[], AthrillDeviceEv3Sample *sample,
	char error[EV3_ERROR_SIZE])
{
	*error = 0;
	for (unsigned i = 0; i < EV3_PORTS; i++) {
		MotorKind kind = runtime->config.motors[i];
		if (kind) {
			Ev3Wheel *wheel = &runtime->wheels[i];
			wheel->target = ev3_motor_target(kind, runtime->config.battery_mv, &drives[i], wheel->speed);
			const char *reason = NULL;
			if (!hako_sensor_link_try_write_wheel(runtime->link, wheel->index, wheel->target, &reason)) {
				if (reason) {
					snprintf(error, EV3_ERROR_SIZE,
						"ERROR: hako_sensor_device: Robot Runtime: the speed of a wheel: %s", reason);
				}
				return -1;
			}
		}
	}
	uint64 last = hako_sensor_link_time_usec(runtime->link);
	HakoSensorSample time;
	HakoGpsSample gps;
	bool has_gps;
	if (!hako_sensor_link_advance(runtime->link, last) ||
	    !hako_sensor_link_read(runtime->link, last, &time, &gps, &has_gps)) {
		const char *reason = "no sample";
		(void)hako_sensor_link_state(runtime->link, &reason);
		snprintf(error, EV3_ERROR_SIZE, "ev3-body: %s", reason);
		return -1;
	}
	if (read_state(runtime, sample, error) != 0) {
		return -1;
	}
	return runtime->trace ? write_trace(runtime, drives, sample) : 0;
}

void ev3_sample_fields(AthrillDeviceEv3Sample *sample, const AthrillStateIo *io)
{
	ATHRILL_STATE_BOOL(io, sample, touch[0]);
	ATHRILL_STATE_BOOL(io, sample, touch[1]);
	ATHRILL_STATE_F64(io, sample, reflected);
	ATHRILL_STATE_F64(io, sample, red);
	ATHRILL_STATE_F64(io, sample, green);
	ATHRILL_STATE_F64(io, sample, blue);
	ATHRILL_STATE_F64(io, sample, distance);
	ATHRILL_STATE_F64(io, sample, angle);
	ATHRILL_STATE_F64(io, sample, rate);
	if (io->mode == ATHRILL_STATE_LOAD) {
		sample->ambient = 0;
	}
}

void ev3_runtime_fields(Ev3Runtime *runtime, const AthrillStateIo *io)
{
	hako_sensor_link_fields(runtime->link, io);
	for (unsigned i = 0; i < EV3_PORTS; i++) {
		if (runtime->config.motors[i]) {
			ATHRILL_STATE_F64(io, runtime, wheels[i].speed);
		}
	}
	for (unsigned i = 0; i < EV3_PORTS; i++) {
		SensorKind kind = runtime->config.sensors[i];
		if (kind == GYRO) {
			ATHRILL_STATE_F64(io, runtime, sensors[i].angle);
			ATHRILL_STATE_U64(io, runtime, sensors[i].time_usec);
		} else if (kind == COLOUR && ATHRILL_STATE_BOOL(io, runtime, sensors[i].sampled)) {
			ATHRILL_STATE_U64(io, runtime, sensors[i].time_usec);
			for (unsigned c = 0; c < 3; c++) {
				ATHRILL_STATE_F64(io, runtime, sensors[i].rgb[c]);
			}
		}
	}
}
