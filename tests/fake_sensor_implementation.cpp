/* A made-up implementation with an IMU only: its accelerometer always reads x = FAKE_VALUE. */
#include "hakoniwa/sensor_adapter/sensor_adapter_implementation.hpp"

#include <memory>
#include <string>
#include <vector>

#if defined(FAKE_built_in)
#define FAKE_NAME built_in
#define FAKE_VALUE 1.0
#elif defined(FAKE_one)
#define FAKE_NAME one
#define FAKE_VALUE 2.0
#else
#define FAKE_NAME two
#define FAKE_VALUE 3.0
#endif
#define TEXT_(name) #name
#define TEXT(name) TEXT_(name)
#define DEFINE(name) HAKO_SENSOR_ADAPTER_DEFINE_IMPLEMENTATION(name)

namespace sa = hakoniwa::sensor_adapter;

namespace {

class FakeImu : public sa::IImuSensorAdapter {
public:
	bool step(const sa::ImuTruth&, sa::ImuSample& output, std::string&) override
	{
		output.accel.updated = true;
		output.accel.value = {FAKE_VALUE, 0.0, 0.0};
		output.gyro.updated = true;
		return true;
	}
	bool reset(std::string&) override { return true; }
	sa::ImuAdapterCapabilities capabilities() const override { return {}; }
	const std::vector<sa::LogColumn>& log_columns() const override { return columns_; }
	void log_values(std::vector<double>& values) const override { values.clear(); }
	bool calibration(sa::ImuCalibration&) const override { return false; }

private:
	std::vector<sa::LogColumn> columns_;
};

std::unique_ptr<sa::IImuSensorAdapter> createImu(const sa::ImuAdapterSetup&, std::string&)
{
	return std::make_unique<FakeImu>();
}

}  // namespace

DEFINE(FAKE_NAME)
{
	static const sa::SensorAdapterImplementation implementation = [] {
		sa::SensorAdapterImplementation value;
		value.name = TEXT(FAKE_NAME);
		value.create_imu = &createImu;
		return value;
	}();
	return &implementation;
}
