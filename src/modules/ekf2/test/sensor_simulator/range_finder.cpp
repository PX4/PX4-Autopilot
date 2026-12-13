#include "range_finder.h"

namespace sensor_simulator
{
namespace sensor
{

RangeFinder::RangeFinder(std::shared_ptr<Ekf> ekf): Sensor(ekf)
{
}

RangeFinder::~RangeFinder()
{
}

void RangeFinder::send(uint64_t time)
{
	_range_sample.time_us = time;
	_range_sample.min_distance = _min_distance;
	_range_sample.max_distance = _max_distance;

	if (!_has_explicit_state) {
		if (!PX4_ISFINITE(_range_sample.rng) || _range_sample.rng > _max_distance) {
			_range_sample.state = estimator::RangeState::NO_RETURN;

		} else if (_range_sample.rng < _min_distance) {
			_range_sample.state = estimator::RangeState::TOO_CLOSE;

		} else if (_range_sample.quality == 0) {
			_range_sample.state = estimator::RangeState::BAD_QUALITY;

		} else {
			_range_sample.state = estimator::RangeState::VALID;
		}
	}

	_ekf->setRangeData(_range_sample);
}

void RangeFinder::setData(float range_data_meters, int8_t range_quality)
{
	_range_sample.rng = range_data_meters;
	_range_sample.quality = range_quality;
	_has_explicit_state = false;
}

void RangeFinder::setState(estimator::RangeState state)
{
	_range_sample.state = state;
	_has_explicit_state = true;
}

void RangeFinder::setLimits(float min_distance_m, float max_distance_m)
{
	_min_distance = min_distance_m;
	_max_distance = max_distance_m;
}

} // namespace sensor
} // namespace sensor_simulator
