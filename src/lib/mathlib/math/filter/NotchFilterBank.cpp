// SPDX-License-Identifier: BSD-3-Clause

#include "NotchFilterBank.hpp"

namespace math::notch
{

float initializeChannel(float sample, Stage settings[], int capacity, uint8_t channel_bit,
			const float coefficients[], float state[])
{
	// Pass the first sample through once so each new stage sees the output of its predecessors.
	for (int i = 0; i < capacity; ++i) {
		Stage &stage = settings[i];

		if (stage.params.frequency <= 0.f) {
			continue;
		}

		if (!(stage.initialized & channel_bit)) {
			seed(state, coefficients, sample);
			stage.initialized |= channel_bit;
		}

		sample = applySample(state, coefficients, sample);
		coefficients += CoefficientCount;
		state += StateCount;
	}

	return sample;
}

} // namespace math::notch
