/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

// SCALAR runs the raw packed kernel. BANK runs the production bank, including its dispatch.
// SEQUENTIAL runs one NotchFilter per slot and skips the disabled ones, as the gyro path did before the bank.

#include <drivers/drv_hrt.h>
#include <mathlib/math/filter/MedianFilter.hpp>
#include <mathlib/math/filter/NotchFilterBank.hpp>
#include <unit_test.h>

namespace MicroBenchNotch
{

class MicroBenchNotch : public UnitTest
{
public:
	bool run_tests() override
	{
		ut_run_test(benchmark);
		return _tests_failed == 0;
	}

private:
	static constexpr int Samples = 512;
	static constexpr int Trials = 21;
	static constexpr int Stages = 12;
	static constexpr float SampleRate = 2000.f;
	static constexpr float Bandwidth = 20.f;
	static constexpr float Tolerance = 1e-5f;

	enum Path { Scalar, Bank, Sequential, Paths };

	static uint64_t nowNs()
	{
#ifdef __PX4_POSIX
		// Simulation time can stand still during a lockstep benchmark.
		timespec ts{};
		system_clock_gettime(CLOCK_MONOTONIC, &ts);
		return uint64_t(ts.tv_sec) * 1000000000ULL + ts.tv_nsec;
#else
		return hrt_absolute_time() * 1000ULL;
#endif
	}

	template<int Channels, typename Apply>
	uint64_t timeBatches(int samples, int batch, Apply apply)
	{
		const uint64_t start = nowNs();

		for (int i = 0; i < samples; i += batch) {
			for (int channel = 0; channel < Channels; ++channel) {
				apply(&_samples[channel * (Samples / Channels) + i], batch, channel);
			}
		}

		return nowNs() - start;
	}

	bool benchmark()
	{
		for (int i = 0; i < Samples; ++i) {
			_input[i] = cosf(0.31f * i) + 0.3f * sinf(0.87f * i);
		}

		printf("notch,backend,layout,stages,batch,samples,trials,median_ns_per_sample,max_abs_error\n");

		if (!measure(_axis_bank, "axis_single", 1, 1) || !measure(_axis_bank, "axis_dense", 2, 1)) {
			return false;
		}

#if !defined(CONSTRAINED_FLASH)
		return measure(_axis_bank, "axis_dense", 3, 1)
		       && measure(_axis_bank, "axis_sparse", 3, 2)
		       && measure(_axis_bank, "axis_dense", 5, 1)
		       && measure(_esc_bank, "esc_single", 1, 1)
		       && measure(_esc_bank, "esc_dense", 3, 1)
		       && measure(_esc_bank, "esc_sparse", 3, 5)
		       && measure(_esc_bank, "esc_dense", 6, 1)
		       && measure(_esc_bank, "esc_dense", Stages, 1);
#else
		return true;
#endif
	}

	template<int N, int Channels>
	bool measure(math::NotchFilterBank<N, Channels> &bank, const char *layout, int stages, int stride)
	{
		ut_assert("stage layout fits bank", (stages - 1) * stride < N);
		constexpr const char *names[] {"SCALAR", "BANK", "SEQUENTIAL"};
		// Gyro callbacks see 1 sample without a FIFO and 4-32 with one. 3 runs the odd tail after the paired loop.
		constexpr int batches[] {1, 3, 4, 8, 16, 32};
		constexpr int samples_per_channel = Samples / Channels;
		bank = {};
		memcpy(_expected, _input, sizeof(_input));

		for (int channel = 0; channel < Channels; ++channel) {
			for (int slot = 0; slot < N; ++slot) {
				_sequential[channel][slot].disable();
			}
		}

		// Dense and sparse layouts use the same coefficients in the same order.
		for (int i = 0; i < stages; ++i) {
			const float frequency = 100.f + 50.f * i;
			ut_assert("bank tuning", bank.setParameters(i * stride, SampleRate, frequency, Bandwidth));
			math::notch::Parameters params;
			ut_assert("kernel tuning", params.set(SampleRate, frequency, Bandwidth, &_coefficients[i * math::notch::CoefficientCount])
				  != math::notch::Parameters::Update::Invalid);
			math::NotchFilter<float> reference;
			ut_assert("reference tuning", reference.setParameters(SampleRate, frequency, Bandwidth));

			for (int channel = 0; channel < Channels; ++channel) {
				ut_assert("sequential tuning", _sequential[channel][i * stride].setParameters(SampleRate, frequency, Bandwidth));
				reference.reset(0.f);
				reference.applyArray(&_expected[channel * samples_per_channel], samples_per_channel);
			}
		}

		for (int batch : batches) {
			const int samples = samples_per_channel - samples_per_channel % batch;
			const int total_samples = Channels * samples;
			math::MedianFilter<uint64_t, Trials> elapsed[Paths];
			float max_error[Paths] {};

			// Warm up once and rotate the order. Preserve state across batches, not trials.
			for (int trial = 0; trial <= Trials; ++trial) {
				for (int slot = 0; slot < Paths; ++slot) {
					const int path = (trial + slot) % Paths;
					memcpy(_samples, _input, sizeof(_samples));
					memset(_state, 0, sizeof(_state));
					uint64_t duration;

					if (path == Scalar) {
						duration = timeBatches<Channels>(samples, batch, [this, stages](float * data, int count, int channel) {
							math::notch::applyScalar(data, count, stages, _coefficients, _state[channel]);
						});

					} else if (path == Bank) {
						// Seed each channel before timing, without keeping a second bank on the stack.
						for (int i = 0; i < stages; ++i) {
							bank.reset(i * stride);
						}

						for (int channel = 0; channel < Channels; ++channel) {
							float seed = 0.f;
							bank.applyArray(&seed, 1, channel);
						}

						duration = timeBatches<Channels>(samples, batch, [&bank](float * data, int count, int channel) {
							bank.applyArray(data, count, channel);
						});

					} else {
						for (int channel = 0; channel < Channels; ++channel) {
							for (int i = 0; i < stages; ++i) {
								_sequential[channel][i * stride].reset(0.f);
							}
						}

						duration = timeBatches<Channels>(samples, batch, [this](float * data, int count, int channel) {
							for (int i = 0; i < N; ++i) {
								if (_sequential[channel][i].getNotchFreq() > 0.f) {
									_sequential[channel][i].applyArray(data, count);
								}
							}
						});
					}

					if (trial > 0) {
						elapsed[path].insert(duration);
					}

					for (int channel = 0; channel < Channels; ++channel) {
						for (int i = 0; i < samples; ++i) {
							const int index = channel * samples_per_channel + i;
							const float error = fabsf(_samples[index] - _expected[index]);

							if (!PX4_ISFINITE(error) || error > Tolerance) {
								PX4_ERR("%s %s stages=%d batch=%d trial=%d channel=%d sample=%d error=%g", names[path], layout, stages, batch,
									trial, channel, i, (double)error);
								return false;
							}

							max_error[path] = math::max(max_error[path], error);
						}
					}
				}
			}

			for (int path = 0; path < Paths; ++path) {
				printf("notch,%s,%s,%d,%d,%d,%d,%.2f,%.8g\n", names[path], layout, stages, batch,
				       total_samples, Trials, (double)elapsed[path].median() / total_samples, (double)max_error[path]);
			}
		}

		return true;
	}

	float _input[Samples];
	float _samples[Samples];
	float _expected[Samples];
	float _state[3][math::notch::StateCount * Stages];
	float _coefficients[math::notch::CoefficientCount * Stages];
#if !defined(CONSTRAINED_FLASH)
	math::NotchFilterBank<5> _axis_bank;
	math::NotchFilterBank<Stages, 3> _esc_bank;
	math::NotchFilter<float> _sequential[3][Stages];
#else
	math::NotchFilterBank<2> _axis_bank;
	math::NotchFilter<float> _sequential[1][2];
#endif
};

ut_declare_test_c(test_microbench_notch, MicroBenchNotch)

} // namespace MicroBenchNotch
