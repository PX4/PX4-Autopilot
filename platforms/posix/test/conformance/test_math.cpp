/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_math.cpp
 *
 * The functions of <math.h> that PX4 calls, each with values that can be checked by hand.
 */

#include "conformance.h"

#include <float.h>
#include <math.h>

namespace
{

constexpr double kPi = 3.14159265358979323846;

/** Hides a value from the compiler, which would compute the results itself. */
template<class T>
T v(T value)
{
	volatile T hidden = value;
	return hidden;
}

/** The functions of <math.h> may differ in the last digits. */
void expect_close(double actual, double expected, const char *call)
{
	EXPECT_NEAR(actual, expected, fabs(expected) * 1e-15 * 8 + 1e-300) << call;
}

void expect_close(float actual, double expected, const char *call)
{
	EXPECT_NEAR(static_cast<double>(actual), expected, fabs(expected) * 1e-7 * 4 + 1e-40) << call;
}

} // namespace

#define EXPECT_CLOSE(call, expected) expect_close(call, expected, #call)

TEST(Math, Trigonometry)
{
	EXPECT_CLOSE(sin(v(kPi / 6)), 0.5);
	EXPECT_CLOSE(cos(v(kPi / 3)), 0.5);
	EXPECT_CLOSE(tan(v(kPi / 4)), 1);
	EXPECT_CLOSE(asin(v(0.5)), kPi / 6);
	EXPECT_CLOSE(acos(v(0.5)), kPi / 3);
	EXPECT_CLOSE(atan(v(1.0)), kPi / 4);
	EXPECT_CLOSE(atan2(v(1.0), v(-1.0)), 3 * kPi / 4);
	EXPECT_CLOSE(atan2(v(-1.0), v(-1.0)), -3 * kPi / 4);
	EXPECT_CLOSE(atan2(v(0.0), v(-1.0)), kPi);
	EXPECT_CLOSE(tanh(v(0.5)), 0.46211715726000975850);

	EXPECT_CLOSE(sinf(v(0.5f)), 0.47942553860420300027);
	EXPECT_CLOSE(cosf(v(0.5f)), 0.87758256189037271612);
	EXPECT_CLOSE(tanf(v(0.5f)), 0.54630248984379051326);
	EXPECT_CLOSE(asinf(v(0.5f)), kPi / 6);
	EXPECT_CLOSE(acosf(v(0.5f)), kPi / 3);
	EXPECT_CLOSE(atanf(v(1.f)), kPi / 4);
	EXPECT_CLOSE(atan2f(v(1.f), v(-1.f)), 3 * kPi / 4);
	EXPECT_CLOSE(tanhf(v(0.5f)), 0.46211715726000975850);
	EXPECT_TRUE(isnan(asin(v(2.0))));
	EXPECT_TRUE(isnan(acosf(v(-2.f))));
}

TEST(Math, PowersAndLogarithms)
{
	EXPECT_CLOSE(sqrt(v(2.0)), 1.41421356237309504880);
	EXPECT_CLOSE(sqrtf(v(2.f)), 1.41421356237309504880);
	EXPECT_CLOSE(cbrt(v(-27.0)), -3);
	EXPECT_CLOSE(hypot(v(3.0), v(4.0)), 5);
	EXPECT_CLOSE(hypot(v(3e200), v(4e200)), 5e200);
	EXPECT_CLOSE(hypotf(v(3.f), v(4.f)), 5);
	EXPECT_CLOSE(pow(v(2.0), v(0.5)), 1.41421356237309504880);
	EXPECT_CLOSE(pow(v(-2.0), v(3.0)), -8);
	EXPECT_CLOSE(powf(v(2.f), v(10.f)), 1024);
	EXPECT_CLOSE(exp(v(1.0)), 2.71828182845904523536);
	EXPECT_CLOSE(expf(v(1.f)), 2.71828182845904523536);
	EXPECT_CLOSE(expm1f(v(1e-5f)), 1.00000500001666670833e-5);
	EXPECT_CLOSE(log(v(10.0)), 2.30258509299404568402);
	EXPECT_CLOSE(logf(v(10.f)), 2.30258509299404568402);
	EXPECT_CLOSE(log2(v(8.0)), 3);
	EXPECT_CLOSE(log10f(v(1000.f)), 3);
	EXPECT_CLOSE(log1pf(v(1e-5f)), 9.9999500003333308333e-6);
	EXPECT_TRUE(isnan(sqrt(v(-1.0))));
	EXPECT_TRUE(isinf(exp(v(1000.0))));
	EXPECT_TRUE(isinf(log(v(0.0))));
}

TEST(Math, Rounding)
{
	// THEN: halves are rounded away from zero, whatever the mode of the processor is
	const struct {
		double value, down, up, nearest;
	} cases[] {{2.5, 2, 3, 3}, {-2.5, -3, -2, -3}, {0.4, 0, 1, 0}, {-0.6, -1, -0.0, -1}, {1e17, 1e17, 1e17, 1e17}};

	for (const auto &c : cases) {
		EXPECT_DOUBLE_EQ(floor(c.value), c.down);
		EXPECT_DOUBLE_EQ(ceil(c.value), c.up);
		EXPECT_DOUBLE_EQ(round(c.value), c.nearest);
		EXPECT_EQ(llround(c.value), static_cast<long long>(c.nearest));
		EXPECT_DOUBLE_EQ(static_cast<double>(roundl(static_cast<long double>(c.value))), c.nearest);
	}

	EXPECT_FLOAT_EQ(floorf(v(-1.5f)), -2);
	EXPECT_FLOAT_EQ(ceilf(v(1.2f)), 2);
	EXPECT_FLOAT_EQ(roundf(v(2.5f)), 3);
	EXPECT_FLOAT_EQ(truncf(v(-1.9f)), -1);
	EXPECT_EQ(lround(v(-2.5)), -3);
	EXPECT_EQ(lroundf(v(2.5f)), 3);
}

TEST(Math, PartsOfNumbers)
{
	double whole = 0;
	EXPECT_DOUBLE_EQ(modf(v(-3.25), &whole), -0.25);
	EXPECT_DOUBLE_EQ(whole, -3);
	int exponent = 0;
	EXPECT_DOUBLE_EQ(frexp(v(10.0), &exponent), 0.625);
	EXPECT_EQ(exponent, 4);
	EXPECT_FLOAT_EQ(frexpf(v(0.75f), &exponent), 0.75f);
	EXPECT_EQ(exponent, 0);
	EXPECT_DOUBLE_EQ(ldexp(v(0.625), 4), 10);
	EXPECT_DOUBLE_EQ(fmod(v(-7.0), v(3.0)), -1);
	EXPECT_FLOAT_EQ(fmodf(v(7.5f), v(2.f)), 1.5f);
	EXPECT_DOUBLE_EQ(fabs(v(-2.0)), 2);
	EXPECT_FLOAT_EQ(fabsf(v(-2.f)), 2);
	EXPECT_DOUBLE_EQ(copysign(v(3.0), v(-0.0)), -3);
	EXPECT_GT(nextafterf(v(1.f), v(2.f)), 1.f);
	EXPECT_FLOAT_EQ(nextafterf(v(1.f), v(2.f)) - 1.f, FLT_EPSILON);
	EXPECT_DOUBLE_EQ(fmax(v(1.0), v(2.0)), 2);
	EXPECT_DOUBLE_EQ(fmin(v(1.0), v(static_cast<double>(NAN))), 1);
	EXPECT_FLOAT_EQ(fmaxf(v(NAN), v(2.f)), 2);
	EXPECT_FLOAT_EQ(fminf(v(1.f), v(2.f)), 1);
}

TEST(Math, KindsOfNumbers)
{
	const double nothing = v(static_cast<double>(NAN)), large = v(static_cast<double>(INFINITY));
	EXPECT_TRUE(isnan(nothing));
	EXPECT_FALSE(isnan(large));
	EXPECT_TRUE(isinf(large));
	EXPECT_TRUE(isinf(-large));
	EXPECT_FALSE(isinf(nothing));
	EXPECT_TRUE(isfinite(1.0));
	EXPECT_FALSE(isfinite(large));
	EXPECT_FALSE(isfinite(nothing));
	EXPECT_TRUE(signbit(v(-1.0)));
	EXPECT_FALSE(signbit(v(1.0)));
	EXPECT_TRUE(isnan(NAN) && isinf(INFINITY));
	EXPECT_NEAR(M_PI, kPi, 1e-15);
	EXPECT_NEAR(M_PI_2, kPi / 2, 1e-15);
	EXPECT_NEAR(M_E, 2.71828182845904523536, 1e-15);
	EXPECT_NEAR(M_SQRT2, 1.41421356237309504880, 1e-15);
}
