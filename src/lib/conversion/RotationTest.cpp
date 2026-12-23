/****************************************************************************
 *
 *  Copyright (C) 2020 PX4 Development Team. All rights reserved.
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

/**
 * @file RotationTest.cpp
 * Tests for rotations.
 */

#include <gtest/gtest.h>

#include "rotation.h"


TEST(Rotations, matrix_vs_3f)
{
	//iterate through all defined rotations
	for (size_t i = 0; i < (size_t)Rotation::ROTATION_MAX; i++) {

		// GIVEN: an initial vector and a rotation
		const matrix::Vector3f original = {1.f, 2.f, 3.f};
		const enum Rotation	rotation = static_cast<Rotation>(i);

		// WHEN: we transform the vector using the rotate_3f function and the rotation matrix
		matrix::Vector3f transformed_3f = original;
		rotate_3f(rotation, transformed_3f(0), transformed_3f(1), transformed_3f(2));

		matrix::Dcmf matrix = get_rot_matrix(rotation);
		matrix::Vector3f transformed_mat = matrix * original;

		// THEN: the results should be the same
		EXPECT_NEAR(transformed_mat(0), transformed_3f(0), 10e-6);
		EXPECT_NEAR(transformed_mat(1), transformed_3f(1), 10e-6);
		EXPECT_NEAR(transformed_mat(2), transformed_3f(2), 10e-6);
	}
}

TEST(Rotations, precomputed_matrix)
{
	for (size_t i = 0; i < (size_t)Rotation::ROTATION_MAX; i++) {

		// GIVEN: a rotation, its matrix and a raw sample
		const enum Rotation rotation = static_cast<Rotation>(i);
		const matrix::Dcmf matrix = get_rot_matrix(rotation);
		const matrix::Vector3f original{1000.f, -2000.f, 3000.f};

		// WHEN: we rotate it as floats and as integers with the precomputed matrix
		matrix::Vector3f expected = original;
		rotate_3f(rotation, expected(0), expected(1), expected(2));

		matrix::Vector3f transformed_3f = original;
		rotate_3f(rotation, matrix, transformed_3f(0), transformed_3f(1), transformed_3f(2));

		int16_t x = 1000;
		int16_t y = -2000;
		int16_t z = 3000;
		rotate_3i(rotation, matrix, &x, &y, &z, 1);

		// THEN: the floats are identical and the integers are the rounded floats
		for (int axis = 0; axis < 3; axis++) {
			EXPECT_FLOAT_EQ(transformed_3f(axis), expected(axis)) << "Rotation " << i;
		}

		EXPECT_EQ(x, (int16_t)roundf(expected(0))) << "Rotation " << i;
		EXPECT_EQ(y, (int16_t)roundf(expected(1))) << "Rotation " << i;
		EXPECT_EQ(z, (int16_t)roundf(expected(2))) << "Rotation " << i;
	}
}

TEST(Rotations, rotate_3i_multiple_samples)
{
	static constexpr int SIZE = 6;
	static constexpr int16_t X[SIZE] {1000, -1, INT16_MAX, INT16_MIN, 0, 77};
	static constexpr int16_t Y[SIZE] {-2000, 0, INT16_MAX, INT16_MIN, 5, 77};
	static constexpr int16_t Z[SIZE] {3000, 1, INT16_MIN, INT16_MAX, -9, 77};

	for (size_t i = 0; i < (size_t)Rotation::ROTATION_MAX; i++) {
		const enum Rotation rotation = static_cast<Rotation>(i);
		const matrix::Dcmf matrix = get_rot_matrix(rotation);

		for (int samples = 0; samples < SIZE; samples++) {
			// GIVEN: several samples, one array per axis
			int16_t x[SIZE];
			int16_t y[SIZE];
			int16_t z[SIZE];
			memcpy(x, X, sizeof(x));
			memcpy(y, Y, sizeof(y));
			memcpy(z, Z, sizeof(z));

			// WHEN: we rotate them together, except for the ones at the end
			rotate_3i(rotation, matrix, x, y, z, samples);

			for (int n = 0; n < SIZE; n++) {
				int16_t expected_x = X[n];
				int16_t expected_y = Y[n];
				int16_t expected_z = Z[n];

				if (n < samples) {
					rotate_3i(rotation, matrix, &expected_x, &expected_y, &expected_z, 1);
				}

				// THEN: each one is rotated as if it was alone, and the ones at the end are unchanged
				EXPECT_EQ(x[n], expected_x) << "Rotation " << i << " sample " << n << " of " << samples;
				EXPECT_EQ(y[n], expected_y) << "Rotation " << i << " sample " << n << " of " << samples;
				EXPECT_EQ(z[n], expected_z) << "Rotation " << i << " sample " << n << " of " << samples;
			}
		}
	}
}

TEST(Rotations, rotate_3i_saturates)
{
	// GIVEN: a full scale sample that a 45 degree rotation moves onto one axis
	int16_t x = INT16_MAX;
	int16_t y = INT16_MAX;
	int16_t z = INT16_MIN;

	// WHEN: we rotate it
	rotate_3i(ROTATION_YAW_45, get_rot_matrix(ROTATION_YAW_45), &x, &y, &z, 1);

	// THEN: the axis that exceeds the range is limited instead of wrapping around
	EXPECT_NEAR(x, 0, 1);
	EXPECT_EQ(y, INT16_MAX);
	EXPECT_EQ(z, INT16_MIN);
}

TEST(Rotations, rotation_outside_lookup_table)
{
	// GIVEN: rotations without an entry in the lookup table
	for (const enum Rotation rotation : {ROTATION_MAX, ROTATION_CUSTOM}) {
		int16_t x = 1;
		int16_t y = -2;
		int16_t z = 3;

		// WHEN: we rotate a sample
		rotate_3i(rotation, get_rot_matrix(rotation), &x, &y, &z, 1);

		// THEN: it is unchanged
		EXPECT_EQ(x, 1);
		EXPECT_EQ(y, -2);
		EXPECT_EQ(z, 3);
	}
}

TEST(Rotations, duplicates)
{
	// find all identical rotations to skip (needs to be kept in sync with mag calibration auto rotation)
	for (size_t i = 0; i < (size_t)Rotation::ROTATION_MAX; i++) {

		// GIVEN: an initial vector and a rotation
		const matrix::Vector3f original = {1.f, 2.f, 3.f};
		const enum Rotation rotation_1 = static_cast<Rotation>(i);

		// WHEN: we transform the vector using the rotate_3f function and the rotation matrix
		matrix::Vector3f transformed_1 = original;
		rotate_3f(rotation_1, transformed_1(0), transformed_1(1), transformed_1(2));

		for (size_t j = 0; j < (size_t)Rotation::ROTATION_MAX; j++) {

			const enum Rotation rotation_2 = static_cast<Rotation>(j);

			matrix::Vector3f transformed_2 = original;
			rotate_3f(rotation_2, transformed_2(0), transformed_2(1), transformed_2(2));

			if (i != j) {
				// ROTATION_PITCH_180_YAW_90 (26) = ROTATION_ROLL_180_YAW_270 (14)
				if (i == ROTATION_ROLL_180_YAW_270 && j == ROTATION_PITCH_180_YAW_90) { continue; }

				if (j == ROTATION_ROLL_180_YAW_270 && i == ROTATION_PITCH_180_YAW_90) { continue; }


				// ROTATION_ROLL_180_YAW_90 (10) = ROTATION_PITCH_180_YAW_270 (27)
				if (i == ROTATION_ROLL_180_YAW_90 && j == ROTATION_PITCH_180_YAW_270) { continue; }

				if (j == ROTATION_ROLL_180_YAW_90 && i == ROTATION_PITCH_180_YAW_270) { continue; }


				// otherwise all rotations should be different
				ASSERT_GT((transformed_1 - transformed_2).norm(), 0) << "Rotation " << i << " and " << j << " equal";
			}
		}
	}
}
