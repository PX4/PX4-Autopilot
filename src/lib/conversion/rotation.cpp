/****************************************************************************
 *
 *   Copyright (C) 2013-2021 PX4 Development Team. All rights reserved.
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
 * @file rotation.cpp
 *
 * Vector rotation library
 */

#include "rotation.h"

__EXPORT matrix::Dcmf
get_rot_matrix(enum Rotation rot)
{
	if (rot >= ROTATION_MAX) {
		return matrix::eye<float, 3>();
	}

	return matrix::Dcmf{matrix::Eulerf{
			math::radians((float)rot_lookup[rot].roll),
			math::radians((float)rot_lookup[rot].pitch),
			math::radians((float)rot_lookup[rot].yaw)}};
}

__EXPORT matrix::Quatf
get_rot_quaternion(enum Rotation rot)
{
	return matrix::Quatf{matrix::Eulerf{
			math::radians((float)rot_lookup[rot].roll),
			math::radians((float)rot_lookup[rot].pitch),
			math::radians((float)rot_lookup[rot].yaw)}};
}

__EXPORT void
rotate_3i(enum Rotation rot, const matrix::Dcmf &rot_matrix, int16_t x[], int16_t y[], int16_t z[], unsigned samples)
{
	unsigned n = 0;

	while (n < samples && rotate_3(rot, x[n], y[n], z[n])) {
		n++;
	}

	if (n == samples) {
		return;
	}

	// otherwise use full rotation matrix, read once for all samples
	const float r00 = rot_matrix(0, 0), r01 = rot_matrix(0, 1), r02 = rot_matrix(0, 2);
	const float r10 = rot_matrix(1, 0), r11 = rot_matrix(1, 1), r12 = rot_matrix(1, 2);
	const float r20 = rot_matrix(2, 0), r21 = rot_matrix(2, 1), r22 = rot_matrix(2, 2);

	for (; n < samples; n++) {
		const float a = x[n];
		const float b = y[n];
		const float c = z[n];
		x[n] = math::constrain(roundf(r00 * a + r01 * b + r02 * c), (float)INT16_MIN, (float)INT16_MAX);
		y[n] = math::constrain(roundf(r10 * a + r11 * b + r12 * c), (float)INT16_MIN, (float)INT16_MAX);
		z[n] = math::constrain(roundf(r20 * a + r21 * b + r22 * c), (float)INT16_MIN, (float)INT16_MAX);
	}
}

__EXPORT void
rotate_3f(enum Rotation rot, float &x, float &y, float &z)
{
	if (!rotate_3(rot, x, y, z)) {
		// otherwise use full rotation matrix for valid rotations
		if (rot < ROTATION_MAX) {
			const matrix::Vector3f r{get_rot_matrix(rot) *matrix::Vector3f{x, y, z}};
			x = r(0);
			y = r(1);
			z = r(2);
		}
	}
}

__EXPORT void
rotate_3f(enum Rotation rot, const matrix::Dcmf &rot_matrix, float &x, float &y, float &z)
{
	if (!rotate_3(rot, x, y, z)) {
		// otherwise use full rotation matrix
		const matrix::Vector3f r{rot_matrix *matrix::Vector3f{x, y, z}};
		x = r(0);
		y = r(1);
		z = r(2);
	}
}
