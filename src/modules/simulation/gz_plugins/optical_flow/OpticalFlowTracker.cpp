/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *	notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *	notice, this list of conditions and the following disclaimer in
 *	the documentation and/or other materials provided with the
 *	distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *	used to endorse or promote products derived from this software
 *	without specific prior written permission.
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

#include "OpticalFlowTracker.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

using namespace custom;

// Part of the previous image that is still visible in the current one
static cv::Rect overlap(const cv::Size &size, const cv::Point2f &translation)
{
	static constexpr int MARGIN = 1; // the gradient is not valid on the border

	const int x0 = std::max(MARGIN, static_cast<int>(std::ceil(MARGIN - translation.x)));
	const int y0 = std::max(MARGIN, static_cast<int>(std::ceil(MARGIN - translation.y)));
	const int x1 = std::min(size.width - MARGIN, static_cast<int>(std::floor(size.width - MARGIN - translation.x)));
	const int y1 = std::min(size.height - MARGIN, static_cast<int>(std::floor(size.height - MARGIN - translation.y)));

	return cv::Rect(x0, y0, std::max(0, x1 - x0), std::max(0, y1 - y0));
}

// Move the current image back onto the previous one
static cv::Mat shiftBack(const cv::Mat &image, const cv::Point2f &translation)
{
	const cv::Matx23f transform(1.f, 0.f, translation.x, 0.f, 1.f, translation.y);
	cv::Mat shifted;
	cv::warpAffine(image, shifted, transform, image.size(), cv::INTER_LINEAR | cv::WARP_INVERSE_MAP,
		       cv::BORDER_REPLICATE);
	return shifted;
}

OpticalFlowTracker::Result OpticalFlowTracker::update(const cv::Mat &image)
{
	std::vector<cv::Mat> current(1);
	image.convertTo(current[0], CV_32F);
	cv::GaussianBlur(current[0], current[0], cv::Size(3, 3), 0);

	while (static_cast<int>(current.size()) < MAX_LEVELS
	       && std::min(current.back().cols, current.back().rows) >= 2 * MIN_LEVEL_SIZE) {
		cv::Mat half;
		cv::pyrDown(current.back(), half);
		current.push_back(half);
	}

	Result result;

	if (!_previous.empty() && _previous[0].size() == current[0].size()) {
		cv::Point2f translation(0.f, 0.f);
		bool aligned = false;

		for (int level = static_cast<int>(current.size()) - 1; level >= 0; level--) {
			// Keep the estimate of the coarser level if this one fails, but require the full resolution
			cv::Point2f refined = translation;
			aligned = align(_previous[level], current[level], refined);

			if (aligned) {
				translation = refined;
			}

			if (level > 0) {
				translation *= 2.f;
			}
		}

		if (aligned) {
			result.translation = translation;
			result.quality = quality(_previous[0], current[0], translation);
		}
	}

	_previous = std::move(current);

	return result;
}

bool OpticalFlowTracker::align(const cv::Mat &previous, const cv::Mat &current, cv::Point2f &translation)
{
	cv::Mat gradient_x;
	cv::Mat gradient_y;
	cv::Sobel(previous, gradient_x, CV_32F, 1, 0, 3, 1. / 8.);
	cv::Sobel(previous, gradient_y, CV_32F, 0, 1, 3, 1. / 8.);

	for (int i = 0; i < MAX_ITERATIONS; i++) {
		const cv::Rect visible = overlap(previous.size(), translation);

		if (visible.width < MIN_LEVEL_SIZE / 2 || visible.height < MIN_LEVEL_SIZE / 2) {
			return false;
		}

		cv::Mat error = shiftBack(current, translation)(visible) - previous(visible);
		error -= cv::mean(error)[0]; // ignore overall brightness changes

		const cv::Mat gx = gradient_x(visible);
		const cv::Mat gy = gradient_y(visible);

		const double xx = gx.dot(gx);
		const double xy = gx.dot(gy);
		const double yy = gy.dot(gy);
		const double xe = gx.dot(error);
		const double ye = gy.dot(error);
		const double determinant = xx * yy - xy * xy;

		// Without texture in both directions the motion is not observable
		if (determinant < 1e-6 * (xx + yy) * (xx + yy) + 1e-9) {
			return false;
		}

		const cv::Point2f step(static_cast<float>((xy * ye - yy * xe) / determinant),
				       static_cast<float>((xy * xe - xx * ye) / determinant));
		translation += step;

		if (std::hypot(step.x, step.y) < 0.01f) {
			break;
		}
	}

	return true;
}

int OpticalFlowTracker::quality(const cv::Mat &previous, const cv::Mat &current, const cv::Point2f &translation)
{
	const cv::Mat shifted = shiftBack(current, translation);
	const cv::Rect visible = overlap(previous.size(), translation);
	const cv::Size block_size(previous.cols / QUALITY_BLOCKS, previous.rows / QUALITY_BLOCKS);
	int matching_blocks = 0;

	for (int row = 0; row < QUALITY_BLOCKS; row++) {
		for (int col = 0; col < QUALITY_BLOCKS; col++) {
			const cv::Point origin(col * block_size.width, row * block_size.height);
			const cv::Rect block = cv::Rect(origin, block_size) & visible;

			if (block.empty() || block.area() < block_size.area() / 2) {
				continue;
			}

			cv::Scalar mean_a, stddev_a, mean_b, stddev_b;
			cv::meanStdDev(previous(block), mean_a, stddev_a);
			cv::meanStdDev(shifted(block), mean_b, stddev_b);

			if (stddev_a[0] < MIN_CONTRAST || stddev_b[0] < MIN_CONTRAST) {
				continue;
			}

			const cv::Mat a = previous(block) - mean_a[0];
			const cv::Mat b = shifted(block) - mean_b[0];
			const double correlation = a.dot(b) / (block.area() * stddev_a[0] * stddev_b[0]);

			if (correlation > MIN_CORRELATION) {
				matching_blocks++;
			}
		}
	}

	return 255 * matching_blocks / (QUALITY_BLOCKS * QUALITY_BLOCKS);
}
