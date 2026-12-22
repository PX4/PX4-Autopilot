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

#pragma once

#include <opencv2/core.hpp>

#include <vector>

namespace custom
{

/**
 * Estimates the image translation between consecutive camera frames.
 *
 * The whole image is aligned coarse-to-fine by minimizing the brightness difference (Lucas-Kanade
 * with a single translation). This only needs the OpenCV core and imgproc modules. All state is
 * kept in the instance, so several sensors can run in one process.
 */
class OpticalFlowTracker
{
public:
	struct Result {
		cv::Point2f translation{0.f, 0.f}; ///< Motion of the image content [px]
		int quality{0};                    ///< 0: bad, 255: maximum quality
	};

	/**
	 * @param image 8 bit grayscale image
	 * @return motion since the previous image, quality 0 for the first image
	 */
	Result update(const cv::Mat &image);

	void reset() { _previous.clear(); }

private:
	static constexpr int MAX_LEVELS = 4;          ///< Image pyramid levels, including full resolution
	static constexpr int MIN_LEVEL_SIZE = 12;     ///< Smallest image side in the pyramid [px]
	static constexpr int MAX_ITERATIONS = 10;     ///< Iterations per pyramid level
	static constexpr int QUALITY_BLOCKS = 5;      ///< The quality is checked on a grid of blocks per axis
	static constexpr double MIN_CONTRAST = 1.0;   ///< Minimum brightness standard deviation in a block
	static constexpr double MIN_CORRELATION = 0.8; ///< Minimum correlation for a block to match

	static bool align(const cv::Mat &previous, const cv::Mat &current, cv::Point2f &translation);
	static int quality(const cv::Mat &previous, const cv::Mat &current, const cv::Point2f &translation);

	std::vector<cv::Mat> _previous; ///< Image pyramid of the previous frame, full resolution first
};

} // end namespace custom
