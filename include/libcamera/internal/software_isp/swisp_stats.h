/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2023, Linaro Ltd
 *
 * Statistics data format used by the software ISP and software IPA
 */

#pragma once

#include <array>
#include <stdint.h>

#include "libcamera/internal/vector.h"

namespace libcamera {

/**
 * \brief Statistics for the Software ISP
 *
 * The software ISP computes two types of statistics:
 *
 * - The accumulator counts the number of non-saturated pixels and sums their
 *   R, G and B channels individually. Pixels that have any saturated channel
 *   are skipped as they don't provide accurate colour information due to
 *   clipping.
 *
 * - The histogram groups pixels in bins based on their luminance and counts
 *   the number of pixels in each bin. Saturated pixels are included.
 *
 * The value types are large enough to not overflow. Should they still overflow
 * for some reason, no check is performed and they wrap around.
 */
struct SwIspStats {
	/**
	 * \brief True if the statistics buffer contains valid data, false if
	 *        no statistics were generated for this frame
	 */
	bool valid;
	/**
	 * \brief Sums of colour channels of all the unsaturated pixels
	 */
	RGB<uint64_t> sum_;
	/**
	 * \brief Number of unsaturated pixels accumulated in \a sum_
	 */
	uint64_t numPixels_;
	/**
	 * \brief Number of bins in the yHistogram
	 */
	static constexpr unsigned int kYHistogramSize = 64;
	/**
	 * \brief Type of the histogram.
	 */
	using Histogram = std::array<uint32_t, kYHistogramSize>;
	/**
	 * \brief A histogram of luminance values of all the sampled pixels
	 */
	Histogram yHistogram;
	/**
	 * \brief Focus metric numerator, in raw sensor units
	 *
	 * For every sampled 2x2 block whose two green pixels are unsaturated,
	 * the absolute difference between the block's green sum and the one of
	 * the previous sampled block on the same line.
	 *
	 * The difference is taken four pixels apart, not between neighbouring
	 * pixels.  A one pixel scale term looks tempting, but measured on the
	 * S5KJN1 it does not track focus at all: it is dominated by noise and
	 * aliasing, and it made the autofocus converge on a position where the
	 * photos were visibly out of focus.  At the four pixel scale the metric
	 * peaks exactly where the downscaled preview looks sharpest.
	 */
	uint64_t focusSum_;
	/**
	 * \brief Focus metric denominator: sum of the green pairs that
	 * contributed to \a focusSum_, black level included
	 *
	 * Once the black level (2 * focusCount_ * level) is subtracted,
	 * focusSum_ / focusLevel_ does not depend on exposure time or gain.
	 * Both values are scaled to 8 bits, like \a sum_.
	 */
	uint64_t focusLevel_;
	/**
	 * \brief Number of green pairs accumulated in \a focusLevel_
	 */
	uint64_t focusCount_;
};

} /* namespace libcamera */
