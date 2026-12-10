/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Red Hat Inc.
 *
 * Exposure and gain
 */

#pragma once

#include <optional>

#include <libcamera/ipa/core_ipa_interface.h>
#include <libipa/agc.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

class Agc : public Algorithm
{
public:
	int init(IPAContext &context, const ValueNode &tuningData) override;

	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;

	void queueRequest(IPAContext &context, const uint32_t frame,
			  IPAFrameContext &frameContext, const ControlList &controls) override;

	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, DebayerParams *params) override;

	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	AgcAlgorithm agc_;

        /*
         * Upper bound for the frame duration, in milliseconds. When set the
         * AGC is not allowed to trade frame rate for exposure time, which
         * keeps the capture rate stable in low light at the cost of noise.
         */
        std::optional<double> maxFrameDurationMs_;

        /* Derived from maxFrameDurationMs_, in sensor lines. */
        std::optional<uint32_t> maxFrameLength_;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
