/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast detection autofocus
 */

#pragma once

#include <stdint.h>

#include <libcamera/ipa/core_ipa_interface.h>

#include "algorithm.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

/**
 * \class Af
 * \brief Contrast detection autofocus for a VCM lens
 *
 * The lens is moved by the pipeline handler, which owns the CameraLens; this
 * algorithm only decides where it should go.  The decision is parked in
 * DebayerParams::lensPosition and the pipeline applies it on the next frame.
 *
 * The sharpness metric comes from SwIspStats::focusSum_ and
 * SwIspStats::focusLevel_, both accumulated by SwStatsCpu on the green pixels
 * of the Bayer frame.  Their ratio, once the black level is removed, is
 * independent of exposure time and gain, so the AGC adjusting the image while
 * the lens moves does not look like a change of focus.
 */
class Af : public Algorithm
{
public:
	Af() = default;

	int init(IPAContext &context, const ValueNode &tuningData) override;
	int configure(IPAContext &context, const IPAConfigInfo &configInfo) override;

	void prepare(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext, DebayerParams *params) override;

	void process(IPAContext &context, const uint32_t frame,
		     IPAFrameContext &frameContext,
		     const SwIspStats *stats,
		     ControlList &metadata) override;

private:
	double metric(const IPAContext &context, const SwIspStats *stats) const;
	bool agcSteady(const IPAFrameContext &frameContext);

	void startSearch();
	void moveTo(int32_t position);
	void evaluate(double value);

	enum class Phase {
		Settle,
		Measure,
		Done,
	};

	/* Tuning parameters. */
	unsigned int settleFrames_ = 2;
	unsigned int measureFrames_ = 3;
	unsigned int agcSettleFrames_ = 6;
	unsigned int monitorFrames_ = 30;
	unsigned int minStep_ = 16;
	unsigned int maxIterations_ = 40;
	double refocusThreshold_ = 0.75;
	bool enabled_ = false;

	/* Exposure stability tracking. */
	uint32_t lastExposure_ = 0;
	double lastGain_ = 0.0;
	unsigned int stableCount_ = 0;
	bool aeReady_ = false;

	/* Search state. */
	Phase phase_ = Phase::Settle;
	unsigned int counter_ = 0;
	double accumulator_ = 0.0;
	unsigned int samples_ = 0;

	int32_t position_ = 512;
	int32_t bestPosition_ = 512;
	int32_t direction_ = 1;
	int32_t step_ = 128;
	double bestMetric_ = 0.0;
	double previousMetric_ = 0.0;
	unsigned int iterations_ = 0;

	double monitor_ = 0.0;
	unsigned int monitorCount_ = 0;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
