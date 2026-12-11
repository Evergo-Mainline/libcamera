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
 *
 * The search sweeps the whole range in a few rounds of decreasing step size.
 * A plain hill climb is cheaper, but it stops at the first local maximum it
 * runs into and a scene without much detail has plenty of those: measured on
 * the S5KJN1 the climb ended at 768 on an outdoor scene whose real peak was
 * nowhere near it, and the photos came out visibly out of focus.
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
	enum class Phase {
		Settle,
		Measure,
		Done,
	};

	double metric(const IPAContext &context, const SwIspStats *stats) const;
	bool agcSteady(const IPAFrameContext &frameContext);

	void startSearch();
	void startRound();
	void moveTo(int32_t position);
	void evaluate(double value);

	/* Tuning parameters. */
	unsigned int settleFrames_ = 1;
	unsigned int measureFrames_ = 2;
	unsigned int agcSettleFrames_ = 6;
	unsigned int monitorFrames_ = 30;
	unsigned int maxMeasurements_ = 60;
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
	double bestMetric_ = 0.0;

	unsigned int round_ = 0;
	unsigned int measurements_ = 0;
	double roundStartBest_ = 0.0;
	int32_t roundCenter_ = 0;

	static constexpr unsigned int kMaxPlan = 16;
	int32_t plan_[kMaxPlan] = {};
	unsigned int planCount_ = 0;
	unsigned int planIndex_ = 0;

	double monitor_ = 0.0;
	unsigned int monitorCount_ = 0;

	/* Green level when the exposure was locked, to notice a scene change. */
	double lockLevel_ = 0.0;
	bool restartPending_ = false;
};

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
