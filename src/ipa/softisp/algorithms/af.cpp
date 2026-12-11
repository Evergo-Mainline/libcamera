/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast detection autofocus
 */

#include "af.h"

#include <algorithm>
#include <cmath>

#include <libcamera/base/log.h>

#include "control_ids.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspAf)

namespace {

constexpr int32_t kMinPosition = 0;
constexpr int32_t kMaxPosition = 1023;
constexpr int32_t kStartPosition = 512;
constexpr int32_t kCoarseStep = 128;

} /* namespace */

/**
 * \brief Read the tuning parameters
 *
 * Only the presence of the algorithm in the tuning file enables it; there is
 * no way for the IPA to tell whether the sensor has a lens.
 */
int Af::init([[maybe_unused]] IPAContext &context, const ValueNode &tuningData)
{
	if (auto value = tuningData["settleFrames"].get<unsigned int>())
		settleFrames_ = *value;
	if (auto value = tuningData["measureFrames"].get<unsigned int>())
		measureFrames_ = *value;
	if (auto value = tuningData["agcSettleFrames"].get<unsigned int>())
		agcSettleFrames_ = *value;
	if (auto value = tuningData["monitorFrames"].get<unsigned int>())
		monitorFrames_ = *value;
	if (auto value = tuningData["minStep"].get<unsigned int>())
		minStep_ = *value;
	if (auto value = tuningData["maxIterations"].get<unsigned int>())
		maxIterations_ = *value;
	if (auto value = tuningData["refocusThreshold"].get<double>())
		refocusThreshold_ = *value;

	enabled_ = true;

	return 0;
}

int Af::configure([[maybe_unused]] IPAContext &context,
		  [[maybe_unused]] const IPAConfigInfo &configInfo)
{
	position_ = kStartPosition;
	bestPosition_ = kStartPosition;
	direction_ = 1;
	step_ = kCoarseStep;
	bestMetric_ = 0.0;
	previousMetric_ = 0.0;
	iterations_ = 0;

	monitor_ = 0.0;
	monitorCount_ = 0;

	counter_ = 0;
	accumulator_ = 0.0;
	samples_ = 0;
	phase_ = Phase::Settle;

	lastExposure_ = 0;
	lastGain_ = 0.0;
	stableCount_ = 0;
	aeReady_ = false;
	context.activeState.af.lockExposure = false;

	return 0;
}

void Af::prepare([[maybe_unused]] IPAContext &context,
		 [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 DebayerParams *params)
{
	/*
	 * Latch the current position on every frame, not only right after a
	 * move: writing the V4L2 control keeps the VCM driver's runtime PM
	 * active, so the coil stays powered and the lens cannot drift away from
	 * the position the algorithm believes it is at.
	 */
	params->lensPosition = position_;
}

void Af::process(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		 [[maybe_unused]] IPAFrameContext &frameContext,
		 const SwIspStats *stats, ControlList &metadata)
{
	metadata.set(controls::LensPosition, position_);

	const bool usable = stats->valid && stats->focusCount_ > 0;

	/*
	 * The sharpness ratio is only comparable between frames when the image
	 * brightness is steady.  A change of gain changes how much noise the
	 * frame carries, and noise looks exactly like the high frequency detail
	 * the metric is built from.  Right after the stream starts the AGC is
	 * still walking the gain down from its initial value, so measuring then
	 * picks a position that is meaningless once the gain settles.
	 */
	if (!agcSteady(frameContext)) {
		aeReady_ = false;
		context.activeState.af.lockExposure = false;

		if (phase_ != Phase::Done) {
			counter_ = 0;
			accumulator_ = 0.0;
			samples_ = 0;
			phase_ = Phase::Settle;
		}
		return;
	}

	/*
	 * The exposure is steady: hold it there for as long as the search runs,
	 * so that the lens moving is the only thing that changes between the
	 * frames the algorithm compares.
	 */
	aeReady_ = true;
	context.activeState.af.lockExposure = phase_ != Phase::Done;

	switch (phase_) {
	case Phase::Settle:
		if (++counter_ < settleFrames_)
			return;

		counter_ = 0;
		accumulator_ = 0.0;
		samples_ = 0;
		phase_ = Phase::Measure;
		return;

	case Phase::Measure:
		if (!usable)
			return;

		accumulator_ += metric(context, stats);
		samples_++;

		if (samples_ < measureFrames_)
			return;

		evaluate(accumulator_ / samples_);
		return;

	case Phase::Done:
		if (!usable)
			return;

		/*
		 * Keep an eye on the sharpness.  A large, sustained drop means
		 * the scene changed what it is looking at, so look for focus
		 * again from where the lens is.
		 */
		monitor_ = monitor_ * 0.9 + metric(context, stats) * 0.1;

		if (++monitorCount_ < monitorFrames_)
			return;

		monitorCount_ = 0;

		if (bestMetric_ <= 0.0 || monitor_ >= bestMetric_ * refocusThreshold_)
			return;

		LOG(IPASoftIspAf, Info)
			<< "sharpness dropped to " << monitor_
			<< " (best " << bestMetric_ << "), searching again";
		startSearch();
		return;
	}
}

/**
 * \brief Compute the sharpness metric of a frame
 *
 * The accumulated green level carries one black level per pixel, the
 * accumulated detail does not; removing the former makes the ratio
 * independent of exposure time and gain.
 */
double Af::metric(const IPAContext &context, const SwIspStats *stats) const
{
	const double level = context.activeState.blc.level;
	const double denominator = static_cast<double>(stats->focusLevel_)
				 - 2.0 * level * static_cast<double>(stats->focusCount_);

	if (denominator < 1.0)
		return 0.0;

	return static_cast<double>(stats->focusSum_) / denominator;
}

/**
 * \brief Check whether the exposure and gain have been steady for a while
 *
 * The AGC nudges the gain by a fraction of a percent on every frame even when
 * it has converged, so this allows a small tolerance; anything beyond that is
 * still a transient.
 */
bool Af::agcSteady(const IPAFrameContext &frameContext)
{
	const uint32_t exposure = frameContext.sensor.exposure;
	const double gain = frameContext.sensor.gain;

	const bool same = lastExposure_ != 0 && exposure == lastExposure_ &&
			  std::abs(gain - lastGain_) <= lastGain_ * 0.03;

	lastExposure_ = exposure;
	lastGain_ = gain;

	stableCount_ = same ? stableCount_ + 1 : 0;

	return stableCount_ >= agcSettleFrames_;
}

void Af::startSearch()
{
	step_ = kCoarseStep;
	direction_ = 1;
	previousMetric_ = 0.0;
	bestMetric_ = 0.0;
	bestPosition_ = position_;
	iterations_ = 0;

	counter_ = 0;
	accumulator_ = 0.0;
	samples_ = 0;
	phase_ = Phase::Settle;

	LOG(IPASoftIspAf, Info) << "searching from " << position_;
}

void Af::moveTo(int32_t position)
{
	position_ = std::clamp(position, kMinPosition, kMaxPosition);

	counter_ = 0;
	accumulator_ = 0.0;
	samples_ = 0;
	phase_ = Phase::Settle;
}

void Af::evaluate(double value)
{
	iterations_++;

	if (value > bestMetric_) {
		bestMetric_ = value;
		bestPosition_ = position_;
	}

	LOG(IPASoftIspAf, Debug)
		<< "position " << position_ << " metric " << value
		<< " best " << bestMetric_ << " at " << bestPosition_
		<< " step " << step_;

	const bool climbing = value >= previousMetric_;
	const bool exhausted = iterations_ >= maxIterations_;

	if (climbing && !exhausted) {
		previousMetric_ = value;

		int32_t next = position_ + direction_ * step_;
		if (next >= kMinPosition && next <= kMaxPosition) {
			moveTo(next);
			return;
		}

		/* Ran off the end of the range, come back the other way. */
		direction_ = -direction_;
	}

	/*
	 * The metric went down, so the peak is behind us: halve the step and
	 * go back to the best position seen so far.  Repeat until the steps get
	 * small enough to call it converged.
	 */
	if (step_ > static_cast<int32_t>(minStep_) && !exhausted) {
		step_ /= 2;
		direction_ = -direction_;
		previousMetric_ = 0.0;
		moveTo(bestPosition_);
		return;
	}

	step_ = kCoarseStep;
	moveTo(bestPosition_);
	phase_ = Phase::Done;
	monitor_ = bestMetric_;
	monitorCount_ = 0;

	LOG(IPASoftIspAf, Info)
		<< "converged at " << bestPosition_ << ", metric " << bestMetric_;
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
