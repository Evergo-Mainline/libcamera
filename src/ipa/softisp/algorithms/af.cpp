/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Contrast detection autofocus
 */

#include "af.h"

#include <algorithm>
#include <cmath>
#include <iterator>

#include <libcamera/base/log.h>

#include "control_ids.h"

namespace libcamera {

namespace ipa::softisp::algorithms {

LOG_DEFINE_CATEGORY(IPASoftIspAf)

namespace {

constexpr int32_t kMinPosition = 0;
constexpr int32_t kMaxPosition = 1023;
constexpr int32_t kStartPosition = 512;

/*
 * Step of each sweep round.  The first round covers the whole range, the
 * second only the neighbourhood of the best position found so far.  Two
 * rounds are enough: the second one lands within 16 DAC counts of the peak,
 * which is far narrower than the peak itself, while a third round would cost
 * nine more measurements - a third of the search time - to sharpen a position
 * that is already indistinguishable.
 */
constexpr int32_t kRoundSteps[] = { 128, 32 };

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
	if (auto value = tuningData["maxMeasurements"].get<unsigned int>())
		maxMeasurements_ = *value;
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
	bestMetric_ = 0.0;

	round_ = 0;
	measurements_ = 0;

	monitor_ = 0.0;
	monitorCount_ = 0;

	lastExposure_ = 0;
	lastGain_ = 0.0;
	stableCount_ = 0;
	aeReady_ = false;
	lockLevel_ = 0.0;
	restartPending_ = false;
	context.activeState.af.lockExposure = false;

	startRound();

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

	if (restartPending_) {
		restartPending_ = false;
		startSearch();
	}

	switch (phase_) {
	case Phase::Settle:
		if (++counter_ < settleFrames_)
			return;

		counter_ = 0;
		accumulator_ = 0.0;
		samples_ = 0;
		phase_ = Phase::Measure;
		return;

	case Phase::Measure: {
		if (!usable)
			return;

		const double level = static_cast<double>(stats->focusLevel_)
				   / std::max(1.0, static_cast<double>(stats->focusCount_));

		/*
		 * The exposure is frozen for the whole search, which takes a few
		 * seconds.  If the scene brightness changes under it - pointing the
		 * camera at a bright screen, walking into daylight - the frames the
		 * user sees, and any photo taken meanwhile, come out badly exposed
		 * until the search ends.  Give the AGC back the control immediately
		 * when that happens and start over once it has settled.
		 */
		if (lockLevel_ > 0.0 &&
		    (level > lockLevel_ * 2.0 || level < lockLevel_ * 0.5)) {
			LOG(IPASoftIspAf, Info)
				<< "brightness jumped from " << lockLevel_ << " to " << level
				<< ", handing the exposure back to the AGC";
			context.activeState.af.lockExposure = false;
			lockLevel_ = 0.0;
			restartPending_ = true;
			moveTo(bestPosition_);
			phase_ = Phase::Done;
			return;
		}

		if (samples_ == 0)
			lockLevel_ = level;

		accumulator_ += metric(context, stats);
		samples_++;

		if (samples_ < measureFrames_)
			return;

		evaluate(accumulator_ / samples_);
		return;
	}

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
			  std::abs(gain - lastGain_) <= lastGain_ * 0.08;

	lastExposure_ = exposure;
	lastGain_ = gain;

	stableCount_ = same ? stableCount_ + 1 : 0;

	return stableCount_ >= agcSettleFrames_;
}

void Af::startSearch()
{
	bestMetric_ = 0.0;
	bestPosition_ = position_;

	round_ = 0;
	measurements_ = 0;
	lockLevel_ = 0.0;

	LOG(IPASoftIspAf, Info) << "searching from " << position_;

	startRound();
}

/**
 * \brief Build the plan of the current sweep round and move to its first entry
 *
 * The first round covers the whole range so that a peak at either end is
 * found, which a hill climb would miss.  Every later round walks the
 * neighbourhood of the best position so far with a smaller step.
 */
void Af::startRound()
{
	const int32_t step = kRoundSteps[round_];
	int32_t low;
	int32_t high;

	if (round_ == 0) {
		low = kMinPosition;
		high = kMaxPosition;
	} else {
		const int32_t span = kRoundSteps[round_ - 1];
		low = std::max(kMinPosition, bestPosition_ - span);
		high = std::min(kMaxPosition, bestPosition_ + span);
	}

	planCount_ = 0;
	for (int32_t p = low; p <= high && planCount_ < kMaxPlan; p += step)
		plan_[planCount_++] = p;

	/* Make sure the end of the range is visited even when it does not fall
	 * on the grid, which is always the case for 1023. */
	if (planCount_ > 0 && plan_[planCount_ - 1] != high && planCount_ < kMaxPlan)
		plan_[planCount_++] = high;

	planIndex_ = 0;
	roundStartBest_ = bestMetric_;
	roundCenter_ = bestPosition_;
	moveTo(plan_[planIndex_]);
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
	measurements_++;

	if (value > bestMetric_) {
		bestMetric_ = value;
		bestPosition_ = position_;
	}

	LOG(IPASoftIspAf, Debug)
		<< "position " << position_ << " metric " << value
		<< " best " << bestMetric_ << " at " << bestPosition_
		<< " round " << round_ << " step " << kRoundSteps[round_];

	planIndex_++;

	if (planIndex_ < planCount_ && measurements_ < maxMeasurements_) {
		moveTo(plan_[planIndex_]);
		return;
	}

	round_++;

	/*
	 * Stop as soon as a refinement round leaves the peak where the round was
	 * centred: the position is then known to within one step of that round,
	 * which is well inside the width of the peak, and another round would
	 * only spend frames confirming it.  A well behaved scene converges in
	 * two rounds instead of three.  The first round always continues, it is
	 * the coarse one that has no centre to compare against.
	 */
	const bool continueSearch =
		round_ < std::size(kRoundSteps) &&
		measurements_ < maxMeasurements_ &&
		(round_ == 1 || bestPosition_ != roundCenter_);

	if (continueSearch) {
		startRound();
		return;
	}

	moveTo(bestPosition_);
	phase_ = Phase::Done;
	monitor_ = bestMetric_;
	monitorCount_ = 0;

	LOG(IPASoftIspAf, Info)
		<< "converged at " << bestPosition_ << ", metric " << bestMetric_
		<< " after " << measurements_ << " measurements";
}

REGISTER_IPA_ALGORITHM(Af, "Af")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
