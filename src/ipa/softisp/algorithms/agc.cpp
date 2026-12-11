/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * Copyright (C) 2024, Red Hat Inc.
 *
 * Exposure and gain
 */

#include "agc.h"

#include <algorithm>

#include <libcamera/base/log.h>

#include <libipa/histogram.h>
namespace libcamera {

LOG_DEFINE_CATEGORY(IPASoftIspExposure)

namespace ipa::softisp::algorithms {

namespace {

/*
 * Upper bound for the digital gain.  The soft ISP applies it through the
 * debayer gains, where it amplifies sensor noise as much as signal, so cap it
 * at a level that still brightens a dark frame without turning it to mush.
 */
constexpr double kMaxDigitalGain = 2.0;

/*
 * Above this many output pixels the stream is a still capture rather than a
 * preview: the largest preview size is 2112x2816, so 7 Mpixels leaves a clear
 * gap and still catches 2688x3584 and anything bigger.
 */
constexpr unsigned int kStillSizeThreshold = 7000000;

/*
 * How much longer the exposure may get for a still.  At 2688x3584 the ISP
 * already takes about 200 ms per frame, so a cap of four times the preview
 * 33 ms fits inside the frame time without costing any frame rate.
 */
constexpr double kStillExposureFactor = 4.0;

class AgcTraits : public AgcMeanLuminance::Traits
{
public:
	AgcTraits(const Histogram &yHist)
		: yHist_(yHist)
	{
	}

	double estimateLuminance(double gain) const override
	{
		/*
		 * \todo Improve by asking the weight of saturating and
		 * non-saturating bins directly from the histogram.
		 */
		double sum = 0;

		for (size_t i = 0; i < yHist_.bins(); i++)
			sum += std::min<double>(yHist_.bins(), i * gain) * yHist_[i];

		return sum / yHist_.total() / yHist_.bins();
	}

private:
	const Histogram &yHist_;
};

} /* namespace */

int Agc::init(IPAContext &context, const ValueNode &tuningData)
{        maxFrameDurationMs_ = tuningData["maxFrameDuration"].get<double>();
	return agc_.init(tuningData, context.camHelper.get(), {
		.sensorInfo = context.sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
	});
}

int Agc::configure(IPAContext &context, [[maybe_unused]] const IPAConfigInfo &configInfo)
{
        IPACameraSensorInfo sensorInfo = context.sensorInfo;

	/*
	 * The sensor mode sets the shortest frame it can deliver, and stretching
	 * the frame length past that only costs frame rate.  The tuning value is
	 * written for the slowest mode, so clamp it to the period of the mode that
	 * is actually running: the 1080p mode is meant to deliver 60 fps, but a
	 * 33.3 ms cap held it back to about 31.
	 */
	std::optional<double> maxFrameDurationMs = maxFrameDurationMs_;
	if (maxFrameDurationMs) {
		const double modeFrameDurationMs =
			1000.0 * sensorInfo.minFrameLength * sensorInfo.minLineLength /
			sensorInfo.pixelRate;

		maxFrameDurationMs = std::min(*maxFrameDurationMs, modeFrameDurationMs);
	}

	/*
	 * A large output is a still capture.  Nothing needs it to run fast, and a
	 * longer exposure is the cheapest way to a cleaner picture in low light,
	 * so allow up to four times the preview cap once the stream is bigger than
	 * the largest preview size.  The frame time at that size is already long
	 * enough to hold the extra exposure, so nothing gets slower.
	 */
	if (maxFrameDurationMs &&
	    configInfo.outputWidth * configInfo.outputHeight > kStillSizeThreshold)
		maxFrameDurationMs = *maxFrameDurationMs * kStillExposureFactor;

	LOG(IPASoftIspExposure, Info)
		<< "Output size " << configInfo.outputWidth << "x"
		<< configInfo.outputHeight << " -> cap "
		<< (maxFrameDurationMs ? *maxFrameDurationMs : 0.0) << " ms";

	if (maxFrameDurationMs) {
		const double lineDuration =
			static_cast<double>(sensorInfo.minLineLength) / sensorInfo.pixelRate;
		const uint32_t maxFrameLength =
			*maxFrameDurationMs / 1000.0 / lineDuration;

                /*
                 * The frame length can never be shorter than the minimum the
                 * sensor supports, otherwise minFrameDuration ends up larger
                 * than maxFrameDuration and std::clamp() asserts in the AGC.
                 */
                if (sensorInfo.maxFrameLength > sensorInfo.minFrameLength) {
                        sensorInfo.maxFrameLength = std::clamp(maxFrameLength,
                                                               sensorInfo.minFrameLength,
                                                               sensorInfo.maxFrameLength);
                }

                maxFrameLength_ = sensorInfo.maxFrameLength;

                LOG(IPASoftIspExposure, Info)
                        << "Capping the frame length to " << sensorInfo.maxFrameLength
			<< " lines (" << *maxFrameDurationMs << " ms)";
        }

        return agc_.configure(context.configuration.agc, context.activeState.agc, {
                .sensorInfo = sensorInfo,
		.sensorControls = context.sensorControls,
		.ctrlMap = context.ctrlMap,
	});
}

void Agc::queueRequest(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		       IPAFrameContext &frameContext, const ControlList &controls)
{
	agc_.queueRequest(context.configuration.agc, context.activeState.agc, frameContext.agc, controls);
}

void Agc::prepare(IPAContext &context, [[maybe_unused]] const uint32_t frame,
		  IPAFrameContext &frameContext, DebayerParams *params)
{
	agc_.prepare(context.activeState.agc, frameContext.agc);

	/*
	 * Nothing else in the soft ISP consumes the digital gain that the AGC
	 * computes, so fold it into the per-channel debayer gains here.  Without
	 * this the AGC believes it reached its luminance target through the
	 * digital gain while the frames stay as dark as the analogue stage
	 * allows, which is exactly the "dark but converged" look in low light.
	 */
	const double digitalGain =
		std::clamp(context.activeState.agc.automatic.digitalGain,
			   1.0, kMaxDigitalGain);
	if (digitalGain != 1.0) {
		params->gains.x() *= digitalGain;
		params->gains.y() *= digitalGain;
		params->gains.z() *= digitalGain;
	}
}

void Agc::process(IPAContext &context,
		  const uint32_t frame,
		  IPAFrameContext &frameContext,
		  const SwIspStats *stats,
		  ControlList &metadata)
{
	/*
	 * While the autofocus is hunting the AGC has to hold still.  Moving the
	 * lens changes the frame statistics, the AGC chases them, and the gain
	 * change moves the noise floor the sharpness metric is built on, so the
	 * search would be comparing frames that are not comparable.
	 */
	if (context.activeState.af.lockExposure)
		return;

	if (stats->valid) {
		/* \todo The histogram should come already adjusted. */
		auto histogram = stats->yHistogram;

		const unsigned int blackLevelHistIdx =
			context.activeState.blc.level * histogram.size() / 256;
		for (unsigned int i = 0; i < blackLevelHistIdx; i++)
			histogram[blackLevelHistIdx] += histogram[i];

		Histogram yHist({ histogram.begin() + blackLevelHistIdx, histogram.end() });

		const double previousGain = context.activeState.agc.automatic.gain;

                LOG(IPASoftIspExposure, Debug)
                        << "blc " << context.activeState.blc.level
                        << " blIdx " << blackLevelHistIdx
                        << " total " << yHist.total()
                        << " yValue " << AgcTraits(yHist).estimateLuminance(1.0)
                        << " exp " << frameContext.sensor.exposure
                        << " gain " << frameContext.sensor.gain;

		agc_.process(context.configuration.agc, context.activeState.agc, frameContext.agc, {{
			.traits = AgcTraits(yHist),
			.yHist = yHist,
			.exposure = frameContext.sensor.exposure,
			.gain = frameContext.sensor.gain,
		}}, metadata);

		/*
		 * The AGC filters the exposure time but not the analogue gain.  Once
		 * the exposure is pinned to the frame length cap the gain becomes the
		 * only knob left, and the AGC then jumps between very different gains
		 * from one frame to the next, which shows up as a flickering preview.
		 * Rate limit the gain from the very first frames onwards, otherwise
		 * the startup convergence overshoots and the first moments of the
		 * stream visibly flash.  Use a stronger coefficient early on so the
		 * stream still settles in a fraction of a second.
		 */
		const double gainCoeff = frame > 15 ? 0.35 : 0.5;
		if (frame > 1)
			context.activeState.agc.automatic.gain =
				previousGain + gainCoeff * (context.activeState.agc.automatic.gain - previousGain);

                /*
                 * Enforce the frame length cap on the AGC output as well.
                 * Passing the limit through sensorInfo is not enough, the AGC
                 * still happily returns a longer exposure and the sensor then
                 * runs well below the requested frame rate.
                 */
                if (maxFrameLength_)
                        context.activeState.agc.automatic.exposure =
                                std::min(context.activeState.agc.automatic.exposure,
                                         *maxFrameLength_);

                LOG(IPASoftIspExposure, Debug)
                        << "clamp max " << (maxFrameLength_ ? *maxFrameLength_ : 0)
                        << " auto exp " << context.activeState.agc.automatic.exposure
                        << " auto gain " << context.activeState.agc.automatic.gain
                        << " fc exp " << frameContext.agc.exposure
                        << " fc vblank " << frameContext.agc.vblank;
	} else {
		agc_.process(context.configuration.agc, context.activeState.agc, frameContext.agc, {}, metadata);
	}
}

REGISTER_IPA_ALGORITHM(Agc, "Agc")

} /* namespace ipa::softisp::algorithms */

} /* namespace libcamera */
