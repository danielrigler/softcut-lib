//
// Created by ezra on 11/3/18.
//

#include <algorithm>
#include <cmath>

#include "softcut/Voice.h"
#include "softcut/Resampler.h"

using namespace softcut;

Voice::Voice() :
rateRamp(48000, 0.1),
preRamp(48000, 0.1),
recRamp(48000, 0.1)
{
    svfPreFcBase = 16000;
    reset();
}

void Voice::reset() {
    fadeCurves.init();

    svfPre.reset();
    svfPre.setLpMix(1.0);
    svfPre.setHpMix(0.0);
    svfPre.setBpMix(0.0);
    svfPre.setBrMix(0.0);
    svfPre.setRq(4.0);
    svfPre.setFc(svfPreFcBase);
    svfPreFcMod = 1.0;
    svfPreDryLevel = 0.0;

    svfPost.reset();
    svfPost.setLpMix(0.0);
    svfPost.setHpMix(0.0);
    svfPost.setBpMix(0.0);
    svfPost.setBrMix(0.0);
    svfPost.setRq(4.0);
    svfPost.setFc(12000);
    svfPostDryLevel = 1.0;

    rateRamp.reset(1.0);
    recRamp.reset(0.0);
    preRamp.reset(0.0);

    setFadeTime(0.01);
    setRecPreSlewTime(0.001);
    setRateSlewTime(0.001);

    sch.setRecOffsetSamples(-8);

    recFlag = false;
    playFlag = false;

    sch.init(&fadeCurves);
}

template<bool Read, bool Write>
void Voice::processFrames(const float *in, float *out, int numFrames) {
    static const float zeros[MaxBlock] = {};
    float x[MaxBlock + 3];
    float y[MaxBlock + 4];
    float rate[MaxBlock];
    float pre[MaxBlock];
    float rec[MaxBlock];
    Motion m;

    if (rateRamp.steady()) {
        const float r = rateRamp.update();
        sch.setRate(r);
        m.fastest = std::fabs(r);
        m.dir = r > 0.f ? 1 : -1;
    } else {
        rateRamp.fill(rate, numFrames);
        const float lo = *std::min_element(rate, rate + numFrames);
        const float hi = *std::max_element(rate, rate + numFrames);
        m.rate = rate;
        m.fastest = std::max(-lo, hi);
        m.dir = lo > 0.f ? 1 : hi < 0.f ? -1 : 0;
    }
    if (preRamp.steady() && recRamp.steady()) {
        sch.setPre(preRamp.update());
        sch.setRec(recRamp.update());
    } else {
        preRamp.fill(pre, numFrames);
        recRamp.fill(rec, numFrames);
        m.pre = pre;
        m.rec = rec;
    }

    if (in || !svfPre.quiet()) {
        svfPre.process(in ? in : zeros, x + 3, numFrames, svfPreDryLevel);
    } else if (Write) {
        std::fill(x + 3, x + 3 + numFrames, 0.f);
    }

    const auto apply = [&](int i) {
        if (m.rate) {
            sch.setRate(rate[i]);
        }
        if (m.pre) {
            sch.setPre(pre[i]);
            sch.setRec(rec[i]);
        }
    };
    if (Read || Write) {
        int i = 0;
        while (i < numFrames) {
            const int n = sch.processBlock<Read, Write>(m.from(i), x + i, y + i, numFrames - i);
            i += n;
            for (const int end = n ? i : std::min(numFrames, i + 8); i < end; ++i) {
                apply(i);
                y[i] = sch.processSample<Read, Write>(x[i + 3]);
            }
        }
    }
    apply(numFrames - 1);

    if (Read) {
        svfPost.process(y, out, numFrames, svfPostDryLevel);
    } else if (!svfPost.quiet()) {
        svfPost.process(zeros, y, numFrames, svfPostDryLevel);
    }
}

bool Voice::processBlockMono(const float *in, float *out, int numFrames) {
    while (numFrames > MaxBlock) {
        processBlockMono(in, out, MaxBlock);
        in = in ? in + MaxBlock : nullptr;
        out += MaxBlock;
        numFrames -= MaxBlock;
    }
    const bool playing = playFlag;
    if (playFlag) {
        if (recFlag) {
            processFrames<true, true>(in, out, numFrames);
        } else {
            processFrames<true, false>(in, out, numFrames);
        }
    } else if (recFlag) {
        processFrames<false, true>(in, out, numFrames);
    } else {
        processFrames<false, false>(in, out, numFrames);
    }

    updateQuantPhase();
    rawPhase.store(sch.getActivePhase(), std::memory_order_relaxed);

    if(recFlag) {
        if (sch.getRecOnceDone()) {
            // record once is finished, turn off recording flag
            // and reset the recording subheads
	    recFlag = false;
            sch.setRecOnceFlag(false);
        }
    }
    return playing;
}

void Voice::setSampleRate(float hz) {
    sampleRate = hz;
    rateRamp.setSampleRate(hz);
    preRamp.setSampleRate(hz);
    recRamp.setSampleRate(hz);
    sch.setSampleRate(hz);
    svfPre.setSampleRate(hz);
    svfPost.setSampleRate(hz);
}

void Voice::setRate(float rate) {    
    rateRamp.setTarget(rate);
    updatePreSvfFc();
}

void Voice::setLoopStart(float sec) {
    sch.setLoopStartSeconds(sec);
}

void Voice::setLoopEnd(float sec) {
    sch.setLoopEndSeconds(sec);
}

void Voice::setFadeTime(float sec) {
    sch.setFadeTime(sec);
}

void Voice::cutToPos(float sec) {
    sch.cutToPos(sec);
}

void Voice::setRecLevel(float amp) {
    recRamp.setTarget(amp);
}

void Voice::setPreLevel(float amp) {
    preRamp.setTarget(amp);
}

void Voice::setRecFlag(bool val) {
    if (recFlag) {
	if (!(val || playFlag)) {
	    sch.stop();
	}
    } else {
	if (val && !playFlag) {
	    sch.run();
	}
    }
    recFlag = val;
    if (!val) {
	// turn off rec once if active
        if (sch.getRecOnceActive()) {
            sch.setRecOnceFlag(false);
	}
    }
}

void Voice::setPlayFlag(bool val) {
    if (playFlag) {
	if (!(val || recFlag)) {
	    sch.stop();
	}
    } else {
	if (val && !recFlag) {
	    sch.run();
	}
    }
    playFlag = val;
}

void Voice::setLoopFlag(bool val) {
    sch.setLoopFlag(val);
}

// input filter
void Voice::setPreFilterFc(float x) {
    svfPreFcBase = x;
    updatePreSvfFc();
}

void Voice::setPreFilterRq(float x) {
    svfPre.setRq(x);
}

void Voice::setPreFilterLp(float x) {
    svfPre.setLpMix(x);
}

void Voice::setPreFilterHp(float x) {
    svfPre.setHpMix(x);
}

void Voice::setPreFilterBp(float x) {
    svfPre.setBpMix(x);
}

void Voice::setPreFilterBr(float x) {
    svfPre.setBrMix(x);
}

void Voice::setPreFilterDry(float x) {
    svfPreDryLevel = x;
}

void Voice::setPreFilterFcMod(float x) {
    svfPreFcMod = x;
}

void Voice::updatePreSvfFc() {
    float fcMod = std::min(svfPreFcBase, svfPreFcBase * std::fabs(static_cast<float>(sch.getRate())));
    fcMod = svfPreFcBase + svfPreFcMod * (fcMod - svfPreFcBase);
    svfPre.setFc(fcMod);
}

// output filter
void Voice::setPostFilterFc(float x) {
    svfPost.setFc(x);
}

void Voice::setPostFilterRq(float x) {
    svfPost.setRq(x);
}

void Voice::setPostFilterLp(float x) {
    svfPost.setLpMix(x);
}

void Voice::setPostFilterHp(float x) {
    svfPost.setHpMix(x);
}

void Voice::setPostFilterBp(float x) {
    svfPost.setBpMix(x);
}

void Voice::setPostFilterBr(float x) {
    svfPost.setBrMix(x);
}

void Voice::setPostFilterDry(float x) {
    svfPostDryLevel = x;
}

void Voice::setRecOnceFlag(bool val) {
    sch.setRecOnceFlag(val);
    if (val) {
        setRecFlag(true);
    }
}

void Voice::setBuffer(float *b, unsigned int nf, uint8_t *dirty) {
    buf = b;
    bufFrames = nf;
    sch.setBuffer(buf, bufFrames, dirty);
}

void Voice::setRecOffset(float d) {
    sch.setRecOffsetSamples(static_cast<int>(d * sampleRate));
}

void Voice::setRecPreSlewTime(float d) {
    recRamp.setTime(d);
    preRamp.setTime(d);
}

void Voice::setRateSlewTime(float d) {
    rateRamp.setTime(d);
}

void Voice::setPhaseQuant(float x) {
    phaseQuant = x;
}

void Voice::setPhaseOffset(float x) {
    phaseOffset = x * sampleRate;
}

phase_t Voice::getQuantPhase() {
    return quantPhase.load(std::memory_order_relaxed);
}

void Voice::updateQuantPhase() {
    if (phaseQuant == 0) {
        quantPhase.store(sch.getActivePhase() / sampleRate, std::memory_order_relaxed);
    } else {
	const phase_t tmp = (sch.getActivePhase() + phaseOffset) / (sampleRate *phaseQuant);
        quantPhase.store(std::floor(tmp) * phaseQuant, std::memory_order_relaxed);
    }
}

bool Voice::getPlayFlag() {
    return playFlag;
}

bool Voice::getRecFlag() {
    return recFlag;
}

float Voice::getActivePosition() {
    return static_cast<float>(sch.getActivePhase() / sampleRate);
}

float Voice::getSavedPosition() {
    return static_cast<float>(rawPhase.load(std::memory_order_relaxed) / sampleRate);
}

void Voice::stop() {
    sch.stop();
}
