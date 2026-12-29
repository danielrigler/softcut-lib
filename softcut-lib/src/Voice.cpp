//
// Created by ezra on 11/3/18.
//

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
    Svf svfIn = svfPre;
    Svf svfOut = svfPost;
    const bool rateMoving = !rateRamp.steady();
    const bool levelMoving = !(preRamp.steady() && recRamp.steady());
    if (!rateMoving) {
        sch.setRate(rateRamp.update());
    }
    if (!levelMoving) {
        sch.setPre(preRamp.update());
        sch.setRec(recRamp.update());
    }
    float x[MaxBlock];
    float y[MaxBlock];
    for (int i = 0; i < numFrames; ++i) {
        x[i] = svfIn.getNextSample(in[i]) + in[i] * svfPreDryLevel;
    }
    int i = 0;
    while (i < numFrames) {
        const int n = Read || Write ? (rateMoving || levelMoving ? 0 : sch.steadyFrames(numFrames - i)) : 0;
        if (n > 0) {
            sch.processSteady<Read, Write>(x + i, y + i, n);
            i += n;
            continue;
        }
        if (rateMoving) {
            sch.setRate(rateRamp.update());
        }
        if (levelMoving) {
            sch.setPre(preRamp.update());
            sch.setRec(recRamp.update());
        }
        y[i] = Read || Write ? sch.processSample<Read, Write>(x[i]) : 0.f;
        ++i;
    }
    for (int i = 0; i < numFrames; ++i) {
        out[i] = svfOut.getNextSample(y[i]) + y[i] * svfPostDryLevel;
    }
    svfPre = svfIn;
    svfPost = svfOut;
}

void Voice::processBlockMono(const float *in, float *out, int numFrames) {
    while (numFrames > MaxBlock) {
        processBlockMono(in, out, MaxBlock);
        in += MaxBlock;
        out += MaxBlock;
        numFrames -= MaxBlock;
    }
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
