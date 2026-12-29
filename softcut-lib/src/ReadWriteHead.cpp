//
// Created by ezra on 12/6/17.
//

#include <cassert>
#include <cmath>
#include <limits>

#include "softcut/Interpolate.h"
#include "softcut/Resampler.h"

#include "softcut/ReadWriteHead.h"

using namespace softcut;
using namespace std;

void ReadWriteHead::init(FadeCurves *fc) {
    start = 0.f;
    end = 0.f;
    active = 0;
    rate = 1.f;
    setFadeTime(0.1f);
    queuedCrossfade = 0;
    queuedCrossfadeFlag = false;
    head[0].init(fc);
    head[1].init(fc);

    setRecOnceFlag(false);
}

void ReadWriteHead::setRate(rate_t x)
{
    rate = x;
    calcFadeInc();
    head[0].setRate(x);
    head[1].setRate(x);
}

void ReadWriteHead::setLoopStartSeconds(float x)
{
    start = x * sr;
    queuedCrossfadeFlag = false;
}

void ReadWriteHead::setLoopEndSeconds(float x)
{
    end = x * sr;
    queuedCrossfadeFlag = false;
}

void ReadWriteHead::cutToPhase(phase_t pos) {
    State s = head[active].state();

    if(s == State::FadeIn || s == State::FadeOut) {
	// should never enter this condition
	    std::cerr << "badness! performed a cut while still fading" << std::endl;
	    return;
    }

    // activate the inactive head
    int newActive = active ^ 1;
    if(s != State::Stopped) {
        head[active].setState(State::FadeOut);
    }

    if (recOnceHead==newActive) {
        recOnceHead = -1;
        recOnceDone = true;
    }
    if (recOnceFlag) {
        recOnceFlag = false;
        recOnceHead = newActive;
    }

    head[newActive].setState(State::FadeIn);
    head[newActive].setPhase(pos);

    head[active].active_ = false;
    head[newActive].active_ = true;
    active = newActive;
}

void ReadWriteHead::setFadeTime(float secs) {
    fadeTime = secs;
    calcFadeInc();
}

void ReadWriteHead::calcFadeInc() {
    fadeInc = (float) fabs(rate) / std::max(1.f, (fadeTime * sr));
    fadeInc = std::max(0.f, std::min(fadeInc, 1.f));
}

void ReadWriteHead::setBuffer(float *b, uint32_t bf, uint8_t *dirty) {
    buf = b;
    head[0].setBuffer(b, bf, dirty);
    head[1].setBuffer(b, bf, dirty);
}

void ReadWriteHead::setLoopFlag(bool val) {
    loopFlag = val;
}

void ReadWriteHead::setRecOnceFlag(bool val) {
    recOnceFlag = val;
    recOnceDone = false;
    recOnceHead = -1;
}

bool ReadWriteHead::getRecOnceDone() {
  return recOnceDone;
}

bool ReadWriteHead::getRecOnceActive() {
  return (recOnceDone || recOnceFlag || recOnceHead>-1);
}

void ReadWriteHead::setSampleRate(float sr_) {
    sr = sr_;
    head[0].setSampleRate(sr);
    head[1].setSampleRate(sr);
}

void ReadWriteHead::setRec(float x) {
    rec = x;
}

void ReadWriteHead::setPre(float x) {
    pre = x;
}

phase_t ReadWriteHead::getActivePhase() {
  return head[active].phase();
}

void ReadWriteHead::cutToPos(float seconds) {
    auto s = head[active].state();
    if (s == State::FadeIn || s == State::FadeOut) {	
	enqueueCrossfade(seconds * sr);
    } else {
	cutToPhase(seconds * sr);
    }
}

rate_t ReadWriteHead::getRate() {
    return rate;
}

void ReadWriteHead::setRecOffsetSamples(int d) {
    head[0].setRecOffsetSamples(d);
    head[1].setRecOffsetSamples(d);
}

void ReadWriteHead::stop() {
    head[0].setState(State::Stopped);
    head[1].setState(State::Stopped);
}

void ReadWriteHead::run() {
    head[active].setState(State::Playing);
}
