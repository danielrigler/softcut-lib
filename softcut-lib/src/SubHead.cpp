    //
// Created by ezra on 4/21/18.
//

#include <cassert>
#include <string.h>
#include <limits>

#include "softcut/Interpolate.h"
#include "softcut/FadeCurves.h"
#include "softcut/SubHead.h"
#include "softcut/Utilities.h"

using namespace softcut;

void SubHead::init(FadeCurves *fc) {
    fadeCurves = fc;
    phase_ = 0;
    fade_ = 0;
    curveFade_ = -1.f;
    state_ = Stopped;
    resamp_.setPhase(0);
    inc_dir_ = 1;
    recOffset_ = -8;
}

void SubHead::setSampleRate(float sr) {
    //... nothing to do
}

void SubHead::setPhase(phase_t phase) {
    phase_ = phase;
    wrIdx_ = wrapBufIndex(static_cast<int>(phase_) + (inc_dir_ * recOffset_));

    // NB: not resetting the resampler here:
    // - it's ok to keep history of input when changing positions.
    // - resamp output doesn't need clearing b/c we write/read from beginning on each sample anyway
}

// !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
// **NB** buffer size must be a power of two!!!!
void SubHead::setBuffer(float *buf, unsigned int frames, uint8_t *dirty) {
    buf_  = buf;
    dirty_ = dirty;
    bufFrames_ = frames;
    bufMask_ = frames - 1;
    assert((bufFrames_ != 0) && !(bufFrames_ & bufMask_) /*buffer size is not 2^N*/);
}

void SubHead::setRate(rate_t rate) {
    rate_ = rate;
    inc_dir_ = fsign(rate);
    // NB: resampler doesn't handle negative rates.
    // instead we copy the resampler output backwards into the buffer when rate < 0.
    resamp_.setRate(std::fabs(rate));
}


void SubHead::setState(State state) {
    state_ = state;
    if (state_ == Stopped) {
	fade_ = 0.f;
    }
    if (state == Playing) {
	fade_ = 1.f;
    }
}

void SubHead::setRecOffsetSamples(int d) {
    recOffset_  = d;
}
