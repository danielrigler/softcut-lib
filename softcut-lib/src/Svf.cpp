//
// Created by ezra on 11/8/18.
//

#include <algorithm>
#include <math.h>
#include "softcut/Svf.h"

const float Svf::MAX_NORM_FC = 0.4;

Svf::Svf() = default;

void Svf::setSampleRate(float aSr) {
    sr = aSr;
    pi_sr = M_PI / sr;
    minFc = 10.f;
    maxFc = sr * MAX_NORM_FC;
    calcWarp();
    calcCoeffs();
}

void Svf::setFc(float aFc) {
    const float x = std::max(minFc, std::min(maxFc, aFc));
    if (x == fc) {
        return;
    }
    fc = x;
    calcWarp();
    calcCoeffs();
}

void Svf::setRq(float aRq) {
    rq = aRq;
    calcCoeffs();
}

void Svf::setLpMix(float mix) {
    lpMix = mix;
    blockValid = false;
}

void Svf::setHpMix(float mix) {
    hpMix = mix;
    blockValid = false;
}

void Svf::setBpMix(float mix) {
    bpMix = mix;
    blockValid = false;
}

void Svf::setBrMix(float mix) {
    brMix = mix;
    blockValid = false;
}

void Svf::reset() { 
    clearState();
}

void Svf::calcWarp() { 
    // NB: wasn't actually able to beat `tan` for performance+accuracy sweet spot
    // on raspi with aggressive optimizations
    g = static_cast<float>(tan(fc * pi_sr));
}

void Svf::calcCoeffs() {
    g1 = g / (1.f + g * (g + rq));
    g2 = 2.f * (g + rq) * g1;
    g3 = g * g1;
    g4 = 2.f * g1;
    blockValid = false;
}

void Svf::clearState() {
    v0z = 0;
    v1 = 0;
    v2 = 0;
}

float Svf::getFc() {
    return fc;
}

void Svf::calcBlock(float dry) {
    Svf f = *this;
    for (int k = 0; k < 7; ++k) {
        f.v1 = k == 0;
        f.v2 = k == 1;
        f.v0z = k == 2;
        for (int i = 0; i < 4; ++i) {
            const float x = k == i + 3;
            toOut[k][i] = f.getNextSample(x) + x * dry;
        }
        toState[k][0] = f.v1;
        toState[k][1] = f.v2;
    }
    float a = toState[0][0], b = toState[1][0], c = toState[0][1], d = toState[1][1];
    memory = 4;
    while (memory < 1024 && std::max(std::fabs(a) + std::fabs(b), std::fabs(c) + std::fabs(d)) > 1e-8f) {
        const float bc = b * c, t = a + d;
        a = a * a + bc;
        d = d * d + bc;
        b *= t;
        c *= t;
        memory *= 2;
    }
    blockDry = dry;
    blockValid = true;
}

void Svf::process(const float *in, float *out, int n, float dry) {
    using namespace softcut;
    typedef float Pair __attribute__((vector_size(8)));
    if (!blockValid || dry != blockDry) {
        calcBlock(dry);
    }
    const bool through = lpMix == 0.f && hpMix == 0.f && bpMix == 0.f && brMix == 0.f;
    Pair s = {v1, v2};
    Pair a[7];
    Vec b[7];
    for (int k = 0; k < 7; ++k) {
        a[k] = Pair{toState[k][0], toState[k][1]};
        b[k] = toOut[k];
    }
    float last = v0z;
    int i = through && n > memory ? (n - memory) & ~3 : 0;
    if (i > 0) {
        s = Pair{};
        last = in[i - 1];
    }
    for (; i + 4 <= n; i += 4) {
        const float *x = in + i;
        const float x0 = x[0], x1 = x[1], x2 = x[2], x3 = x[3];
        if (!through) {
            store(out + i, (b[0] * s[0] + b[1] * s[1] + b[2] * last) + (b[3] * x0 + b[4] * x1) + (b[5] * x2 + b[6] * x3));
        }
        s = (a[0] * s[0] + a[1] * s[1] + a[2] * last) + (a[3] * x0 + a[4] * x1) + (a[5] * x2 + a[6] * x3);
        last = x3;
    }
    v1 = s[0];
    v2 = s[1];
    v0z = last;
    if (through) {
        for (int j = 0; j < i; ++j) {
            out[j] = in[j] * dry;
        }
    }
    for (; i < n; ++i) {
        const float x = in[i];
        out[i] = getNextSample(x) + x * dry;
    }
}
