//
// Created by ezra on 11/8/18.
//
// state variable filter
// after Hal Chamberlin, Andy Simper

#ifndef Softcut_SVF_H
#define Softcut_SVF_H

#include <cmath>
#include <memory>

#include "softcut/Block.h"

class Svf {
public:
    Svf();
    float getNextSample(float x) {
        update(x);
        return lp * lpMix + hp * hpMix + bp * bpMix + br * brMix;
    }
    void setSampleRate(float sr);
    void setFc(float fc);
    void setRq(float rq);
    void setLpMix(float mix);
    void setHpMix(float mix);
    void setBpMix(float mix);
    void setBrMix(float mix);
    void reset();
    void update(float in) {
        v0 = in;
        v1z = v1;
        v2z = v2;
        v3 = v0 + v0z - 2.f * v2z;
        v1 += g1 * v3 - g2 * v1z;
        v2 += g3 * v3 + g4 * v1z;
        v0z = v0;
        lp = v2;
        bp = v1;
        br = v0 - rq * v1;
        hp = br - v2;
    }
    // filter a block and add the input, scaled
    void process(const float *in, float *out, int n, float dry);
    // the state has died away
    bool quiet() const {
        return std::fabs(v0z) + std::fabs(v1) + std::fabs(v2) < 1e-15f;
    }
    void calcWarp();
    void calcCoeffs();
    void clearState();
    
    float getFc();

private:
    static const float MAX_NORM_FC;
    float lpMix;
    float hpMix;
    float bpMix;
    float brMix;
    float minFc;
    float maxFc;
    float pi_sr;

    // sample rate
    float sr;
    // corner frequency in hz
    float fc;
    // reciprocal of Q in [0,1]
    float rq;
    // intermediate coefficients
    float g;
    float g1;
    float g2;
    float g3;
    float g4;
    // state variables
    float v0;
    float v1;
    float v2;
    float v0z;
    float v1z;
    float v2z;
    float v3;
    // four samples at once: what each of v1, v2, the last and the next four inputs
    // adds to the output and to the next v1, v2
    softcut::VecU toOut[7];
    float toState[7][2];
    float blockDry = 0.f;
    // after this many samples nothing is left of an older state
    int memory = 0;
    bool blockValid = false;
    void calcBlock(float dry);
    // outputs
    float lp; // lowpass
    float hp; // highpass
    float bp; // bandpass
    float br; // bandreject

};


#endif //Softcut_SVF_H
