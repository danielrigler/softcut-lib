//
// Created by ezra on 11/8/18.
//
// state variable filter
// after Hal Chamberlin, Andy Simper

#ifndef Softcut_SVF_H
#define Softcut_SVF_H

#include <memory>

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
    // outputs
    float lp; // lowpass
    float hp; // highpass
    float bp; // bandpass
    float br; // bandreject

};


#endif //Softcut_SVF_H
