//
// Created by ezra on 4/21/18.
//

/*
 * this class implements one half of a crossfaded read/write sch.
 */

#ifndef Softcut_SUBHEAD_H
#define Softcut_SUBHEAD_H

#include "Resampler.h"
#include "SoftClip.h"
#include "Types.h"
#include "FadeCurves.h"

namespace softcut {

    typedef enum { Playing=0, Stopped=1, FadeIn=2, FadeOut=3 } State;
    typedef enum { None, Stop, LoopPos, LoopNeg } Action ;

    class SubHead {
        friend class ReadWriteHead;

    public:
        void init(FadeCurves *fc);
        void setSampleRate(float sr);

    private:
        unsigned int wrapBufIndex(int x) const { return x & bufMask_; }

    protected:
        static constexpr int blockSize = 2048;
        sample_t peek() const {
            const int i = static_cast<int>(phase_);
            return Interpolate::hermite<float>(static_cast<float>(phase_ - i),
                                               buf_[wrapBufIndex(i - 1)], buf_[wrapBufIndex(i)],
                                               buf_[wrapBufIndex(i + 1)], buf_[wrapBufIndex(i + 2)]);
        }
        //! poke
        //! @param in: input value
        //! @param pre: scaling level for previous buffer content
        //! @param rec: scaling level for new content
        void poke(sample_t in, float pre, float rec) {
            if (state_ == Stopped) {
                resamp_.skipFrame(in);
                return;
            }
            updateCurves();
            markDirty(dirty_, wrIdx_);
            write(in, preFade(pre), rec * recCurve_);
            markDirty(dirty_, wrIdx_);
        }

        void updateCurves() {
            if (fade_ != curveFade_) {
                curveFade_ = fade_;
                preCurve_ = fadeCurves->getPreFadeValue(fade_);
                recCurve_ = fadeCurves->getRecFadeValue(fade_);
            }
        }

        float preFade(float pre) const { return pre + (1.f - pre) * preCurve_; }

        void write(sample_t in, float preFade, float recFade) {
            const int nframes = resamp_.processFrame(in);
            const sample_t *src = resamp_.output();
            for (int i = 0; i < nframes; ++i) {
                buf_[wrIdx_] = buf_[wrIdx_] * preFade + clip_.processSample(src[i]) * recFade;
                wrIdx_ = wrapBufIndex(wrIdx_ + inc_dir_);
            }
        }

        Action updatePhase(phase_t start, phase_t end, bool loop) {
            if (state_ == Stopped) {
                return None;
            }
            phase_ += rate_;
            if (!active_ || (phase_ <= end && phase_ >= start)) {
                return None;
            }
            if (loop) {
                return rate_ > 0.0 ? LoopPos : LoopNeg;
            }
            state_ = FadeOut;
            return Stop;
        }

        void updateFade(float inc) {
            if (state_ == FadeIn) {
                fade_ += inc;
                if (fade_ > 1.f) {
                    fade_ = 1.f;
                    state_ = Playing;
                }
            } else if (state_ == FadeOut) {
                fade_ -= inc;
                if (fade_ < 0.f) {
                    fade_ = 0.f;
                    state_ = Stopped;
                }
            }
        }

        // getters
        phase_t phase() { return phase_; }
        float fade() { return fade_; }
        State state() { return state_; }
        
        // setters
        void setState(State state);
        void setPhase(phase_t phase);

        // !!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
        // **NB** buffer size must be a power of two!!!!
        void setBuffer(sample_t *buf, unsigned int frames, uint8_t *dirty);
        void setRate(rate_t rate);
        FadeCurves *fadeCurves;

    private:
        Resampler resamp_;
        SoftClip clip_;

        sample_t* buf_; // output buffer
        uint8_t *dirty_ = nullptr;
        unsigned int wrIdx_; // write index
        unsigned int bufFrames_;
        unsigned int bufMask_;

        State state_;
        rate_t rate_;
        int inc_dir_;
        phase_t phase_;
        float fade_;
        bool active_;
        int recOffset_;

        float curveFade_;
        float preCurve_;
        float recCurve_;

        void setRecOffsetSamples(int d);
    };

}


#endif //Softcut_SUBHEAD_H
