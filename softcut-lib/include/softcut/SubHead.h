//
// Created by ezra on 4/21/18.
//

/*
 * this class implements one half of a crossfaded read/write sch.
 */

#ifndef Softcut_SUBHEAD_H
#define Softcut_SUBHEAD_H

#include "Block.h"
#include "Resampler.h"
#include "SoftClip.h"
#include "Types.h"
#include "FadeCurves.h"

namespace softcut {

    typedef enum { Playing=0, Stopped=1, FadeIn=2, FadeOut=3 } State;
    typedef enum { None, Stop, LoopPos, LoopNeg } Action ;

    // rate and levels during a block. the pointers are null for what does not move
    struct Motion {
        const float *rate = nullptr;
        const float *pre = nullptr;
        const float *rec = nullptr;
        float fastest = 0.f;
        int dir = 0;

        Motion from(int i) const {
            Motion m = *this;
            m.rate = rate ? rate + i : nullptr;
            m.pre = pre ? pre + i : nullptr;
            m.rec = rec ? rec + i : nullptr;
            return m;
        }
    };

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

        // a stretch of the buffer
        struct Range {
            int first, last;
            bool inside(int frames) const { return first >= 0 && last < frames; }
            bool meets(const Range &r) const { return first <= r.last && r.first <= last; }
        };

        static Range span(int from, int dir, int length) {
            return dir > 0 ? Range{from - 2, from + length + 3} : Range{from - length - 3, from + 3};
        }

        // how far the write position is behind the read position
        int lag(int dir) const {
            return dir * (static_cast<int>(phase_) - static_cast<int>(wrIdx_));
        }

        int fadeFrames(float inc) const {
            const float left = state_ == FadeIn ? 1.f - fade_ : fade_;
            return state_ == Playing || inc * MaxBlock <= left * 0.5f ? MaxBlock : static_cast<int>(left / inc) - 1;
        }

        // the same, from the exact phase: where the block starts, and the end of it
        void readBlock(const Motion &m, float *out, int n) const {
            const int i = static_cast<int>(phase_);
            if (!m.rate && std::fabs(rate_) == 1.0) {
                const float f = static_cast<float>(phase_ - i);
                if (m.dir > 0) {
                    hermiteBlock(buf_ + i, f, out, n);
                } else {
                    hermiteBlock(buf_ + i - n + 1, f, out, n);
                    std::reverse(out, out + n);
                }
                return;
            }
            Positions pos;
            constexpr float unit = 1.f / 4294967296.f;
            int64_t p = static_cast<int64_t>((phase_ - i) * 4294967296.0);
            const int64_t step = static_cast<int64_t>(rate_ * 4294967296.0);
            for (int k = 0; k < n; ++k) {
                pos.idx[k] = static_cast<int32_t>(p >> 32);
                pos.frac[k] = static_cast<float>(static_cast<uint32_t>(p)) * unit;
                p += m.rate ? static_cast<int64_t>(static_cast<int32_t>(m.rate[k] * 16777216.f)) * 256 : step;
            }
            hermiteBlock(buf_ + i, pos, out, n);
        }

        // in: 3 past inputs, then the block
        void writeBlock(const Motion &m, float *in, int n, float pre, float rec, const float *fade) {
            resamp_.getHistory(in);
            float r[MaxSpan + 4], preGain[MaxSpan + 4], recGain[MaxSpan + 4];
            const float *src = r;
            const bool moving = fade || m.pre || m.rec;
            if (!fade) {
                updateCurves();
            }
            if (moving) {
                for (int k = 0; k < n; ++k) {
                    preGain[k] = m.pre ? m.pre[k] : pre;
                    recGain[k] = m.rec ? m.rec[k] : rec;
                }
                if (fade) {
                    fadeCurves->applyBlock(fade, preGain, recGain, n);
                } else {
                    for (int k = 0; k < n; ++k) {
                        preGain[k] = preFade(preGain[k]);
                        recGain[k] *= recCurve_;
                    }
                }
            } else {
                pre = preFade(pre);
                rec *= recCurve_;
            }
            int count = n;
            if (!m.rate && std::fabs(rate_) == 1.0) {
                const float p = static_cast<float>(resamp_.phase());
                if (p == 0.f) {
                    src = in + 2;
                } else {
                    hermiteBlock(in + 1, 1.f - p, r, n);
                }
            } else {
                Positions pos;
                count = resamp_.positions(m.rate, n, pos);
                hermiteBlock(in, pos, r, count);
                if (moving) {
                    float g[MaxSpan + 4];
                    std::copy(preGain, preGain + n, g);
                    for (int k = 0; k < count; ++k) {
                        preGain[k] = g[pos.idx[k] - 1];
                    }
                    std::copy(recGain, recGain + n, g);
                    for (int k = 0; k < count; ++k) {
                        recGain[k] = g[pos.idx[k] - 1];
                    }
                }
            }
            resamp_.setHistory(in + n);
            if (count == 0 || (!moving && pre == 1.f && rec == 0.f)) {
                wrIdx_ += m.dir * count;
                return;
            }
            float *dst = buf_ + wrIdx_;
            if (m.dir < 0) {
                dst -= count - 1;
                if (src == r) {
                    std::reverse(r, r + count);
                } else {
                    std::reverse_copy(src, src + count, r);
                    src = r;
                }
                if (moving) {
                    std::reverse(preGain, preGain + count);
                    std::reverse(recGain, recGain + count);
                }
            }
            markDirty(dirty_, wrIdx_);
            const Vec pre4 = pre + Vec{}, rec4 = rec + Vec{};
            int k = 0;
            for (; k + 4 <= count; k += 4) {
                const Vec x = clip_.processBlock(load(src + k));
                store(dst + k, moving ? load(dst + k) * load(preGain + k) + x * load(recGain + k) : load(dst + k) * pre4 + x * rec4);
            }
            for (; k < count; ++k) {
                dst[k] = dst[k] * (moving ? preGain[k] : pre) + clip_.processSample(src[k]) * (moving ? recGain[k] : rec);
            }
            wrIdx_ += m.dir * count;
            markDirty(dirty_, wrIdx_);
        }

        void skipBlock(const Motion &m, float *in, int n) {
            resamp_.getHistory(in);
            resamp_.setHistory(in + n);
            resamp_.skipFrames(m.rate, n);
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
