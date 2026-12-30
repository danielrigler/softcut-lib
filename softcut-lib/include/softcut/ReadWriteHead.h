//
// Created by ezra on 12/6/17.
//

#ifndef CUTFADEVOICE_CUTFADEVOICELOGIC_H
#define CUTFADEVOICE_CUTFADEVOICELOGIC_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include "SubHead.h"
#include "Types.h"
#include "FadeCurves.h"

namespace softcut {

    class ReadWriteHead {
    public:

        void init(FadeCurves *fc);

        // per-sample update functions
        template<bool Read, bool Write>
        sample_t processSample(sample_t in) {
            sample_t out = 0.f;
            if (Read) {
                for (const SubHead &h : head) {
                    if (h.state_ == Playing) {
                        out += h.peek();
                    } else if (h.state_ != Stopped) {
                        out += h.peek() * sinf(h.fade_ * (float) M_PI_2);
                    }
                }
            }
            if (Write) {
                if (recOnceHead > -1) {
                    head[recOnceHead].poke(in, pre, rec);
                } else if (!recOnceFlag && !recOnceDone) {
                    head[0].poke(in, pre, rec);
                    head[1].poke(in, pre, rec);
                }
            }
            takeAction(head[0].updatePhase(start, end, loopFlag));
            takeAction(head[1].updatePhase(start, end, loopFlag));
            head[0].updateFade(fadeInc);
            head[1].updateFade(fadeInc);
            dequeueCrossfade();
            return out;
        }

        // process as many samples as possible until something has to change.
        // returns their number, 0 if the next one needs processSample()
        // in: room for 3 samples, then the block. out: room for 3 more
        template<bool Read, bool Write>
        int processBlock(const Motion &m, float *in, float *out, int n) {
            if (m.dir == 0 || (queuedCrossfadeFlag && !isFading(head[active]))) {
                return 0;
            }
            const bool running[2] = {head[0].state_ != Stopped, head[1].state_ != Stopped};
            n = std::min(n, static_cast<int>(MaxSpan / std::max(1.f, m.fastest)) - 2);
            for (int h = 0; h < 2; ++h) {
                if (running[h]) {
                    n = std::min(n, head[h].fadeFrames(fadeIncAt(m.fastest)));
                }
            }
            if (running[active]) {
                const SubHead &h = head[active];
                if (h.phase_ >= start && h.phase_ <= end) {
                    const phase_t room = m.dir > 0 ? end - h.phase_ : h.phase_ - start;
                    if (room < m.fastest * (n + 1)) {
                        n = static_cast<int>(room / m.fastest) - 1;
                    }
                } else if (loopFlag ? !queuedCrossfadeFlag || queuedCrossfade != (m.dir > 0 ? start : end) : h.state_ != FadeOut) {
                    return 0;
                }
            }
            if (n < 4) {
                return 0;
            }
            const int length = static_cast<int>(m.fastest * n) + 2;
            SubHead::Range from[2], to[2];
            for (int h = 0; h < 2; ++h) {
                if (!running[h]) {
                    continue;
                }
                from[h] = SubHead::span(static_cast<int>(head[h].phase_), m.dir, length);
                to[h] = SubHead::span(head[h].wrIdx_, m.dir, length);
                if (!from[h].inside(head[h].bufFrames_) || (Write && !to[h].inside(head[h].bufFrames_)) ||
                    (Read && Write && std::abs(head[h].lag(m.dir)) < 4)) {
                    return 0;
                }
            }
            if (Write && running[0] && running[1] &&
                (to[0].meets(to[1]) || (Read && (to[0].meets(from[1]) || to[1].meets(from[0]))))) {
                return 0;
            }

            float fade[2][MaxBlock + 1];
            for (int h = 0; h < 2; ++h) {
                if (isFading(head[h])) {
                    fillFade(m, head[h], fade[h], n);
                }
            }
            bool first = true;
            for (int h = 0; h < 2; ++h) {
                const bool fading = isFading(head[h]);
                const auto read = [&] {
                    float x[MaxBlock + 4];
                    float *dst = first ? out : x;
                    head[h].readBlock(m, dst, n);
                    if (fading) {
                        fadeSine(dst, fade[h], n);
                    }
                    if (!first) {
                        for (int i = 0; i < n; ++i) {
                            out[i] += x[i];
                        }
                    }
                    first = false;
                };
                const auto write = [&] {
                    if (recOnceHead > -1 ? recOnceHead != h : recOnceFlag || recOnceDone) {
                        return;
                    }
                    if (running[h]) {
                        head[h].writeBlock(m, in, n, pre, rec, fading ? fade[h] : nullptr);
                    } else {
                        head[h].skipBlock(m, in, n);
                    }
                };
                const bool ahead = head[h].lag(m.dir) < 0;
                if (Write && ahead) {
                    write();
                }
                if (Read && running[h]) {
                    read();
                }
                if (Write && !ahead) {
                    write();
                }
            }
            if (Read && first) {
                std::fill(out, out + n, 0.f);
            }
            phase_t moved = rate * n;
            if (m.rate) {
                moved = 0;
                for (int i = 0; i < n; ++i) {
                    moved += m.rate[i];
                }
            }
            for (int h = 0; h < 2; ++h) {
                if (running[h]) {
                    head[h].phase_ += moved;
                }
                if (isFading(head[h])) {
                    head[h].fade_ = fade[h][n];
                }
            }
            return n;
        }

        void setSampleRate(float sr);
        void setBuffer(sample_t *buf, uint32_t size, uint8_t *dirty = nullptr);
        void setRate(rate_t x);

	// set loop (region) start point in seconds
        void setLoopStartSeconds(float x);
	// set loop (region) end point in seconds
        void setLoopEndSeconds(float x);
        void setFadeTime(float secs);
        void setLoopFlag(bool val);

        void setRecOnceFlag(bool val);
        bool getRecOnceDone();
        bool getRecOnceActive();

	// set amplitudes
        void setRec(float x);
        void setPre(float x);

	// enqueue a position change with crossfade
        void cutToPos(float seconds);

	// immediately put both subheads in stopped state
	void stop();
	// immediately start playing  from current position (no fadein)
	void run();

        void setRecOffsetSamples(int d);

        phase_t getActivePhase();
        rate_t getRate();
    protected:
        friend class SubHead;

    private:
        // fade in to new position (given in samples)
        // assumption: phase is in range!
        void cutToPhase(phase_t newPhase);
        void enqueueCrossfade(phase_t pos) {
            queuedCrossfade = pos;
            queuedCrossfadeFlag = true;
        }
        void dequeueCrossfade() {
            const State s = head[active].state();
            if (queuedCrossfadeFlag && s != State::FadeIn && s != State::FadeOut) {
                cutToPhase(queuedCrossfade);
                queuedCrossfadeFlag = false;
            }
        }
        static bool isFading(const SubHead &h) {
            return h.state_ == FadeIn || h.state_ == FadeOut;
        }

        float fadeIncAt(rate_t r) const {
            return std::max(0.f, std::min(1.f, static_cast<float>(std::fabs(r)) / std::max(1.f, fadeTime * sr)));
        }

        // fade values of the next n samples and the one after them, added up like updateFade()
        void fillFade(const Motion &m, const SubHead &h, float *fade, int n) const {
            const float sign = h.state_ == FadeIn ? 1.f : -1.f;
            fade[0] = h.fade_;
            for (int i = 0; i < n; ++i) {
                fade[i + 1] = fade[i] + sign * (m.rate ? fadeIncAt(m.rate[i]) : fadeInc);
            }
        }

        static void fadeSine(float *x, const float *fade, int n) {
            for (int i = 0; i < n; ++i) {
                const float f = fade[i];
                const float q = f * f;
                x[i] *= f * (1.5707963f + q * (-0.64596371f + q * (0.07968968f + q * (-0.00467377f + q * 0.00015148f))));
            }
        }

        void takeAction(Action act) {
            if (act == Action::LoopPos) {
                enqueueCrossfade(start);
            } else if (act == Action::LoopNeg) {
                enqueueCrossfade(end);
            }
        }

        void calcFadeInc();

    private:
        SubHead head[2];

        sample_t *buf;      // audio buffer (allocated elsewhere)
        float sr;           // sample rate
        phase_t start;      // start/end points
        phase_t end;
        phase_t queuedCrossfade;
        bool queuedCrossfadeFlag;
        float fadeTime;     // fade time in seconds
        float fadeInc;      // linear fade increment per sample

        int active;         // current active play head index (0 or 1)
        bool loopFlag;      // set to loop, unset for 1-shot
        float pre;      // pre-record level
        float rec;      // record level
        bool recOnceFlag; // set to record one full loop
        bool recOnceDone; // triggers done to tell voice to unset rec flag
        int recOnceHead; // keeps track of which subhead is writing

        rate_t rate;    // current rate
    };
}
#endif //CUTFADEVOICE_CUTFADEVOICELOGIC_H
