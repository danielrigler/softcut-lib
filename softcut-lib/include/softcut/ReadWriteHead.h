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

        int steadyFrames(int n) const {
            const SubHead &h = head[active];
            if (h.state_ != Playing || head[active ^ 1].state_ != Stopped || queuedCrossfadeFlag ||
                recOnceFlag || recOnceDone || recOnceHead > -1 || h.phase_ < start || h.phase_ > end) {
                return 0;
            }
            const phase_t step = std::fabs(h.rate_);
            const phase_t room = h.rate_ > 0.0 ? end - h.phase_ : h.phase_ - start;
            return room >= step * (n + 1) ? n : std::max(0, static_cast<int>(room / step) - 1);
        }

        template<bool Read, bool Write>
        void processSteady(const sample_t *in, sample_t *out, int n) {
            SubHead h = head[active];
            h.updateCurves();
            const float preFade = h.preFade(pre);
            const float recFade = rec * h.recCurve_;
            if (Write) {
                markDirty(h.dirty_, h.wrIdx_);
            }
            for (int i = 0; i < n; ++i) {
                out[i] = Read ? h.peek() : 0.f;
                if (Write) {
                    h.write(in[i], preFade, recFade);
                }
                h.phase_ += h.rate_;
            }
            head[active] = h;
            if (Write) {
                markDirty(h.dirty_, h.wrIdx_);
                head[active ^ 1].resamp_.skipFrames(in, n);
            }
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
