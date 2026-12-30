//
// processing of several samples at once
//

#ifndef Softcut_BLOCK_H
#define Softcut_BLOCK_H

#include <algorithm>
#include <cstdint>
#include <cstring>

namespace softcut {

    typedef float Vec __attribute__((vector_size(16)));
    typedef float VecU __attribute__((vector_size(16), aligned(4)));
    typedef int32_t VecI __attribute__((vector_size(16)));

    static constexpr int MaxBlock = 256;
    static constexpr int MaxSpan = 1024;

    inline Vec load(const float *p) {
        return *reinterpret_cast<const VecU *>(p);
    }

    inline void store(float *p, Vec x) {
        *reinterpret_cast<VecU *>(p) = x;
    }

    inline void transpose(Vec &a, Vec &b, Vec &c, Vec &d) {
        const Vec e = __builtin_shuffle(a, c, VecI{0, 4, 1, 5});
        const Vec f = __builtin_shuffle(a, c, VecI{2, 6, 3, 7});
        const Vec g = __builtin_shuffle(b, d, VecI{0, 4, 1, 5});
        const Vec h = __builtin_shuffle(b, d, VecI{2, 6, 3, 7});
        a = __builtin_shuffle(e, g, VecI{0, 4, 1, 5});
        b = __builtin_shuffle(e, g, VecI{2, 6, 3, 7});
        c = __builtin_shuffle(f, h, VecI{0, 4, 1, 5});
        d = __builtin_shuffle(f, h, VecI{2, 6, 3, 7});
    }

    // positions between samples. room for 3 more, so that all of them can be done in fours
    struct Positions {
        int32_t idx[MaxSpan + 4];
        float frac[MaxSpan + 4];

        void pad(int n) {
            for (int i = n; i & 3; ++i) {
                idx[i] = idx[n - 1];
                frac[i] = frac[n - 1];
            }
        }
    };

    // 4-point, 3rd-order hermite at many positions. writes up to 3 more than n
    inline void hermiteBlock(const float *x, Positions &pos, float *out, int n) {
        pos.pad(n);
        for (int i = 0; i < n; i += 4) {
            Vec y0 = load(x + pos.idx[i] - 1), y1 = load(x + pos.idx[i + 1] - 1);
            Vec y2 = load(x + pos.idx[i + 2] - 1), y3 = load(x + pos.idx[i + 3] - 1);
            transpose(y0, y1, y2, y3);
            const Vec f = load(pos.frac + i);
            const Vec c1 = 0.5f * (y2 - y0);
            const Vec c2 = y0 - 2.5f * y1 + 2.f * y2 - 0.5f * y3;
            const Vec c3 = 0.5f * (y3 - y0) + 1.5f * (y1 - y2);
            store(out + i, ((c3 * f + c2) * f + c1) * f + y1);
        }
    }

    // the same with one position for all samples
    inline void hermiteBlock(const float *x, float f, float *out, int n) {
        if (f == 0.f) {
            memcpy(out, x, n * sizeof(float));
            return;
        }
        const float c0 = ((1.f - 0.5f * f) * f - 0.5f) * f;
        const float c1 = (1.5f * f - 2.5f) * f * f + 1.f;
        const float c2 = ((2.f - 1.5f * f) * f + 0.5f) * f;
        const float c3 = (0.5f * f - 0.5f) * f * f;
        for (int i = 0; i < n; ++i) {
            out[i] = c0 * x[i - 1] + c1 * x[i] + c2 * x[i + 1] + c3 * x[i + 2];
        }
    }
}

#endif //Softcut_BLOCK_H
