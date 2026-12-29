//
// Created by ezra on 11/10/18.
//

#ifndef Softcut_TYPES_H
#define Softcut_TYPES_H

#include <cstddef>
#include <cstdint>

namespace softcut {
    typedef float sample_t;
    typedef double phase_t;
    typedef double rate_t;

    // one flag per 65536 buffer frames, set when a voice writes there
    static constexpr int DirtyShift = 16;

    inline void markDirty(uint8_t *dirty, size_t frame) {
        if (dirty) {
            __atomic_store_n(dirty + (frame >> DirtyShift), 1, __ATOMIC_SEQ_CST);
        }
    }
}
#endif //Softcut_TYPES_H
