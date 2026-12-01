#pragma once
/**
 * @file PPFiatV2V3V5.h
 * @brief Combined Fiat V3/V5 key fob decoder ("Fiat").
 *
 * One decoder, variant auto-detected from te_short at frame start:
 *   V3: 70-bit frame, te_short=460us, button+hop validated by linear
 *       cryptanalysis (btn parity + 4 hop invariants).
 *   V5: 97-bit frame, te_short=200us, fixed/hop with button-set + stop-bit gate.
 * Manchester throughout. An anti-false-positive repeat gate requires two
 * consecutive identical frames before a decode is surfaced. Decode-only
 * (upstream encoder is an external plugin). Ported from Valkyrie fiat_v2_v3_v5.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include <cstring>

class PPFiatV2V3V5 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Fiat";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        // V3 timing (representative); feed uses per-variant constants internally.
        static const PPTimingConst t = {V3_TE_SHORT, V3_TE_LONG, V3_TE_DELTA, V3_MIN_FRAME_BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
        variant_ = VariantV3;
        manchState_ = 1;
        bitCount_ = 0;
        std::memset(bits_, 0, sizeof(bits_));
        clearExtra();
        lastEmitData_ = 0;
        lastEmitValid_ = false;
    }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset: {
            // Detect variant from te_short — best fit.
            int bestIdx = -1;
            uint32_t bestDiff = 0xFFFFFFFFu;
            for (int i = 0; i < VARIANT_COUNT; i++) {
                uint32_t teShort = (i == 0) ? V3_TE_SHORT : V5_TE_SHORT;
                uint32_t teDelta = (i == 0) ? V3_TE_DELTA : V5_TE_DELTA;
                uint32_t diff = DURATION_DIFF(duration, teShort);
                if (diff <= teDelta && diff < bestDiff) { bestDiff = diff; bestIdx = i; }
            }
            if (bestIdx >= 0) {
                variant_ = (bestIdx == 0) ? VariantV3 : VariantV5;
                parserStep_ = StepData;
                manchState_ = 1;
                bitCount_ = 0;
                clearExtra();
                return decodeTiming(level, duration);
            }
        } break;

        case StepData: {
            uint32_t minGap = (variant_ == VariantV3) ? V3_MIN_GAP : V5_MIN_GAP;
            uint32_t minFound =
                (variant_ == VariantV3) ? V3_MIN_FRAME_BITS : V5_MIN_FRAME_BITS;
            if (duration > minGap) {
                bool found = false;
                if (bitCount_ >= minFound) found = processFrame();
                parserStep_ = StepReset;
                bitCount_ = 0;
                manchState_ = 1;
                clearExtra();
                return found;
            }
            return decodeTiming(level, duration);
        }
        }
        return false;
    }

private:
    // V3 constants
    static constexpr uint32_t V3_TE_SHORT = 460, V3_TE_LONG = 920, V3_TE_DELTA = 200;
    static constexpr uint32_t V3_MIN_GAP = 1500;
    static constexpr uint16_t V3_FRAME_BITS = 70, V3_MIN_FRAME_BITS = 60, V3_MAX_BITS = 100;
    static constexpr uint8_t  V3_PREAMBLE_MIN = 4, V3_PREAMBLE_MAX = 20;
    static constexpr uint16_t V3_MAX_TIMINGS = 170;
    static constexpr uint32_t V3_MIN_PREAMBLE_GAP = 400;
    // V5 constants
    static constexpr uint32_t V5_TE_SHORT = 200, V5_TE_LONG = 400, V5_TE_DELTA = 100;
    static constexpr uint32_t V5_MIN_GAP = 2000;
    static constexpr uint16_t V5_FRAME_BITS = 97, V5_MIN_FRAME_BITS = 90, V5_MAX_BITS = 130;
    static constexpr uint8_t  V5_PREAMBLE_MIN = 10;
    // V5 buttons
    static constexpr uint8_t V5_BTN_OPEN = 0x80, V5_BTN_TRUNK = 0x40, V5_BTN_CLOSE = 0x20;

    static constexpr int VARIANT_COUNT = 2;
    enum Variant { VariantV3 = 3, VariantV5 = 5 };
    enum { StepReset = 0, StepData = 1 };

    Variant  variant_ = VariantV3;
    uint8_t  manchState_ = 1;
    uint8_t  bits_[150] = {0};
    uint16_t bitCount_ = 0;

    // V3 preamble/timing tracking
    uint16_t v3TimingCount_ = 0;
    uint32_t v3GapSum_ = 0;
    uint16_t v3GapCount_ = 0;
    bool     v3PreambleEnded_ = false;

    uint64_t lastEmitData_ = 0;
    bool     lastEmitValid_ = false;

    void clearExtra() {
        v3TimingCount_ = 0;
        v3GapSum_ = 0;
        v3GapCount_ = 0;
        v3PreambleEnded_ = false;
    }

    // Fiat Manchester decoder (same table as the toolbox decoder; timing_type is
    // the 2-bit-shift event: 0=ShortHigh,2=ShortLow,4=LongHigh,6=LongLow).
    static bool manchDecode(uint8_t* state, uint8_t timingType, uint8_t* bitOut) {
        static const uint8_t table[4] = {0x01, 0x91, 0x9B, 0xFB};
        if (timingType == 8) { *state = 1; return false; }
        if (*state >= 4) { *state = 1; return false; }
        uint8_t entry = table[*state];
        uint8_t newState = (entry >> timingType) & 0x3;
        if (*state == newState) return false;
        *state = newState;
        if (newState == 2) { if (bitOut) *bitOut = 0; return true; }
        if (newState == 1) { if (bitOut) *bitOut = 1; return true; }
        return false;
    }

    static uint8_t v3HopBtnExtract(uint64_t hop) {
        const uint64_t mask =
            (3ULL << 4) | (3ULL << 12) | (3ULL << 20) | (3ULL << 28) | (3ULL << 36);
        uint64_t m = hop & mask;
        m ^= m >> 32; m ^= m >> 16; m ^= m >> 8; m ^= m >> 4; m ^= m >> 2; m ^= m >> 1;
        return (uint8_t)(m & 1);
    }

    static bool v3HopInvariants(uint64_t hop) {
        const uint64_t r1 = (3ULL << 5) | (3ULL << 13) | (3ULL << 21) | (3ULL << 29) | (3ULL << 37);
        const uint64_t r2 = (5ULL << 5) | (5ULL << 13) | (5ULL << 21) | (5ULL << 29) | (5ULL << 37);
        const uint64_t r3 = (1ULL << 5) | (1ULL << 8) | (1ULL << 13) | (1ULL << 16) |
                            (1ULL << 21) | (1ULL << 24) | (1ULL << 29) | (1ULL << 32) |
                            (1ULL << 37) | (1ULL << 40);
        const uint64_t r4 = (1ULL << 1) | (1ULL << 9) | (1ULL << 17) | (1ULL << 25) |
                            (1ULL << 33) | (1ULL << 41);
        const uint64_t masks[] = {r1, r2, r3, r4};
        for (int i = 0; i < 4; i++) {
            uint64_t v = hop & masks[i];
            v ^= v >> 32; v ^= v >> 16; v ^= v >> 8; v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
            if (v & 1) return false;
        }
        return true;
    }

    // Returns true when a decode is surfaced (passed the repeat gate).
    bool processFrame() {
        uint16_t start = 0;
        while (start < bitCount_ && bits_[start] == 1) start++;
        uint16_t preambleLen = start;
        uint16_t dataLen = bitCount_ - start;

        uint64_t packed = 0;
        uint32_t serial = 0; uint8_t button = 0; uint32_t counter = 0;

        if (variant_ == VariantV3) {
            if (preambleLen < V3_PREAMBLE_MIN || dataLen < V3_MIN_FRAME_BITS) return false;
            if (preambleLen > V3_PREAMBLE_MAX) return false;
            if (bitCount_ >= V3_MAX_BITS) return false;
            if (v3TimingCount_ > V3_MAX_TIMINGS) return false;
            if (v3GapCount_ > 0) {
                uint32_t avgGap = v3GapSum_ / v3GapCount_;
                if (avgGap < V3_MIN_PREAMBLE_GAP) return false;
            }
            if (dataLen > V3_FRAME_BITS) dataLen = V3_FRAME_BITS;

            uint32_t fix = 0;
            for (uint16_t i = 0; i < 22 && i < dataLen; i++) fix = (fix << 1) | bits_[start + i];
            uint8_t btn = 0;
            for (uint16_t i = 22; i < 24 && i < dataLen; i++) btn = (btn << 1) | bits_[start + i];
            uint64_t hop = 0;
            for (uint16_t i = 26; i < 70 && i < dataLen; i++) hop = (hop << 1) | bits_[start + i];

            if (dataLen >= V3_FRAME_BITS) {
                if ((hop >> 42) != 0) return false;
                if ((hop & 1) != 1) return false;
            }
            if (v3HopBtnExtract(hop) != btn) return false;
            if (!v3HopInvariants(hop)) return false;

            packed = ((uint64_t)(fix & 0x3FFFFF) << 42) | ((uint64_t)(btn & 0x3) << 40) |
                     ((hop >> 4) & 0xFFFFFFFFFFULL);
            serial = fix; button = btn; counter = 0;
        } else { // VariantV5
            if (preambleLen < V5_PREAMBLE_MIN || dataLen < V5_MIN_FRAME_BITS) return false;
            if (dataLen > V5_FRAME_BITS) dataLen = V5_FRAME_BITS;

            uint32_t fix = 0;
            for (uint16_t i = 0; i < 32 && i < dataLen; i++) fix = (fix << 1) | bits_[start + i];
            uint8_t btn = 0;
            for (uint16_t i = 40; i < 48 && i < dataLen; i++) btn = (btn << 1) | bits_[start + i];
            uint8_t cnt = 0;
            for (uint16_t i = 56; i < 64 && i < dataLen; i++) cnt = (cnt << 1) | bits_[start + i];
            uint32_t hop = 0;
            for (uint16_t i = 64; i < 96 && i < dataLen; i++) hop = (hop << 1) | bits_[start + i];

            if (!(btn == V5_BTN_OPEN || btn == V5_BTN_TRUNK || btn == V5_BTN_CLOSE)) return false;
            if (dataLen >= V5_FRAME_BITS) {
                if ((hop & 1) != 1) return false;
            }
            packed = ((uint64_t)fix << 32) | ((uint64_t)hop & 0xFFFFFFFF);
            serial = fix; button = btn; counter = cnt;
        }

        // Repeat gate: surface only when the identical frame is seen twice.
        if (!lastEmitValid_ || packed != lastEmitData_) {
            lastEmitValid_ = true;
            lastEmitData_ = packed;
            return false;
        }

        result_.data = packed;
        result_.dataBits = (variant_ == VariantV3) ? V3_FRAME_BITS : V5_FRAME_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.type = (variant_ == VariantV3) ? "Fiat V3" : "Fiat V5";
        result_.serial = serial;
        result_.button = button;
        result_.counter = counter;
        result_.crcValid = (variant_ == VariantV3); // V3 passes invariant check
        result_.encrypted = true;
        result_.canEmulate = false;
        return true;
    }

    bool decodeTiming(bool level, uint32_t duration) {
        uint32_t teShort = (variant_ == VariantV3) ? V3_TE_SHORT : V5_TE_SHORT;
        uint32_t teLong  = (variant_ == VariantV3) ? V3_TE_LONG  : V5_TE_LONG;
        uint32_t teDelta = (variant_ == VariantV3) ? V3_TE_DELTA : V5_TE_DELTA;
        uint16_t maxBits = (variant_ == VariantV3) ? V3_MAX_BITS : V5_MAX_BITS;
        uint32_t minFound = (variant_ == VariantV3) ? V3_MIN_FRAME_BITS : V5_MIN_FRAME_BITS;

        uint8_t timingType = 0;
        bool valid = false;
        if (DURATION_DIFF(duration, teShort) <= teDelta) {
            timingType = level ? 0 : 2; valid = true;
        } else if (DURATION_DIFF(duration, teLong) <= teDelta) {
            timingType = level ? 4 : 6; valid = true;
        }

        if (valid) {
            if (variant_ == VariantV3) {
                v3TimingCount_++;
                if (!level && !v3PreambleEnded_) {
                    v3GapSum_ += duration;
                    v3GapCount_++;
                }
                if (v3TimingCount_ > V3_MAX_TIMINGS) {
                    parserStep_ = StepReset;
                    bitCount_ = 0; manchState_ = 1; clearExtra();
                    return false;
                }
            }
            uint8_t bitValue = 0;
            if (manchDecode(&manchState_, timingType, &bitValue)) {
                if (bitCount_ < maxBits) bits_[bitCount_++] = bitValue;
                if (variant_ == VariantV3 && bitValue == 0 && !v3PreambleEnded_) {
                    v3PreambleEnded_ = true;
                }
                if (bitCount_ >= maxBits) {
                    bool found = processFrame();
                    parserStep_ = StepReset;
                    bitCount_ = 0; manchState_ = 1; clearExtra();
                    return found;
                }
            }
        } else {
            bool found = false;
            if (bitCount_ >= minFound) found = processFrame();
            parserStep_ = StepReset;
            bitCount_ = 0; manchState_ = 1; clearExtra();
            return found;
        }
        return false;
    }
};

PP_REGISTER_PROTOCOL(PPFiatV2V3V5)
