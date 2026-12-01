#pragma once
/**
 * @file PPMercedesV1.h
 * @brief Mercedes V1 key fob decoder/encoder (rolling code).
 *
 * 2-FSK (FM). Chip time Te=50µs (1T=25..79µs, 2T=80..140µs). Each logical bit
 * is a Manchester chip pair: (1,0)=1, (0,1)=0. A long "true" preamble precedes
 * 122 payload bits (hi:64 + lo:64, only 122 used). A frame whose bit 0 is 0 is
 * stored inverted (hi=~hi, lo^=0xFFFFFFFFFFFFFFC0). Fields are read by bit
 * position; the 54-bit hop (bits 67..120) is encrypted (kept verbatim).
 * TX = faithful port of the inline upstream encoder (air bit = !stored bit).
 * Ported from Valkyrie mercedes_v1.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPMercedesV1 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Mercedes V1";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_US, TE_US * 2, 15, 122};
        return t;
    }

    void reset() override {
        resetDecoder();
        resetSoft();
    }

    bool feed(bool level, uint32_t duration) override {
        frameFound_ = false;

        if (duration >= GAP_US) { resetSoft(); return false; }

        const uint8_t n = chips(duration);
        if (n == 0) {
            if (parserStep_ != StepReset) resetSoft();
            return false;
        }

        switch (parserStep_) {
        case StepReset:
            if (level && n == 1) {
                preambleCount_ = 0;
                parserStep_ = StepPreambleLow;
            } else if (!level && n == 1) {
                preambleCount_ = 0;
                parserStep_ = StepPreambleHigh;
            }
            break;

        case StepPreambleLow:
            if (!level && n == 1) {
                preambleCount_++;
                parserStep_ = StepPreambleHigh;
            } else if (!level && n == 2 && preambleCount_ >= PREAMBLE_MIN) {
                enterData(false);
            } else {
                resetSoft();
            }
            break;

        case StepPreambleHigh:
            if (level && n == 1) {
                parserStep_ = StepPreambleLow;
            } else if (level && n == 2 && preambleCount_ >= PREAMBLE_MIN) {
                enterData(true);
            } else {
                resetSoft();
            }
            break;

        case StepData:
            for (uint8_t i = 0; i < n; i++) {
                if (parserStep_ != StepData) break;
                addChip(level);
            }
            break;

        default:
            resetSoft();
            break;
        }

        return frameFound_;
    }

    // Faithful port of the inline upstream encoder (emit_burst): 561 "true"
    // preamble bits then 122 payload bits where the air bit is the inverse of
    // the stored bit. Consecutive same-level chips merged. Trailing repeat gap.
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> out;
        auto emitBit = [&](bool bitValue) {
            if (bitValue) { push(out, true, TE_US);  push(out, false, TE_US); }
            else          { push(out, false, TE_US); push(out, true, TE_US); }
        };
        for (uint16_t n = 0; n < PREAMBLE_TX_BITS; n++) emitBit(true);
        for (uint8_t b = 0; b < PAYLOAD_BITS; b++)
            emitBit(!getBit(r.data, r.data2, b));   // air bit = !stored bit
        push(out, false, REPEAT_GAP_US);
        return out;
    }

private:
    static constexpr uint32_t TE_US            = 50;
    static constexpr uint32_t TE1_MIN          = 25;
    static constexpr uint32_t TE1_MAX          = 79;
    static constexpr uint32_t TE2_MIN          = 80;
    static constexpr uint32_t TE2_MAX          = 140;
    static constexpr uint32_t GAP_US           = 280;
    static constexpr uint16_t PREAMBLE_MIN     = 32;
    static constexpr uint8_t  PAYLOAD_BITS     = 122;
    static constexpr uint32_t CNT_MASK         = 0x3FF;
    static constexpr uint64_t HOP_MASK         = 0x3FFFFFFFFFFFFFULL;
    static constexpr uint16_t PREAMBLE_TX_BITS = 561;
    static constexpr uint32_t REPEAT_GAP_US    = 50000;
    static constexpr uint64_t LO_INVERT_MASK   = 0xFFFFFFFFFFFFFFC0ULL;

    enum {
        StepReset = 0,
        StepPreambleLow,
        StepPreambleHigh,
        StepData,
    };

    uint64_t hi_ = 0, lo_ = 0;
    uint16_t preambleCount_ = 0;
    int8_t   pairChip_ = -1;
    uint8_t  nbits_ = 0;
    bool     frameFound_ = false;

    static bool is1t(uint32_t d) { return d >= TE1_MIN && d <= TE1_MAX; }
    static bool is2t(uint32_t d) { return d >= TE2_MIN && d <= TE2_MAX; }
    static uint8_t chips(uint32_t d) { return is1t(d) ? 1 : (is2t(d) ? 2 : 0); }

    static void push(std::vector<PPPulse>& v, bool level, uint32_t us) {
        int32_t val = level ? (int32_t)us : -(int32_t)us;
        if (!v.empty() && ((v.back().duration > 0) == level))
            v.back().duration += val;
        else
            v.push_back({val});
    }

    static bool getBit(uint64_t hi, uint64_t lo, uint8_t i) {
        if (i < 64) return (hi >> (63 - i)) & 1U;
        return (lo >> (63 - (i - 64))) & 1U;
    }
    static void setBit(uint64_t& hi, uint64_t& lo, uint8_t i, bool value) {
        if (i < 64) {
            uint64_t mask = 1ULL << (63 - i);
            if (value) hi |= mask; else hi &= ~mask;
        } else {
            uint64_t mask = 1ULL << (63 - (i - 64));
            if (value) lo |= mask; else lo &= ~mask;
        }
    }
    static uint16_t bits(uint64_t hi, uint64_t lo, uint8_t start, uint8_t len) {
        uint16_t v = 0;
        for (uint8_t i = 0; i < len; i++)
            v = (uint16_t)((v << 1) | (getBit(hi, lo, (uint8_t)(start + i)) ? 1U : 0U));
        return v;
    }
    static void invert(uint64_t& hi, uint64_t& lo) {
        hi = ~hi;
        lo ^= LO_INVERT_MASK;
    }
    static uint32_t getCounter(uint64_t hi, uint64_t lo) {
        uint32_t cnt = getBit(hi, lo, 48) ? 0x200 : 0;
        if (getBit(hi, lo, 49)) cnt |= 0x100;
        for (uint8_t k = 0; k < 8; k++)
            if (getBit(hi, lo, (uint8_t)(57 + k))) cnt |= (1u << k);
        return cnt & CNT_MASK;
    }
    static bool fieldsValid(uint64_t hi, uint64_t lo) {
        bool btn = getBit(hi, lo, 1);
        bool counterState = getBit(hi, lo, 2);
        if (!getBit(hi, lo, 0)) return false;
        if (getBit(hi, lo, 3) != !(btn ^ counterState)) return false;
        if (!getBit(hi, lo, 121)) return false;
        return true;
    }
    static bool toStorage(uint64_t& hi, uint64_t& lo) {
        if (!getBit(hi, lo, 0)) invert(hi, lo);
        return fieldsValid(hi, lo);
    }

    static const char* btnName(uint8_t btn) { return btn ? "Unlock" : "Lock"; }

    void resetSoft() {
        parserStep_ = StepReset;
        decodeData_ = 0;
        decodeCountBit_ = 0;
        hi_ = 0;
        lo_ = 0;
        preambleCount_ = 0;
        pairChip_ = -1;
        nbits_ = 0;
    }

    void parseFields() {
        uint64_t hi = result_.data, lo = result_.data2;
        result_.serial = ((uint32_t)bits(hi, lo, 16, 16) << 16) | bits(hi, lo, 32, 16);
        result_.button = getBit(hi, lo, 1) ? 1 : 0;
        result_.counter = getCounter(hi, lo);
        uint64_t hop = 0;
        for (uint8_t i = 67; i <= 120; i++)
            hop = (hop << 1) | (getBit(hi, lo, i) ? 1ULL : 0ULL);
        (void)hop;   // 54-bit hop, kept implicitly (encrypted, not re-split)
        result_.dataBits = PAYLOAD_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.type = btnName(result_.button);
        result_.encrypted = true;
        result_.canEmulate = true;
        result_.presetName = "FM476";   // upstream flag = FM (2-FSK)
    }

    void populate(uint64_t hi, uint64_t lo) {
        result_.data = hi;
        result_.data2 = lo;
        parseFields();
        frameFound_ = true;
    }

    void resyncRejectedFrame() {
        bool last = getBit(hi_, lo_, PAYLOAD_BITS - 1);
        uint16_t run = 0;
        for (uint8_t i = PAYLOAD_BITS; i > 0; i--) {
            if (getBit(hi_, lo_, (uint8_t)(i - 1)) != last) break;
            run++;
        }
        resetSoft();
        if (run >= PREAMBLE_MIN) {
            preambleCount_ = run;
            parserStep_ = last ? StepPreambleHigh : StepPreambleLow;
        }
    }

    void tryCallback() {
        if (nbits_ != PAYLOAD_BITS) { resetSoft(); return; }
        uint64_t hi = hi_, lo = lo_;
        if (!toStorage(hi, lo)) {
            hi = hi_; lo = lo_;
            invert(hi, lo);
            if (!toStorage(hi, lo)) { resyncRejectedFrame(); return; }
        }
        populate(hi, lo);
        resetSoft();
    }

    void addLogicalBit(bool bit) {
        if (nbits_ >= PAYLOAD_BITS) return;
        setBit(hi_, lo_, nbits_, bit);
        nbits_++;
        decodeCountBit_ = nbits_;
        if (nbits_ == PAYLOAD_BITS) tryCallback();
    }

    void addChip(bool chip) {
        if (pairChip_ < 0) { pairChip_ = chip ? 1 : 0; return; }
        uint8_t first = (uint8_t)pairChip_;
        uint8_t second = chip ? 1 : 0;
        pairChip_ = -1;
        if (first == 1 && second == 0) addLogicalBit(true);
        else if (first == 0 && second == 1) addLogicalBit(false);
        else resetSoft();
    }

    void enterData(bool level) {
        parserStep_ = StepData;
        hi_ = 0;
        lo_ = 0;
        nbits_ = 0;
        decodeCountBit_ = 0;
        pairChip_ = level ? 1 : 0;
    }
};

PP_REGISTER_PROTOCOL(PPMercedesV1)
