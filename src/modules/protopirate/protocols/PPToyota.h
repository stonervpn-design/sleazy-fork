#pragma once
/**
 * @file PPToyota.h
 * @brief Toyota key fob protocol decoder (variants A/B/C).
 *
 * Variant A (Corolla): Manchester 400/800us, 68-bit (unreachable from reset).
 * Variant B (Tundra):  NRZ 200/390us after a ~1.9ms sync gap, 67-bit.
 * Variant C (Prius/Corolla Verso): PWM on the HIGH mark, 66-68 bit.
 * Frame fields: hop(32) | serial(28) | button(4). OOK/AM.
 * Decode-only (upstream encoder is an external SD plugin, "enc_toyota").
 * Ported from Valkyrie toyota.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPToyota : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Toyota";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 800, 100, 68};  // variant A const
        return t;
    }

    void reset() override {
        resetDecoder();
        smReset();
        variant_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        found_ = false;

        if(parserStep_ == StepReset) {
            if(!level) return found_;
            bool fitsB = teIsShort(duration, CB) && (duration < VARIANT_THRESH);
            bool fitsA = teIsShort(duration, CA) && (duration >= VARIANT_THRESH);
            if(fitsB) {
                variant_ = 1; teLast_ = duration; haveHigh_ = true;
                preambleCount_ = 0; parserStep_ = StepPreambleB;
            } else if(fitsA) {
                variant_ = 2; teLast_ = duration; haveHigh_ = true;
                preambleCount_ = 0; parserStep_ = StepPreambleC;
            }
            return found_;
        }

        if(variant_ == 1)      feedB(level, duration);
        else if(variant_ == 2) feedC(level, duration);
        else                   feedA(level, duration);
        return found_;
    }

private:
    struct Const { uint32_t te_short, te_long, te_delta, min_bits; };
    static constexpr Const CA = {400, 800, 100, 68};
    static constexpr Const CB = {200, 390, 60, 67};

    static constexpr uint32_t B_NRZ_MIDPOINT  = 287;
    static constexpr uint32_t B_SYNC_GAP_MIN  = 1700;
    static constexpr uint32_t B_SYNC_GAP_MAX  = 2200;
    static constexpr uint32_t B_PREAMBLE_MIN  = 10;
    static constexpr uint32_t B_DATA_PULSE_MIN = 100;
    static constexpr uint32_t B_DATA_PULSE_MAX = 500;
    static constexpr uint32_t B_BITS = 67;

    static constexpr uint32_t A_PREAMBLE_MIN = 10;
    static constexpr uint32_t A_BITS = 68;
    static constexpr uint32_t A_KIA_SYNC_MIN = 901;
    static constexpr uint32_t A_KIA_SYNC_MAX = 1600;

    static constexpr uint32_t VARIANT_THRESH = 310;

    static constexpr uint32_t C_BITS = 66;
    static constexpr uint32_t C_FRAME_BITS = 68;
    static constexpr uint32_t C_PREAMBLE_MIN = 6;
    static constexpr uint32_t C_SYNC_MIN = 1050;
    static constexpr uint32_t C_SYNC_MAX = 1500;
    static constexpr uint32_t C_HIGH_MIDPOINT = 600;
    static constexpr uint32_t C_PRE_HIGH_MIN = 200, C_PRE_HIGH_MAX = 550;
    static constexpr uint32_t C_PRE_LOW_MIN = 200, C_PRE_LOW_MAX = 650;
    static constexpr uint32_t C_DATA_HIGH_MIN = 200, C_DATA_HIGH_MAX = 1050;
    static constexpr uint32_t C_END_LOW = 1000;

    // Buttons
    static constexpr uint8_t A_BTN_LOCK = 0x08, A_BTN_UNLOCK = 0x01;
    static constexpr uint8_t B_BTN_LOCK = 0x0A, B_BTN_UNLOCK = 0x05;
    static constexpr uint8_t C_BTN_LOCK = 0x0B, C_BTN_UNLOCK = 0x0E,
                             C_BTN_TRUNK = 0x0D, C_BTN_PANIC = 0x07;

    enum {
        StepReset = 0,
        StepPreambleA, StepDataA,
        StepPreambleB, StepDataB,
        StepPreambleC, StepDataC,
    };

    uint64_t bitsLo_ = 0;
    uint8_t  bitsHi_ = 0;
    uint8_t  bitCount_ = 0;
    uint32_t teLastLocal_ = 0;       // local te_last (upstream inst->te_last)
    bool     haveHigh_ = false;
    uint16_t preambleCount_ = 0;
    uint8_t  variant_ = 0;
    uint32_t hop_ = 0;
    uint32_t serial_ = 0;
    uint8_t  button_ = 0;
    bool     found_ = false;

    static bool teIsShort(uint32_t d, const Const& c) {
        return DURATION_DIFF(d, c.te_short) < c.te_delta;
    }
    static bool teIsLong(uint32_t d, const Const& c) {
        return DURATION_DIFF(d, c.te_long) < c.te_delta;
    }

    void smReset() {
        parserStep_ = StepReset;
        teLast_ = 0;
        bitsLo_ = 0; bitsHi_ = 0; bitCount_ = 0;
        teLastLocal_ = 0;
        haveHigh_ = false;
        preambleCount_ = 0;
        hop_ = 0; serial_ = 0; button_ = 0;
    }

    void pushBit(uint8_t bit) {
        uint8_t carry = (uint8_t)(bitsLo_ >> 63) & 1;
        bitsHi_ = (bitsHi_ << 1) | carry;
        bitsLo_ = (bitsLo_ << 1) | (bit & 1);
        bitCount_++;
    }

    uint32_t extract(uint8_t offset, uint8_t length) const {
        uint32_t result = 0;
        uint8_t total = bitCount_;
        for(uint8_t i = 0; i < length; i++) {
            int8_t pos = (int8_t)(total - 1) - (int8_t)(offset + i);
            uint8_t b = 0;
            if(pos >= 64)     b = (bitsHi_ >> (pos - 64)) & 1;
            else if(pos >= 0) b = (bitsLo_ >> pos) & 1;
            result = (result << 1) | b;
        }
        return result;
    }

    static bool framePlausible(uint32_t serial, uint8_t button, uint32_t hop, uint8_t variant) {
        if(serial == 0u || serial == 0x0FFFFFFFu) return false;
        if(hop == 0u || hop == 0xFFFFFFFFu) return false;
        const uint8_t b = button & 0x0F;
        if(variant == 2u) {
            if(b != C_BTN_LOCK && b != C_BTN_UNLOCK && b != C_BTN_TRUNK && b != C_BTN_PANIC)
                return false;
        } else if(variant == 1u) {
            if(b != B_BTN_LOCK && b != B_BTN_UNLOCK && b != 0x0F && b != 0x04) return false;
        } else {
            if(b != A_BTN_LOCK && b != A_BTN_UNLOCK && b != 0x09 && b != 0x02 && b != 0x04)
                return false;
        }
        return true;
    }

    void fire(uint8_t variant) {
        const Const& c = (variant == 1) ? CB : CA;
        uint32_t minBits = (variant == 2) ? C_BITS : c.min_bits;
        if(bitCount_ < (uint8_t)minBits) return;

        hop_ = extract(0, 32);
        serial_ = extract(32, 28);
        button_ = (uint8_t)(extract(60, 4) & 0x0F);

        if(!framePlausible(serial_, button_, hop_, variant)) return;

        result_.data = ((uint64_t)hop_ << 32) | ((uint64_t)serial_ << 4) |
                       ((uint64_t)button_ & 0x0F);
        result_.data2 = (bitCount_ > 64) ? extract(64, (uint8_t)(bitCount_ - 64)) : 0;
        result_.dataBits = bitCount_;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = serial_;
        result_.button = button_;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = false;
        result_.type = (variant == 2) ? "Toyota C" : (variant == 1) ? "Toyota B" : "Toyota A";
        result_.encrypted = true;   // hop field is a rolling code
        result_.canEmulate = false;
        result_.presetName = "AM650";
        found_ = true;
    }

    // ---- Variant A (Manchester 400/800) ----
    void feedA(bool level, uint32_t duration) {
        const Const& c = CA;
        if(parserStep_ == StepPreambleA) {
            if(level) { teLastLocal_ = duration; haveHigh_ = true; return; }
            if(!haveHigh_) { smReset(); return; }
            haveHigh_ = false;
            if(duration >= A_KIA_SYNC_MIN && duration <= A_KIA_SYNC_MAX) { smReset(); return; }
            bool hs = teIsShort(teLastLocal_, c), hl = teIsLong(teLastLocal_, c);
            bool ls = teIsShort(duration, c), ll = teIsLong(duration, c);
            if(hs && ls) { preambleCount_++; return; }
            if(preambleCount_ < A_PREAMBLE_MIN) { smReset(); return; }
            if(!((hl && ls) || (hs && ll))) { smReset(); return; }
            bitsLo_ = 0; bitsHi_ = 0; bitCount_ = 0;
            if(hl && ls) pushBit(0);
            else if(hs && ll) pushBit(1);
            parserStep_ = StepDataA;
            return;
        }
        if(parserStep_ == StepDataA) {
            if(level) {
                if(teIsShort(duration, c) || teIsLong(duration, c)) {
                    teLastLocal_ = duration; haveHigh_ = true;
                } else {
                    if(bitCount_ >= (uint8_t)c.min_bits) fire(0);
                    smReset();
                }
                return;
            }
            if(!haveHigh_) return;
            haveHigh_ = false;
            bool hs = teIsShort(teLastLocal_, c), hl = teIsLong(teLastLocal_, c);
            bool ls = teIsShort(duration, c), ll = teIsLong(duration, c);
            if(hl && ls) pushBit(0);
            else if(hs && ll) pushBit(1);
            else { if(bitCount_ >= (uint8_t)c.min_bits) fire(0); smReset(); return; }
            if(bitCount_ >= A_BITS) { fire(0); smReset(); }
        }
    }

    // ---- Variant B (NRZ 200/390) ----
    void feedB(bool level, uint32_t duration) {
        const Const& c = CB;
        if(parserStep_ == StepPreambleB) {
            if(level) {
                if(teIsShort(duration, c)) { teLastLocal_ = duration; haveHigh_ = true; }
                else smReset();
                return;
            }
            if(!haveHigh_) { smReset(); return; }
            haveHigh_ = false;
            if(duration >= B_SYNC_GAP_MIN && duration <= B_SYNC_GAP_MAX) {
                if(preambleCount_ >= B_PREAMBLE_MIN) {
                    bitsLo_ = 0; bitsHi_ = 0; bitCount_ = 0; haveHigh_ = false;
                    parserStep_ = StepDataB;
                } else smReset();
                return;
            }
            if(teIsLong(duration, c)) { preambleCount_++; return; }
            smReset();
            return;
        }
        if(parserStep_ == StepDataB) {
            if(duration >= B_SYNC_GAP_MIN) {
                if(bitCount_ >= (uint8_t)c.min_bits) fire(1);
                smReset();
                return;
            }
            if(duration < B_DATA_PULSE_MIN || duration > B_DATA_PULSE_MAX) { smReset(); return; }
            uint8_t bit = (duration > B_NRZ_MIDPOINT) ? 1 : 0;
            pushBit(bit);
            if(bitCount_ >= B_BITS) { fire(1); smReset(); }
        }
    }

    // ---- Variant C (PWM on HIGH) ----
    void startDataC() {
        bitsLo_ = 0; bitsHi_ = 0; bitCount_ = 0; haveHigh_ = false;
        parserStep_ = StepDataC;
    }
    void fireC() {
        if(bitCount_ < C_BITS) return;
        hop_ = extract(0, 32);
        serial_ = extract(32, 28);
        button_ = (uint8_t)(extract(60, 4) & 0x0F);
        if(!framePlausible(serial_, button_, hop_, 2)) return;
        variant_ = 2;
        fire(2);
    }
    void feedC(bool level, uint32_t duration) {
        if(parserStep_ == StepPreambleC) {
            if(level) { teLastLocal_ = duration; haveHigh_ = true; return; }
            if(!haveHigh_) { smReset(); return; }
            haveHigh_ = false;
            if(duration >= C_SYNC_MIN && duration <= C_SYNC_MAX) {
                if(preambleCount_ >= C_PREAMBLE_MIN) startDataC();
                else smReset();
                return;
            }
            if(teLastLocal_ >= C_PRE_HIGH_MIN && teLastLocal_ <= C_PRE_HIGH_MAX &&
               duration >= C_PRE_LOW_MIN && duration <= C_PRE_LOW_MAX) {
                preambleCount_++;
                return;
            }
            smReset();
            return;
        }
        if(parserStep_ == StepDataC) {
            if(level) {
                if(duration >= C_DATA_HIGH_MIN && duration <= C_DATA_HIGH_MAX) {
                    if(bitCount_ < C_FRAME_BITS)
                        pushBit((duration > C_HIGH_MIDPOINT) ? 1 : 0);
                    haveHigh_ = true;
                    teLastLocal_ = duration;
                } else {
                    if(bitCount_ >= C_BITS) fireC();
                    smReset();
                    variant_ = 2;
                    parserStep_ = StepPreambleC;
                    teLastLocal_ = duration;
                    haveHigh_ = true;
                }
                return;
            }
            haveHigh_ = false;
            if(duration >= C_SYNC_MIN && duration <= C_SYNC_MAX) {
                if(bitCount_ >= C_BITS) fireC();
                startDataC();
                return;
            }
            if(duration > C_END_LOW) {
                if(bitCount_ >= C_BITS) fireC();
                smReset();
                variant_ = 2;
                parserStep_ = StepPreambleC;
                preambleCount_ = 0;
            }
        }
    }
};

PP_REGISTER_PROTOCOL(PPToyota)
