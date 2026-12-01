#pragma once
/**
 * @file PPKeyfinder2.h
 * @brief KeyFinder2 remote decoder (decode-only).
 *
 * Two symbol scales. Frame = btn(3 wide bits) | 10011 | btn(3 narrow bits),
 * frames repeat back-to-back with no gap.
 *   Wide bits : short=1500us, long=2500us, delta=350us (3-bit header).
 *   Narrow    : te_short=350us, te_long=1020us, te_delta=150us (8 data bits).
 * A bit is encoded as (short HIGH, long LOW)=1 / (long HIGH, short LOW)=0 in
 * both scales. 11 bits total; emitted only when the middle constant (0x13) and
 * the repeated 3-bit button code both validate. Upstream TX is an external
 * encode_plugin ("enc_keyfinder2") not present here, so TX is not ported —
 * decode-only. Ported faithfully from Valkyrie keyfinder2.c.
 */

#include "PPProtocol.h"

class PPKeyfinder2 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "KeyFinder2";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {350, 1020, 150, 11};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (level &&
                ((DURATION_DIFF(duration, WIDE_SHORT) < WIDE_DELTA) ||
                 (DURATION_DIFF(duration, WIDE_LONG) < WIDE_DELTA))) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                teLast_ = duration;
                parserStep_ = StepCheckWide;
            }
            break;

        case StepSaveWide:
            if (level) {
                teLast_ = duration;
                parserStep_ = StepCheckWide;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckWide:
            if (!level) {
                if ((DURATION_DIFF(teLast_, WIDE_SHORT) < WIDE_DELTA) &&
                    (DURATION_DIFF(duration, WIDE_LONG) < WIDE_DELTA)) {
                    addBit(1);
                } else if ((DURATION_DIFF(teLast_, WIDE_LONG) < WIDE_DELTA) &&
                           (DURATION_DIFF(duration, WIDE_SHORT) < WIDE_DELTA)) {
                    addBit(0);
                } else {
                    parserStep_ = StepReset;
                    break;
                }
                parserStep_ = (decodeCountBit_ == HEADER_BITS) ? StepSaveDuration : StepSaveWide;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (level) {
                teLast_ = duration;
                parserStep_ = StepCheckDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (!level) {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(1);
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(0);
                } else {
                    parserStep_ = StepReset;
                    break;
                }

                if (decodeCountBit_ == t.min_count_bit) {
                    // Validate frame: btn(3) | 10011 | btn(3)
                    uint16_t v = (uint16_t)(decodeData_ & 0x7FF);
                    uint8_t btn_hi = (v >> 8) & 0x7;
                    uint8_t mid = (v >> 3) & 0x1F;
                    uint8_t btn_lo = v & 0x7;
                    bool found = false;
                    if (mid == 0x13 && btn_hi == btn_lo) {
                        found = extractData(btn_lo);
                    }
                    parserStep_ = StepReset;
                    if (found) return true;
                } else {
                    parserStep_ = StepSaveDuration;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;
        }
        return false;
    }

private:
    static constexpr uint32_t WIDE_SHORT = 1500;
    static constexpr uint32_t WIDE_LONG  = 2500;
    static constexpr uint32_t WIDE_DELTA = 350;
    static constexpr uint32_t HEADER_BITS = 3;

    enum {
        StepReset = 0,
        StepSaveWide,
        StepCheckWide,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData(uint8_t btn) {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_ & 0x7FF;
        result_.dataBits = 11;
        result_.serial = 0;
        result_.button = btn;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPKeyfinder2)
