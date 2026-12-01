#pragma once
/**
 * @file PPNiceFlorS.h
 * @brief Nice FloR-S / Nice One / Nice O-Code rolling-code decoder (decode-only).
 *
 * PWM: te_short=500us, te_long=1000us, te_delta=300us; min 52 bits.
 * Frame = a long LOW gap (~te_short*38), a te_short*3 HIGH header, a te_short*3
 * LOW, then Manchester-style PWM bits terminated by a te_short*3 HIGH:
 *   bit 0 = te_short LOW + te_long HIGH-decision pair,
 *   bit 1 = te_long  LOW + te_short HIGH-decision pair.
 * Valid lengths: 52 (FloR-S), 72 (Nice One), 112 (Nice O-Code long). The first
 * 52 bits are captured into `data`, the remaining bits into `data2`.
 *
 * Serial / counter recovery requires the Nice "rainbow table" (the nice_o
 * k-table the FloR-S cipher is seeded with) which is not present in pp, so this
 * faithful decode-only port exposes the raw captured words and length and sets
 * encrypted=true. The upstream held-frame de-duplication / O-Code fresh-run
 * heuristic only gates *when* a repeat emits; this port emits each complete
 * valid frame. Upstream TX is an external host encode_plugin (enc_nice_flor_s),
 * so TX is NOT ported. Ported from Valkyrie nice_flor_s.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPNiceFlorS : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Nice FloR-S";

    static constexpr uint16_t NICE_ONE_COUNT_BIT    = 72;
    static constexpr uint16_t NICE_O_LONG_COUNT_BIT = 112;

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {500, 1000, 300, 52};
        return t;
    }

    void reset() override {
        resetDecoder();
        word2_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (!level &&
                DURATION_DIFF(duration, t.te_short * 38) < t.te_delta * 38) {
                parserStep_ = StepCheckHeader;
            }
            break;

        case StepCheckHeader:
            if (level && DURATION_DIFF(duration, t.te_short * 3) < t.te_delta * 3) {
                parserStep_ = StepFoundHeader;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepFoundHeader:
            if (!level && DURATION_DIFF(duration, t.te_short * 3) < t.te_delta * 3) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                word2_ = 0;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (level) {
                if (DURATION_DIFF(duration, t.te_short * 3) < t.te_delta) {
                    // Frame terminator.
                    parserStep_ = StepReset;
                    if ((decodeCountBit_ == t.min_count_bit) ||
                        (decodeCountBit_ == NICE_ONE_COUNT_BIT) ||
                        (decodeCountBit_ == NICE_O_LONG_COUNT_BIT)) {
                        // data = first-52 snapshot (word2_), data2 = trailing bits.
                        uint64_t first52 = word2_;
                        uint64_t trailing = decodeData_;
                        return extractData(first52, trailing, decodeCountBit_);
                    }
                } else {
                    teLast_ = duration;
                    parserStep_ = StepCheckDuration;
                }
            }
            break;

        case StepCheckDuration:
            if (!level) {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                parserStep_ = StepReset;
            }
            // Snapshot the first 52 bits, then keep accumulating the remainder.
            if (decodeCountBit_ == t.min_count_bit) {
                word2_ = decodeData_;
                decodeData_ = 0;
            }
            break;
        }
        return false;
    }

private:
    uint64_t word2_ = 0;  // first-52-bit snapshot

    enum {
        StepReset = 0,
        StepCheckHeader,
        StepFoundHeader,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData(uint64_t first52, uint64_t trailing, uint32_t countBit) {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = first52;
        result_.data2 = trailing;
        result_.dataBits = (uint16_t)countBit;
        result_.encrypted = true;
        result_.canEmulate = false;
        if (countBit == NICE_O_LONG_COUNT_BIT) result_.type = "Nice O-Code";
        else if (countBit == NICE_ONE_COUNT_BIT) result_.type = "Nice One";
        else result_.type = "Nice FloR-S";
        // serial/counter require the Nice rainbow table (absent in pp).
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPNiceFlorS)
