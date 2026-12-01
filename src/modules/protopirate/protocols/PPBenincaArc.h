#pragma once
/**
 * @file PPBenincaArc.h
 * @brief Beninca ARC rolling-code gate remote decoder (decode-only).
 *
 * PWM: te_short=300us, te_long=600us, te_delta=155us, 128-bit frame.
 * After a long idle gap (~te_long*16) the decoder reads 128 PWM bits:
 *   bit 1 = short HIGH + long LOW, bit 0 = long HIGH + short LOW. The first 64
 * bits are captured as `data`, the next 64 as `data2` (matching upstream's
 * generic.data / generic.data_2 split at 64 and 128).
 * The payload is AES-128-ECB encrypted (bit-reversed per byte) with a key
 * derived from a keystore manufacturer key, but upstream performs that AES only
 * in its encoder (create_data) — the decoder recovers no serial/counter, and PP
 * has no AES primitive — so this is a faithful CAPTURE-ONLY decode. Upstream TX
 * is an external encode_plugin (enc_beninca_arc), so TX is NOT ported.
 * Ported from Valkyrie beninca_arc.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPBenincaArc : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Beninca ARC";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {300, 600, 155, 128};
        return t;
    }

    void reset() override {
        resetDecoder();
        firstHalf_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepStart:
            if ((!level) &&
                DURATION_DIFF(duration, t.te_long * 16) < t.te_delta * 15) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                firstHalf_ = 0;
                parserStep_ = StepHighLevel;
            }
            break;

        case StepHighLevel:
            if (level) {
                teLast_ = duration;
                parserStep_ = StepLowLevel;

                if ((decodeCountBit_ == (t.min_count_bit / 2)) &&
                    (decodeData_ != 0)) {
                    firstHalf_ = decodeData_;
                    decodeData_ = 0;
                } else if (decodeCountBit_ == t.min_count_bit) {
                    uint64_t secondHalf = decodeData_;
                    bool found = extractData(firstHalf_, secondHalf);
                    parserStep_ = StepStart;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    firstHalf_ = 0;
                    if (found) return true;
                }
            } else {
                parserStep_ = StepStart;
            }
            break;

        case StepLowLevel:
            if (!level) {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepHighLevel;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepHighLevel;
                } else {
                    parserStep_ = StepStart;
                }
            } else {
                parserStep_ = StepStart;
            }
            break;
        }
        return false;
    }

private:
    uint64_t firstHalf_ = 0;

    enum {
        StepStart = 0,
        StepHighLevel,
        StepLowLevel,
    };

    bool extractData(uint64_t hi, uint64_t lo) {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = hi;
        result_.data2 = lo;
        result_.dataBits = 128;
        result_.serial = 0;   // AES payload — not recoverable on decode
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPBenincaArc)
