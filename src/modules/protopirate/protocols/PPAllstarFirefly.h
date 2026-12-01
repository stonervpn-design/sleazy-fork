#pragma once
/**
 * @file PPAllstarFirefly.h
 * @brief Allstar Firefly garage/gate remote decoder.
 *
 * 18-bit PWM @315 AM. te_short=600us, te_long=4000us, te_delta=300us.
 * Frame framed by a long (te_short*50 ~= 30ms) low gap. Within data:
 *   long-high + short-low  = bit 1;  short-high + long-low = bit 0.
 * The 18 bits encode 9 ternary DIP positions (P/O/N, 2 bits each).
 * Ported from Valkyrie allstar_firefly.c. Decode-only: upstream TX is an
 * external encode plugin (enc_allstar_firefly), not a simple inline encoder.
 */

#include "PPProtocol.h"

class PPAllstarFirefly : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Allstar Firefly";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {600, 4000, 300, 18};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& k = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (!level && DURATION_DIFF(duration, k.te_short * 50) < k.te_delta * 5) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepSaveDuration;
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
                if (DURATION_DIFF(teLast_, k.te_long) < k.te_delta &&
                    DURATION_DIFF(duration, k.te_short) < k.te_delta) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(teLast_, k.te_short) < k.te_delta &&
                           DURATION_DIFF(duration, k.te_long) < k.te_delta) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, k.te_short * 50) < k.te_delta * 5) {
                    if (DURATION_DIFF(teLast_, k.te_long) < k.te_delta) {
                        addBit(1);
                    } else if (DURATION_DIFF(teLast_, k.te_short) < k.te_delta) {
                        addBit(0);
                    }
                    bool found = false;
                    if (decodeCountBit_ == k.min_count_bit) {
                        found = extractData();
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    parserStep_ = StepReset;
                    if (found) return true;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;
        }
        return false;
    }

private:
    enum {
        StepReset = 0,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 18;
        result_.serial = (uint32_t)(decodeData_ & 0x3FFFF); // 18-bit DIP word
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = false;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = "Allstar Firefly 18bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPAllstarFirefly)
