#pragma once
/**
 * @file PPTreadmill37.h
 * @brief Treadmill (37-bit) remote decoder.
 *
 * 37-bit PWM @433.92 AM. te_short=300us, te_long=900us, te_delta=150us.
 * Frame framed by a ~te_short*20 (6ms) low gap. Within data:
 *   short-high + long-low = bit 0;  long-high + short-low = bit 1.
 * Ported from Valkyrie treadmill37.c. Decode-only: upstream TX is an external
 * encode plugin (enc_treadmill37), not a simple inline encoder.
 */

#include "PPProtocol.h"

class PPTreadmill37 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Treadmill37";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {300, 900, 150, 37};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& k = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (!level && DURATION_DIFF(duration, k.te_short * 20) < k.te_delta * 4) {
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
                if (DURATION_DIFF(teLast_, k.te_short) < k.te_delta &&
                    DURATION_DIFF(duration, k.te_long) < k.te_delta) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(teLast_, k.te_long) < k.te_delta &&
                           DURATION_DIFF(duration, k.te_short) < k.te_delta) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, k.te_short * 20) < k.te_delta * 4) {
                    if (DURATION_DIFF(teLast_, k.te_short) < k.te_delta) {
                        addBit(0);
                    }
                    if (DURATION_DIFF(teLast_, k.te_long) < k.te_delta) {
                        addBit(1);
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
        result_.dataBits = 37;
        result_.serial = (uint32_t)decodeData_; // low 32 bits of the 37-bit code
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = false;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = "Treadmill37 37bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPTreadmill37)
