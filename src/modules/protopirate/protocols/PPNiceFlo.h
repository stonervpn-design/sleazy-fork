#pragma once
/**
 * @file PPNiceFlo.h
 * @brief Nice FLO fixed-code gate remote decoder/encoder.
 *
 * PWM: te_short=700us, te_long=1400us, te_delta=200, 12..24 bit (min 12).
 * Static fixed code (no serial/button split upstream).
 * Ported faithfully from Valkyrie subghz nice_flo.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPNiceFlo : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Nice FLO";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {700, 1400, 200, 12};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 36) < t.te_delta * 36)) {
                parserStep_ = StepFoundStartBit;
            }
            break;

        case StepFoundStartBit:
            if (!level) {
                break;
            } else if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (duration >= (t.te_short * 4)) {
                    parserStep_ = StepFoundStartBit;
                    if (decodeCountBit_ >= t.min_count_bit) {
                        return extractData();
                    }
                    break;
                }
                teLast_ = duration;
                parserStep_ = StepCheckDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (level) {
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
            break;
        }
        return false;
    }

    // TX reconstructed as the inverse of the decode FSM (bit = LOW then HIGH).
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> pulses;
        auto& t = getTiming();
        uint16_t bits = r.dataBits ? r.dataBits : (uint16_t)t.min_count_bit;

        pulses.push_back({-(int32_t)(t.te_short * 36)});  // guard
        pulses.push_back({(int32_t)t.te_short});          // start bit (HIGH short)
        for (int i = (int)bits - 1; i >= 0; i--) {
            if ((r.data >> i) & 1) {                       // bit 1: LOW long, HIGH short
                pulses.push_back({-(int32_t)t.te_long});
                pulses.push_back({(int32_t)t.te_short});
            } else {                                       // bit 0: LOW short, HIGH long
                pulses.push_back({-(int32_t)t.te_short});
                pulses.push_back({(int32_t)t.te_long});
            }
        }
        pulses.push_back({-(int32_t)(t.te_short * 4)});   // end gap
        return pulses;
    }

private:
    enum { StepReset = 0, StepFoundStartBit, StepSaveDuration, StepCheckDuration };

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = 0;
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = false;
        result_.encrypted = false;
        result_.canEmulate = true;
        result_.type = nullptr;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPNiceFlo)
