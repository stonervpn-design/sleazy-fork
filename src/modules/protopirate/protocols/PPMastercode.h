#pragma once
/**
 * @file PPMastercode.h
 * @brief Mastercode 36-bit DIP fixed-code decoder/encoder.
 *
 * PWM: te_short=1072us, te_long=2145us, te_delta=150, 36-bit.
 * bit = HIGH then LOW; final bit captured on the inter-frame gap (te_short*15).
 * Ported faithfully from Valkyrie subghz mastercode.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPMastercode : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Mastercode";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {1072, 2145, 150, 36};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 15) < t.te_delta * 15)) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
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
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta * 8)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 8) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, t.te_short * 15) < t.te_delta * 15) {
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(0);
                    } else if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 8) {
                        addBit(1);
                    } else {
                        parserStep_ = StepReset;
                        break;
                    }

                    bool found = (decodeCountBit_ == t.min_count_bit);
                    if (found) {
                        extractData();
                    }
                    parserStep_ = StepSaveDuration;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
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

    // TX reconstructed as the inverse of the decode FSM (bit = HIGH then LOW).
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> pulses;
        auto& t = getTiming();
        pulses.push_back({-(int32_t)(t.te_short * 15)});  // guard
        for (int i = 35; i >= 0; i--) {
            bool bit = (r.data >> i) & 1;
            pulses.push_back({(int32_t)(bit ? t.te_long : t.te_short)});  // HIGH
            if (i == 0) {
                pulses.push_back({-(int32_t)(t.te_short * 15)});          // terminating gap
            } else {
                pulses.push_back({-(int32_t)(bit ? t.te_short : t.te_long)});  // LOW
            }
        }
        return pulses;
    }

private:
    enum { StepReset = 0, StepSaveDuration, StepCheckDuration };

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

PP_REGISTER_PROTOCOL(PPMastercode)
