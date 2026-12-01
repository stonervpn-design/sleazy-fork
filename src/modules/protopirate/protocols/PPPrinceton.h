#pragma once
/**
 * @file PPPrinceton.h
 * @brief Princeton PT2262 static code decoder+encoder.
 *
 * Static PWM: te_short=390us, te_long=1170us, te_delta=300us, 24-bit.
 * Order HIGH-then-LOW per bit: bit0 = short-HIGH + long-LOW, bit1 = long-HIGH + short-LOW.
 * Requires two identical consecutive frames before reporting (upstream last_data check).
 * Ported from Valkyrie princeton.c (TE/guard_time serialize logic dropped — decode-irrelevant).
 */

#include "PPProtocol.h"

class PPPrinceton : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Princeton";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {390, 1170, 300, 24};
        return t;
    }

    void reset() override {
        resetDecoder();
        lastData_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 36) < t.te_delta * 36)) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            }
            break;

        case StepSaveDuration:
            if (level) {
                teLast_ = duration;
                parserStep_ = StepCheckDuration;
            }
            break;

        case StepCheckDuration:
            if (!level) {
                if (duration >= ((uint32_t)t.te_long * 2)) {
                    parserStep_ = StepSaveDuration;
                    if (decodeCountBit_ == t.min_count_bit) {
                        if ((lastData_ == decodeData_) && lastData_) {
                            lastData_ = decodeData_;
                            decodeData_ = 0;
                            decodeCountBit_ = 0;
                            return extractDataFrom(lastData_);
                        }
                        lastData_ = decodeData_;
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    break;
                }

                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta * 3)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 3) &&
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

    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> pulses;
        auto& t = getTiming();
        uint16_t bits = r.dataBits ? r.dataBits : 24;

        for (int i = (int)bits - 1; i >= 0; i--) {
            if ((r.data >> i) & 1) {        // bit1 = long HIGH + short LOW
                pulses.push_back({(int32_t)t.te_long});
                pulses.push_back({-(int32_t)t.te_short});
            } else {                        // bit0 = short HIGH + long LOW
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({-(int32_t)t.te_long});
            }
        }
        // Guard time (default 30 * te_short)
        pulses.push_back({-(int32_t)(t.te_short * 30)});
        return pulses;
    }

private:
    uint64_t lastData_ = 0;

    enum {
        StepReset = 0,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractDataFrom(uint64_t data) {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = data;
        result_.dataBits = 24;
        // Upstream princeton.c does no serial/button split; expose the raw code.
        result_.serial = (uint32_t)(data & 0xFFFFFF);
        result_.button = 0;
        result_.counter = 0;
        result_.encrypted = false;
        result_.canEmulate = true;
        result_.type = "PT2262 24bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPPrinceton)
