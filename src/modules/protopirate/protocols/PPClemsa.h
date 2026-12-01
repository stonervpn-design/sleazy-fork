#pragma once
/**
 * @file PPClemsa.h
 * @brief Clemsa remote decoder/encoder.
 *
 * PWM/OOK: te_short=385us, te_long=2695us, 18-bit. Static code.
 * Ported from Valkyrie clemsa.c (+ enc_clemsa.c).
 */

#include "PPProtocol.h"

class PPClemsa : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Clemsa";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {385, 2695, 150, 18};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 51) < t.te_delta * 25)) {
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
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta * 3)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 3) &&
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, t.te_short * 51) < t.te_delta * 25) {
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(0);
                    } else if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 3) {
                        addBit(1);
                    } else {
                        parserStep_ = StepReset;
                    }

                    bool found = (decodeCountBit_ == t.min_count_bit);
                    if (found) {
                        bool r = extractData();
                        parserStep_ = StepSaveDuration;
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                        return r;
                    }
                    parserStep_ = StepSaveDuration;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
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
        uint16_t bits = r.dataBits ? r.dataBits : 18;

        for (int i = bits; i > 1; i--) {
            if ((r.data >> (i - 1)) & 1) {
                pulses.push_back({(int32_t)t.te_long});
                pulses.push_back({-(int32_t)t.te_short});
            } else {
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({-(int32_t)t.te_long});
            }
        }
        if (r.data & 1) {
            pulses.push_back({(int32_t)t.te_long});
            pulses.push_back({-(int32_t)(t.te_short + t.te_long * 7)});
        } else {
            pulses.push_back({(int32_t)t.te_short});
            pulses.push_back({-(int32_t)(t.te_long + t.te_long * 7)});
        }
        return pulses;
    }

private:
    enum {
        StepReset = 0,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.protocolName = PROTOCOL_NAME;
        result_.encrypted = false;
        result_.canEmulate = true;
        parserStep_ = StepReset;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPClemsa)
