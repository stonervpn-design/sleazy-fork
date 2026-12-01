#pragma once
/**
 * @file PPFeron.h
 * @brief Feron remote decoder/encoder.
 *
 * PWM/OOK: te_short=350us, te_long=750us, 32-bit. Static code.
 * serial = data >> 16 (per upstream check_remote_controller).
 * Ported from Valkyrie feron.c (+ enc_feron.c).
 */

#include "PPProtocol.h"

class PPFeron : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Feron";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {350, 750, 150, 32};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_long * 6) < t.te_delta * 4)) {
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
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (
                    DURATION_DIFF(duration, (uint32_t)(t.te_short + 150)) < t.te_delta) {
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(0);
                    }
                    if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) {
                        addBit(1);
                    }

                    bool found = (decodeCountBit_ == t.min_count_bit);
                    if (found) {
                        bool r = extractData();
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                        parserStep_ = StepReset;
                        return r;
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    parserStep_ = StepReset;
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
        uint16_t bits = r.dataBits ? r.dataBits : 32;

        for (int i = bits; i > 0; i--) {
            if ((r.data >> (i - 1)) & 1) {
                pulses.push_back({(int32_t)t.te_long});
                if (i == 1) {
                    pulses.push_back({-(int32_t)(t.te_short + 150)});
                    pulses.push_back({(int32_t)(t.te_short + 150)});
                    pulses.push_back({-(int32_t)(t.te_long * 6)});
                } else {
                    pulses.push_back({-(int32_t)t.te_short});
                }
            } else {
                pulses.push_back({(int32_t)t.te_short});
                if (i == 1) {
                    pulses.push_back({-(int32_t)(t.te_short + 150)});
                    pulses.push_back({(int32_t)(t.te_short + 150)});
                    pulses.push_back({-(int32_t)(t.te_long * 6)});
                } else {
                    pulses.push_back({-(int32_t)t.te_long});
                }
            }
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
        result_.serial = (uint32_t)(decodeData_ >> 16);
        result_.encrypted = false;
        result_.canEmulate = true;
        parserStep_ = StepReset;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPFeron)
