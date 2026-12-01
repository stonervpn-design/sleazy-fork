#pragma once
/**
 * @file PPDoorbell32.h
 * @brief Doorbell32 (Princeton-style 1:3 PWM, 32-bit) decoder/encoder.
 *
 * te_short=515us, te_long=1545us, te_delta=200us, 32-bit.
 * Per bit = one HIGH + one LOW, complementary widths:
 *   bit0 = short HIGH + long LOW,  bit1 = long HIGH + short LOW.
 * Frame guard = LOW of ~te_short*14 (reset) / >= te_long*2 (between frames).
 * A frame is only reported when it repeats identically back-to-back.
 * Ported from Valkyrie doorbell32.c.
 */

#include "PPProtocol.h"

class PPDoorbell32 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Doorbell32";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {515, 1545, 200, 32};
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
            if ((!level) && (DURATION_DIFF(duration, t.te_short * GUARD_TE) <
                             t.te_delta * GUARD_TE / 2)) {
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
                if (duration >= ((uint32_t)t.te_long * 2)) {
                    // guard reached: frame ends here
                    bool report = false;
                    if ((decodeCountBit_ == t.min_count_bit) &&
                        (lastData_ == decodeData_) && lastData_) {
                        report = true;
                    }
                    lastData_ = decodeData_;
                    if (report) {
                        bool ok = extractData();
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                        parserStep_ = StepSaveDuration;
                        return ok;
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    parserStep_ = StepSaveDuration;
                    break;
                }
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 2) &&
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
        uint16_t bits = r.dataBits ? r.dataBits : 32;

        // Leading guard LOW
        pulses.push_back({-(int32_t)(t.te_short * GUARD_TE)});
        for (int i = (int)bits - 1; i >= 0; i--) {
            if ((r.data >> i) & 1) {      // bit1 = long HIGH + short LOW
                pulses.push_back({(int32_t)t.te_long});
                pulses.push_back({-(int32_t)t.te_short});
            } else {                      // bit0 = short HIGH + long LOW
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({-(int32_t)t.te_long});
            }
        }
        // Trailing guard LOW (frame terminator)
        pulses.push_back({-(int32_t)((uint32_t)t.te_long * 2)});
        return pulses;
    }

private:
    static constexpr uint32_t GUARD_TE = 14;
    uint64_t lastData_ = 0;

    enum {
        StepReset = 0,
        StepSaveDuration,
        StepCheckDuration,
    };

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 32;
        result_.serial = (uint32_t)decodeData_;
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = true;   // validated by double-reception, not a checksum
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        result_.type = "Doorbell32";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPDoorbell32)
