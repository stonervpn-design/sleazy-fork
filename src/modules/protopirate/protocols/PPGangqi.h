#pragma once
/**
 * @file PPGangqi.h
 * @brief GangQi alarm remote decoder/encoder (static, 34-bit PWM).
 *
 * te_short=500us, te_long=1200us, te_delta=200us, 34-bit.
 * Per bit = HIGH + LOW, complementary widths:
 *   bit0 = short HIGH + long LOW,  bit1 = long HIGH + short LOW.
 * Frame guard = LOW of ~te_long*2; the last bit is committed on the guard.
 * Ported from Valkyrie gangqi.c.
 */

#include "PPProtocol.h"

class PPGangqi : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "GangQi";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {500, 1200, 200, 34};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_long * 2) < t.te_delta * 3)) {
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
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, t.te_long * 2) < t.te_delta * 3) {
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(0);
                    }
                    if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) {
                        addBit(1);
                    }
                    bool ok = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        ok = extractData();
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    parserStep_ = StepReset;
                    if (ok) return true;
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
        uint16_t bits = r.dataBits ? r.dataBits : 34;

        pulses.push_back({-(int32_t)((uint32_t)t.te_long * 2)});  // leading guard LOW
        for (int i = (int)bits - 1; i >= 0; i--) {
            bool last = (i == 0);
            if ((r.data >> i) & 1) {        // bit1 = long HIGH + short LOW
                pulses.push_back({(int32_t)t.te_long});
                pulses.push_back({last ? -(int32_t)((uint32_t)t.te_long * 2) : -(int32_t)t.te_short});
            } else {                        // bit0 = short HIGH + long LOW
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({last ? -(int32_t)((uint32_t)t.te_long * 2) : -(int32_t)t.te_long});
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
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 34;
        result_.serial = (uint32_t)(decodeData_ & 0xFFFFFFFF);
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = true;   // upstream performs no checksum
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        result_.type = "GangQi 34bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPGangqi)
