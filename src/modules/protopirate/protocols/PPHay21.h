#pragma once
/**
 * @file PPHay21.h
 * @brief Hay21 remote decoder/encoder (21-bit PWM).
 *
 * te_short=300us, te_long=700us, te_delta=150us, 21-bit.
 * Per bit = HIGH + LOW, complementary widths:
 *   bit1 = long HIGH + short LOW,  bit0 = short HIGH + long LOW.
 * Frame guard = LOW of ~te_long*6; the last bit is committed on the guard.
 * Upstream marks this protocol "dynamic" but the decoder treats it as a
 * fixed code; generatePulseData() re-emits the captured frame verbatim
 * (equivalent to upstream's raw-replay path). Ported from Valkyrie hay21.c.
 */

#include "PPProtocol.h"

class PPHay21 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Hay21";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {300, 700, 150, 21};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_long * 6) < t.te_delta * 3)) {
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
                if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_long) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(duration, t.te_long * 6) < t.te_delta * 2) {
                    if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta) {
                        addBit(1);
                    }
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(0);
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
        uint16_t bits = r.dataBits ? r.dataBits : 21;

        pulses.push_back({-(int32_t)((uint32_t)t.te_long * 6)});  // leading guard LOW
        for (int i = (int)bits - 1; i >= 0; i--) {
            bool last = (i == 0);
            if ((r.data >> i) & 1) {        // bit1 = long HIGH + short LOW
                pulses.push_back({(int32_t)t.te_long});
                pulses.push_back({last ? -(int32_t)((uint32_t)t.te_long * 6) : -(int32_t)t.te_short});
            } else {                        // bit0 = short HIGH + long LOW
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({last ? -(int32_t)((uint32_t)t.te_long * 6) : -(int32_t)t.te_long});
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
        result_.dataBits = 21;
        result_.serial = (uint32_t)(decodeData_ & 0x1FFFFF);
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = true;   // upstream performs no checksum
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        result_.type = "Hay21 21bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPHay21)
