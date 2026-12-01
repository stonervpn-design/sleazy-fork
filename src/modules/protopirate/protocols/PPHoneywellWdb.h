#pragma once
/**
 * @file PPHoneywellWdb.h
 * @brief Honeywell wireless doorbell (WDB) decoder/encoder (48-bit PWM).
 *
 * te_short=160us, te_long=320us, te_delta=60us, 48-bit.
 * Per bit = HIGH + LOW, complementary widths:
 *   bit0 = short HIGH + long LOW,  bit1 = long HIGH + short LOW.
 * Frame opens with a ~te_short*3 LOW guard and closes with a ~te_short*3
 * HIGH marker; the trailing LSB is an even-parity bit over the other 47.
 * Ported from Valkyrie honeywell_wdb.c (name "Honeywell").
 */

#include "PPProtocol.h"

class PPHoneywellWdb : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Honeywell";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {160, 320, 60, 48};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 3) < t.te_delta)) {
                decodeCountBit_ = 0;
                decodeData_ = 0;
                parserStep_ = StepSaveDuration;
            }
            break;

        case StepSaveDuration:
            if (level) {
                if (DURATION_DIFF(duration, t.te_short * 3) < t.te_delta) {
                    bool ok = false;
                    if ((decodeCountBit_ == t.min_count_bit) &&
                        ((decodeData_ & 0x01) ==
                         getParity(decodeData_ >> 1, (uint8_t)(t.min_count_bit - 1)))) {
                        ok = extractData();
                    }
                    parserStep_ = StepReset;
                    if (ok) return true;
                    break;
                }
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
        uint16_t bits = r.dataBits ? r.dataBits : 48;

        pulses.push_back({-(int32_t)(t.te_short * 3)});  // leading guard LOW
        for (int i = (int)bits - 1; i >= 0; i--) {
            if ((r.data >> i) & 1) {        // bit1 = long HIGH + short LOW
                pulses.push_back({(int32_t)t.te_long});
                pulses.push_back({-(int32_t)t.te_short});
            } else {                        // bit0 = short HIGH + long LOW
                pulses.push_back({(int32_t)t.te_short});
                pulses.push_back({-(int32_t)t.te_long});
            }
        }
        pulses.push_back({(int32_t)(t.te_short * 3)});   // closing HIGH marker
        return pulses;
    }

private:
    enum {
        StepReset = 0,
        StepFoundStartBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    // Port of subghz_protocol_blocks_get_parity()
    static uint8_t getParity(uint64_t key, uint8_t bitCount) {
        uint8_t parity = 0;
        for (uint8_t i = 0; i < bitCount; i++) {
            parity += (uint8_t)((key >> i) & 1);
        }
        return parity & 0x01;
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 48;
        result_.serial = (uint32_t)(decodeData_ & 0xFFFFFFFF);
        result_.button = 0;
        result_.counter = 0;
        result_.crc = (uint8_t)(decodeData_ & 0x01);
        result_.crcValid = true;   // only reached after parity match
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        result_.type = "Honeywell WDB 48bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPHoneywellWdb)
