#pragma once
/**
 * @file PPMagellan.h
 * @brief Magellan sensor decoder (decode-only).
 *
 * PWM: te_short=200us, te_long=400us, te_delta=100us, 32-bit.
 * Long short/short preamble train (>10 pairs) then a sync, 32 data bits
 * (short+long=1 / long+short=0), terminated by a long (>=te_long*3) gap.
 * 8-bit CRC (poly 0x31, init 0x00) over the first 3 bytes is checked against
 * the 4th byte before emit. Upstream TX is an external encode_plugin
 * ("enc_magellan") not present here, so TX is not ported — decode-only.
 * Ported faithfully from Valkyrie magellan.c.
 */

#include "PPProtocol.h"

class PPMagellan : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Magellan";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {200, 400, 100, 32};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (level && (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                parserStep_ = StepCheckPreambula;
                teLast_ = duration;
                headerCount_ = 0;
            }
            break;

        case StepCheckPreambula:
            if (level) {
                teLast_ = duration;
            } else {
                if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    headerCount_++;
                } else if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2) &&
                           (headerCount_ > 10)) {
                    parserStep_ = StepFoundPreambula;
                } else {
                    parserStep_ = StepReset;
                }
            }
            break;

        case StepFoundPreambula:
            if (level) {
                teLast_ = duration;
            } else {
                if ((DURATION_DIFF(teLast_, t.te_short * 6) < t.te_delta * 3) &&
                    (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2)) {
                    parserStep_ = StepSaveDuration;
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                } else {
                    parserStep_ = StepReset;
                }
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
                    addBit(1);
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (duration >= (t.te_long * 3)) {
                    if ((decodeCountBit_ == t.min_count_bit) && checkCrc()) {
                        bool ok = extractData();
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                        parserStep_ = StepReset;
                        return ok;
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

private:
    enum {
        StepReset = 0,
        StepCheckPreambula,
        StepFoundPreambula,
        StepSaveDuration,
        StepCheckDuration,
    };

    static uint8_t crc8(const uint8_t* data, size_t len) {
        uint8_t crc = 0x00;
        for (size_t i = 0; i < len; i++) {
            crc ^= data[i];
            for (size_t j = 0; j < 8; j++) {
                if ((crc & 0x80) != 0)
                    crc = (uint8_t)((crc << 1) ^ 0x31);
                else
                    crc <<= 1;
            }
        }
        return crc;
    }

    bool checkCrc() const {
        uint8_t data[3] = {
            (uint8_t)(decodeData_ >> 24),
            (uint8_t)(decodeData_ >> 16),
            (uint8_t)(decodeData_ >> 8)};
        return (uint8_t)(decodeData_ & 0xFF) == crc8(data, sizeof(data));
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 32;
        result_.serial = (uint32_t)((decodeData_ >> 8) & 0xFFFFFF);
        result_.button = 0;
        result_.counter = 0;
        result_.crc = (uint8_t)(decodeData_ & 0xFF);
        result_.crcValid = true;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPMagellan)
