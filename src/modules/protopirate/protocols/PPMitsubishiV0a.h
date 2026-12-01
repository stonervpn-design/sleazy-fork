#pragma once
/**
 * @file PPMitsubishiV0a.h
 * @brief Mitsubishi V0a key fob protocol decoder.
 *
 * te_short=250us, te_long=500us, te_delta=100. >15 short preamble pairs, a
 * long-long sync that seeds an implied leading '1' bit, then 61 total bits via
 * pulse-pairs (short+short -> 0, long+long -> 1), terminated by a long HIGH gap.
 * Validated by a CRC8 (x^8 + ... poly 0x7F style, MSB-first) over data[48..8];
 * received CRC = data & 0xFF. A frame is only reported when a second identical
 * frame is seen with the preamble length in the [72,88] window (replay gate).
 * Decode-only: upstream TX is an external encode plugin (enc_mitsubishi_v0a).
 * Faithful port of valkyrie-firmware lib/subghz/protocols/mitsubishi_v0a.c
 */

#include "PPProtocol.h"

class PPMitsubishiV0a : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Mitsubishi V0a";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 100, 61};
        return t;
    }

    void reset() override {
        resetDecoder();
        headerCount_ = 0;
        haveLast_ = false;
        lastData_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            if (level && DURATION_DIFF(duration, 250) < 100u) {
                parserStep_ = StepCheckPreambula;
                teLast_ = duration;
                headerCount_ = 0;
            }
            break;

        case StepCheckPreambula:
            if (level) {
                if (DURATION_DIFF(duration, 250) < 100u || DURATION_DIFF(duration, 500) < 100u) {
                    teLast_ = duration;
                } else {
                    parserStep_ = StepReset;
                }
            } else if (DURATION_DIFF(duration, 250) < 100u && DURATION_DIFF(teLast_, 250) < 100u) {
                headerCount_++;
                break;
            } else if (DURATION_DIFF(duration, 500) < 100u && DURATION_DIFF(teLast_, 500) < 100u) {
                if (headerCount_ > 15) {
                    parserStep_ = StepSaveDuration;
                    decodeData_ = 0;
                    decodeCountBit_ = 1;
                    addBit(1);
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (level) {
                if (duration >= (500u + 100u * 2u)) {
                    parserStep_ = StepReset;
                    bool found = false;
                    if (decodeCountBit_ == 61) {
                        uint64_t data = decodeData_;
                        if (verifyCrc(data)) {
                            bool repeatInRange = haveLast_ && (lastData_ == data) &&
                                                 (headerCount_ >= PREAMBLE_MIN) &&
                                                 (headerCount_ <= PREAMBLE_MAX);
                            lastData_ = data;
                            haveLast_ = true;
                            if (repeatInRange) {
                                fillResult(data);
                                found = true;
                            }
                        }
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    if (found) return true;
                    break;
                } else {
                    teLast_ = duration;
                    parserStep_ = StepCheckDuration;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (!level) {
                if (DURATION_DIFF(teLast_, 250) < 100u && DURATION_DIFF(duration, 250) < 100u) {
                    addBit(0);
                    parserStep_ = StepSaveDuration;
                } else if (DURATION_DIFF(teLast_, 500) < 100u && DURATION_DIFF(duration, 500) < 100u) {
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

private:
    enum {
        StepReset = 0,
        StepCheckPreambula,
        StepSaveDuration,
        StepCheckDuration,
    };
    static constexpr uint16_t PREAMBLE_MIN = 72;
    static constexpr uint16_t PREAMBLE_MAX = 88;

    uint64_t lastData_ = 0;
    bool haveLast_ = false;

    static uint8_t crc8(const uint8_t* data, int len) {
        uint8_t crc = 0x00;
        for (int i = 0; i < len; i++) {
            crc ^= data[i];
            for (int j = 0; j < 8; j++) {
                if (crc & 0x80) crc = (uint8_t)((crc << 1) ^ 0x7F);
                else crc <<= 1;
            }
        }
        return crc;
    }

    static uint8_t calcCrc(uint64_t data) {
        uint8_t crcData[6];
        crcData[0] = (data >> 48) & 0xFF;
        crcData[1] = (data >> 40) & 0xFF;
        crcData[2] = (data >> 32) & 0xFF;
        crcData[3] = (data >> 24) & 0xFF;
        crcData[4] = (data >> 16) & 0xFF;
        crcData[5] = (data >> 8) & 0xFF;
        return crc8(crcData, 6);
    }

    static bool verifyCrc(uint64_t data) {
        return (uint8_t)(data & 0xFF) == calcCrc(data);
    }

    void fillResult(uint64_t data) {
        result_.data = data;
        result_.dataBits = 61;
        result_.protocolName = PROTOCOL_NAME;
        result_.crc = (uint8_t)(data & 0xFF);
        result_.crcValid = true;
        result_.encrypted = false;
        result_.canEmulate = false;
    }
};

PP_REGISTER_PROTOCOL(PPMitsubishiV0a)
