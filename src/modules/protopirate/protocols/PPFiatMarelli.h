#pragma once
/**
 * @file PPFiatMarelli.h
 * @brief Fiat / Magneti Marelli (PCF7946 Hitag2) key fob decoder.
 *
 * Manchester, auto-detected te (seeded 260us / long = 2x). 80..104-bit frame
 * packed into 13 raw bytes; serial/button/counter are carried in cleartext
 * fields of the frame (uid = raw[2..5], btn = raw[6]>>4, cnt = raw[7]>>3). A
 * CRC8 is validated only on full 104-bit frames; a preamble-residue gate
 * (raw[0]==0xFF, raw[1] bit0==0) rejects cross-protocol latches.
 *
 * NOTE: upstream only runs the Hitag2 manufacturer-key dictionary (the fiat_v1
 * BCM-Hitag2 cipher) for the on-screen info string, never for the decode
 * itself, and that cipher is not part of this tree. So this is a faithful port
 * of the full decode + field extraction; the Hitag2 key-matching display pass
 * is dropped (it affected no decoded field). Decode-only (upstream encoder is
 * an external plugin). Ported from Valkyrie fiat_marelli.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include <cstring>

class PPFiatMarelli : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Fiat Marelli";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {260, 520, 80, 80};
        return t;
    }

    void reset() override {
        resetDecoder();
        preambleCount_ = 0;
        bitCount_ = 0;
        extraData_ = 0;
        teLastLocal_ = 0;
        teSum_ = 0;
        teCount_ = 0;
        teDetected_ = 0;
        std::memset(rawData_, 0, sizeof(rawData_));
        manchState_ = MS_Mid1;
    }

    bool feed(bool level, uint32_t duration) override {
        uint32_t teShort = teDetected_ ? teDetected_ : 260;
        uint32_t teLong  = teShort * 2;
        uint32_t teDelta = teShort / 2;
        if (teDelta < 30) teDelta = 30;
        uint32_t diff;

        switch (parserStep_) {
        case StepReset:
            if (level) {
                if (duration >= PREAMBLE_PULSE_MIN && duration <= PREAMBLE_PULSE_MAX) {
                    parserStep_ = StepPreamble;
                    preambleCount_ = 1;
                    teSum_ = duration;
                    teCount_ = 1;
                    teLastLocal_ = duration;
                }
            } else {
                if (duration > RETX_GAP_MIN) {
                    parserStep_ = StepRetxSync;
                    teLastLocal_ = duration;
                }
            }
            break;

        case StepPreamble:
            if (duration >= PREAMBLE_PULSE_MIN && duration <= PREAMBLE_PULSE_MAX) {
                preambleCount_++;
                teSum_ += duration;
                teCount_++;
                teLastLocal_ = duration;
            } else if (!level) {
                if (preambleCount_ >= PREAMBLE_MIN && teCount_ > 0) {
                    teDetected_ = teSum_ / teCount_;
                    uint32_t gapThreshold = teDetected_ * GAP_TE_MULT;
                    if (duration > gapThreshold) {
                        parserStep_ = StepSync;
                        teLastLocal_ = duration;
                    } else {
                        parserStep_ = StepReset;
                    }
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSync: {
            uint32_t syncMin = teDetected_ * SYNC_TE_MIN_MULT;
            uint32_t syncMax = teDetected_ * SYNC_TE_MAX_MULT;
            if (level && duration >= syncMin && duration <= syncMax) {
                prepareData();
                teLastLocal_ = duration;
            } else {
                parserStep_ = StepReset;
            }
            break;
        }

        case StepRetxSync:
            if (level && duration >= RETX_SYNC_MIN && duration <= RETX_SYNC_MAX) {
                if (!teDetected_) {
                    teDetected_ = duration / 8;
                    if (teDetected_ < 70) teDetected_ = 100;
                    if (teDetected_ > 350) teDetected_ = 260;
                }
                prepareData();
                teLastLocal_ = duration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepData: {
            int event = -1;
            bool frameComplete = false;

            diff = DURATION_DIFF(duration, teShort);
            if (diff < teDelta) {
                event = level ? ME_ShortLow : ME_ShortHigh;
            } else {
                diff = DURATION_DIFF(duration, teLong);
                if (diff < teDelta) {
                    event = level ? ME_LongLow : ME_LongHigh;
                }
            }

            if (event >= 0) {
                bool dataBit;
                if (manchAdvance(event, dataBit)) {
                    uint32_t newBit = dataBit ? 1 : 0;
                    if (bitCount_ < MAX_DATA_BITS) {
                        uint8_t byteIdx = bitCount_ / 8;
                        uint8_t bitPos = 7 - (bitCount_ % 8);
                        if (newBit) rawData_[byteIdx] |= (1 << bitPos);
                    }
                    if (bitCount_ < 64) {
                        decodeData_ = (decodeData_ << 1) | newBit;
                    } else {
                        extraData_ = (extraData_ << 1) | newBit;
                    }
                    bitCount_++;
                    if (bitCount_ >= MAX_DATA_BITS) frameComplete = true;
                }
            } else {
                if (bitCount_ >= MIN_DATA_BITS) frameComplete = true;
                else parserStep_ = StepReset;
            }

            if (frameComplete) {
                bool crcOk = true;
                if (bitCount_ >= 104) {
                    uint8_t calc = crc8(rawData_, 12);
                    crcOk = (calc == rawData_[12]);
                }
                bool preambleOk =
                    (rawData_[0] == 0xFFU) && ((rawData_[1] & 0x01U) == 0U);

                parserStep_ = StepReset;
                if (crcOk && preambleOk) {
                    return extractData();
                }
            }

            teLastLocal_ = duration;
            break;
        }
        }
        return false;
    }

private:
    static constexpr uint32_t PREAMBLE_PULSE_MIN = 50;
    static constexpr uint32_t PREAMBLE_PULSE_MAX = 350;
    static constexpr uint32_t PREAMBLE_MIN       = 80;
    static constexpr uint32_t MAX_DATA_BITS      = 104;
    static constexpr uint32_t MIN_DATA_BITS      = 80;
    static constexpr uint32_t GAP_TE_MULT        = 4;
    static constexpr uint32_t SYNC_TE_MIN_MULT   = 4;
    static constexpr uint32_t SYNC_TE_MAX_MULT   = 12;
    static constexpr uint32_t RETX_GAP_MIN       = 5000;
    static constexpr uint32_t RETX_SYNC_MIN      = 400;
    static constexpr uint32_t RETX_SYNC_MAX      = 2800;

    uint16_t preambleCount_ = 0;
    uint8_t  rawData_[13] = {0};
    uint8_t  bitCount_ = 0;
    uint64_t extraData_ = 0;
    uint32_t teLastLocal_ = 0;
    uint32_t teSum_ = 0;
    uint16_t teCount_ = 0;
    uint32_t teDetected_ = 0;

    enum { StepReset = 0, StepPreamble, StepSync, StepData, StepRetxSync };

    // Standard Flipper Manchester decoder.
    enum { ME_ShortLow = 0, ME_ShortHigh = 2, ME_LongLow = 4, ME_LongHigh = 6 };
    enum { MS_Start1 = 0, MS_Mid1 = 1, MS_Mid0 = 2, MS_Start0 = 3 };
    uint8_t manchState_ = MS_Mid1;

    bool manchAdvance(int event, bool& bit) {
        static const uint8_t transitions[4] = {0x01, 0x91, 0x9B, 0xFB};
        uint8_t ns = (uint8_t)((transitions[manchState_] >> event) & 0x3);
        if (ns == manchState_) { manchState_ = MS_Mid1; return false; }
        bool result = false;
        if (ns == MS_Mid0) { bit = false; result = true; }
        else if (ns == MS_Mid1) { bit = true; result = true; }
        manchState_ = ns;
        return result;
    }

    void prepareData() {
        bitCount_ = 0;
        extraData_ = 0;
        decodeData_ = 0;
        std::memset(rawData_, 0, sizeof(rawData_));
        manchState_ = MS_Mid1;
        parserStep_ = StepData;
    }

    static uint8_t crc8(const uint8_t* data, size_t len) {
        uint8_t crc = 0x03;
        for (size_t i = 0; i < len; i++) {
            crc ^= data[i];
            for (uint8_t b = 0; b < 8; b++) {
                crc = (crc & 0x80) ? ((crc << 1) ^ 0x01) : (crc << 1);
            }
        }
        return crc;
    }

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = bitCount_;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial =
            ((uint32_t)rawData_[2] << 24) | ((uint32_t)rawData_[3] << 16) |
            ((uint32_t)rawData_[4] << 8) | ((uint32_t)rawData_[5]);
        result_.button = (rawData_[6] >> 4) & 0xF;
        result_.counter = (rawData_[7] >> 3) & 0x1F;
        if (bitCount_ >= 104) {
            result_.crc = rawData_[12];
            result_.crcValid = true;
        }
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.presetName = "FM476"; // Hitag2 FSK fob (flag FM, not AM)
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPFiatMarelli)
