#pragma once
/**
 * @file PPLandRoverV0.h
 * @brief Land Rover V0 key fob decoder.
 *
 * 2-FSK (FM). te_short=250µs, te_long=500µs. Short-pair preamble (>=64 pairs),
 * a 750µs/750µs sync, an implied leading '1', then 81 bits via a custom
 * transition rule (previous-bit-aware short/long PWM). 80-bit key + 1 extra bit;
 * a 16-bit "tail" trailer sits in key bytes [8..9].
 * Layout: key[0..2]=command signature (LOCK 0xC20363 / UNLOCK 0xA285E3),
 * key[3..5]=serial, key[6]<<1|key[7]>>7=counter, key[7]&0x07=3-bit check.
 * Unencrypted; validated by the 3-bit check + tail. Decode-only: upstream TX is
 * an external encode_plugin ("enc_land_rover_v0"), so no encoder is ported.
 * Ported from Valkyrie land_rover_v0.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include <cstring>

class PPLandRoverV0 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Land Rover V0";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 100, 81};
        return t;
    }

    void reset() override {
        resetDecoder();
        resetState();
    }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            if (level && isShort(duration)) {
                preambleCount_ = 0;
                parserStep_ = StepPreambleLow;
            }
            break;

        case StepPreambleLow:
            if (!level && isShort(duration)) {
                preambleCount_++;
                parserStep_ = StepPreambleHigh;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepPreambleHigh:
            if (level && isShort(duration)) {
                parserStep_ = StepPreambleLow;
            } else if (level && isSync(duration) &&
                       preambleCount_ >= MIN_PREAMBLE_PAIRS) {
                parserStep_ = StepSyncLow;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSyncLow:
            if (!level && isSync(duration)) {
                memset(raw_, 0, sizeof(raw_));
                bitCount_ = 0;
                extraBit_ = false;
                previousBit_ = true;
                boundaryPadSkipped_ = false;
                pendingShort_ = false;
                addDecodedBit(true);     // implied leading '1'
                parserStep_ = StepData;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepData:
            if (!processTransition(level, duration)) {
                parserStep_ = StepReset;
                break;
            }
            if (bitCount_ == 81) {
                bool found = finishFrame();
                parserStep_ = StepReset;
                if (found) return true;
            }
            break;
        }
        return false;
    }

private:
    static constexpr uint16_t MIN_PREAMBLE_PAIRS = 64;
    static constexpr uint32_t SYNC_US            = 750;
    static constexpr uint32_t SYNC_DELTA_US      = 120;
    static constexpr uint8_t  BTN_UNKNOWN        = 0x00;
    static constexpr uint8_t  BTN_LOCK           = 0x02;
    static constexpr uint8_t  BTN_UNLOCK         = 0x04;
    static constexpr uint32_t SIG_UNLOCK         = 0xA285E3;
    static constexpr uint32_t SIG_LOCK           = 0xC20363;

    enum {
        StepReset = 0,
        StepPreambleLow,
        StepPreambleHigh,
        StepSyncLow,
        StepData,
    };

    uint16_t preambleCount_ = 0;
    uint8_t  raw_[10] = {0};
    uint8_t  bitCount_ = 0;
    bool     extraBit_ = false;
    bool     previousBit_ = true;
    bool     boundaryPadSkipped_ = false;
    bool     pendingShort_ = false;

    static bool isShort(uint32_t d) { return DURATION_DIFF(d, 250) < 100; }
    static bool isLong(uint32_t d)  { return DURATION_DIFF(d, 500) < 100; }
    static bool isSync(uint32_t d)  { return DURATION_DIFF(d, SYNC_US) < SYNC_DELTA_US; }

    void resetState() {
        parserStep_ = StepReset;
        teLast_ = 0;
        preambleCount_ = 0;
        memset(raw_, 0, sizeof(raw_));
        bitCount_ = 0;
        extraBit_ = false;
        previousBit_ = true;
        boundaryPadSkipped_ = false;
        pendingShort_ = false;
    }

    static uint8_t buttonFromSignature(uint32_t sig) {
        if (sig == SIG_UNLOCK) return BTN_UNLOCK;
        if (sig == SIG_LOCK) return BTN_LOCK;
        return BTN_UNKNOWN;
    }

    static uint8_t calcCheck(uint32_t count) {
        uint8_t c0 = ((count >> 1) ^ (count >> 2) ^ (count >> 3) ^ (count >> 4) ^
                      (count >> 6)) & 1U;
        uint8_t c1 = ((count >> 0) ^ (count >> 2) ^ (count >> 3) ^ (count >> 4) ^
                      (count >> 5) ^ (count >> 6) ^ 1U) & 1U;
        uint8_t c2 = ((count >> 1) ^ (count >> 3) ^ (count >> 4) ^ (count >> 5) ^
                      (count >> 6)) & 1U;
        return (uint8_t)(c0 | (c1 << 1) | (c2 << 2));
    }

    static bool calcTailMsb(uint32_t count) {
        return (((count >> 0) ^ (count >> 2) ^ (count >> 4) ^ (count >> 5)) & 1U) != 0U;
    }
    static uint16_t calcTail(uint32_t count) {
        return calcTailMsb(count) ? 0xFFFFU : 0x7FFFU;
    }

    bool addDecodedBit(bool bit) {
        if (bitCount_ < 80) {
            uint8_t byteIndex = bitCount_ / 8;
            uint8_t bitIndex = 7 - (bitCount_ % 8);
            if (bit) raw_[byteIndex] |= (uint8_t)(1U << bitIndex);
        } else if (bitCount_ == 80) {
            extraBit_ = bit;
        } else {
            return false;
        }
        bitCount_++;
        return true;
    }

    bool processTransition(bool level, uint32_t duration) {
        if (!boundaryPadSkipped_) {
            if (level && isShort(duration)) {
                boundaryPadSkipped_ = true;
                return true;
            }
            boundaryPadSkipped_ = true;
        }

        if (pendingShort_) {
            if (!previousBit_ && !level && isShort(duration)) {
                pendingShort_ = false;
                return addDecodedBit(false);
            } else if (previousBit_ && level && isShort(duration)) {
                pendingShort_ = false;
                return addDecodedBit(true);
            }
            return false;
        }

        if (!previousBit_) {
            if (level && isLong(duration)) {
                previousBit_ = true;
                return addDecodedBit(true);
            } else if (level && isShort(duration)) {
                pendingShort_ = true;
                return true;
            }
            return false;
        }

        if (!level && isLong(duration)) {
            previousBit_ = false;
            return addDecodedBit(false);
        } else if (!level && isShort(duration)) {
            pendingShort_ = true;
            return true;
        }
        return false;
    }

    static uint64_t bytesToU64Be(const uint8_t in[8]) {
        uint64_t v = 0;
        for (int i = 0; i < 8; i++) v = (v << 8) | in[i];
        return v;
    }

    // Returns true (and fills result_) when a valid Land Rover frame is decoded.
    bool finishFrame() {
        uint64_t key = bytesToU64Be(raw_);
        uint16_t tail = ((uint16_t)raw_[8] << 8) | raw_[9];

        uint32_t count = ((uint32_t)raw_[6] << 1) | ((raw_[7] >> 7) & 1U);
        uint8_t expectedCheck = calcCheck(count);
        uint16_t expectedTail = calcTail(count);

        bool checkOk = ((raw_[7] & 0x78U) == 0U) && ((raw_[7] & 0x07U) == expectedCheck);
        bool tailOk = (tail == expectedTail) && extraBit_;
        if (!(checkOk && tailOk)) return false;

        uint32_t sig = ((uint32_t)raw_[0] << 16) | ((uint32_t)raw_[1] << 8) | raw_[2];
        uint32_t serial = ((uint32_t)raw_[3] << 16) | ((uint32_t)raw_[4] << 8) | raw_[5];
        uint8_t button = buttonFromSignature(sig);
        uint8_t check = raw_[7] & 0x07U;

        // A genuine frame always carries the LOCK or UNLOCK signature.
        if (sig != SIG_UNLOCK && sig != SIG_LOCK) return false;

        result_.data = key;
        result_.data2 = ((uint64_t)tail << 1) | (extraBit_ ? 1U : 0U);
        result_.dataBits = 81;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = serial;
        result_.button = button;
        result_.counter = count;
        result_.crc = check;
        result_.crcValid = true;
        result_.type = (button == BTN_UNLOCK) ? "Unlock"
                     : (button == BTN_LOCK) ? "Lock" : "?";
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.presetName = "FM476";   // upstream flag = FM (2-FSK)
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPLandRoverV0)
