#pragma once
/**
 * @file PPMazdaSiemens.h
 * @brief Mazda (Siemens) key fob protocol decoder.
 *
 * te_short=250us, te_long=500us, te_delta=100, FM. >=13 short preamble pairs,
 * then pulse-pair coded data (processed two durations at a time). The 8 payload
 * bytes (buffer[1..8]) are XOR-deobfuscated (parity-keyed mask + a b5/b6 bit
 * swap) and validated by an additive checksum (sum(b0..b6) == b7). Fields are
 * not split by upstream; the validated 64-bit payload is stored as-is.
 * Decode-only: upstream TX is an external encode plugin (enc_mazda_siemens).
 * Faithful port of valkyrie-firmware lib/subghz/protocols/mazda_siemens.c
 */

#include "PPProtocol.h"

class PPMazdaSiemens : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Mazda Siemens";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 100, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
        preambleCount_ = 0;
        bitCounter_ = 0;
        prevState_ = 0;
        memset(dataBuffer_, 0, sizeof(dataBuffer_));
    }

    bool feed(bool /*level*/, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            if (isShort(duration)) {
                teLast_ = duration;
                preambleCount_ = 0;
                parserStep_ = StepPreambleCheck;
            }
            break;

        case StepPreambleSave:
            teLast_ = duration;
            parserStep_ = StepPreambleCheck;
            break;

        case StepPreambleCheck:
            if (isShort(teLast_) && isShort(duration)) {
                preambleCount_++;
                parserStep_ = StepPreambleSave;
            } else if (isShort(teLast_) && isLong(duration) && preambleCount_ >= PREAMBLE_MIN) {
                bitCounter_ = 1;
                memset(dataBuffer_, 0, sizeof(dataBuffer_));
                collectBit(1);
                prevState_ = 0;
                parserStep_ = StepDataSave;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepDataSave:
            teLast_ = duration;
            parserStep_ = StepDataCheck;
            break;

        case StepDataCheck:
            if (processPair(teLast_, duration)) {
                parserStep_ = StepDataSave;
            } else {
                bool found = checkCompletion();
                parserStep_ = StepReset;
                if (found) return true;
            }
            break;
        }
        return false;
    }

private:
    enum {
        StepReset = 0,
        StepPreambleSave,
        StepPreambleCheck,
        StepDataSave,
        StepDataCheck,
    };
    static constexpr uint16_t PREAMBLE_MIN = 13;
    static constexpr uint16_t COMPLETION_MIN = 80;
    static constexpr uint16_t COMPLETION_MAX = 105;
    static constexpr int BUFFER_SIZE = 14;

    uint16_t preambleCount_ = 0;
    uint16_t bitCounter_ = 0;
    uint8_t prevState_ = 0;
    uint8_t dataBuffer_[BUFFER_SIZE] = {};

    static bool isShort(uint32_t d) { return DURATION_DIFF(d, 250) < 100u; }
    static bool isLong(uint32_t d) { return DURATION_DIFF(d, 500) < 100u; }

    void collectBit(uint8_t stateBit) {
        uint16_t byteIdx = bitCounter_ >> 3;
        if (byteIdx < BUFFER_SIZE) {
            dataBuffer_[byteIdx] <<= 1;
            if (stateBit == 0) dataBuffer_[byteIdx] |= 1;
        }
        bitCounter_++;
    }

    bool processPair(uint32_t durFirst, uint32_t durSecond) {
        bool fs = isShort(durFirst), fl = isLong(durFirst);
        bool ss = isShort(durSecond), sl = isLong(durSecond);

        if (fl && ss) { collectBit(0); collectBit(1); prevState_ = 1; return true; }
        if (fs && sl) { collectBit(1); prevState_ = 0; return true; }
        if (fs && ss) { collectBit(prevState_); return true; }
        if (fl && sl) { collectBit(0); collectBit(1); prevState_ = 0; return true; }
        return false;
    }

    static uint8_t byteParity(uint8_t v) {
        v ^= v >> 4; v ^= v >> 2; v ^= v >> 1;
        return v & 1;
    }

    static void xorDeobfuscate(uint8_t* data) {
        uint8_t parity = byteParity(data[7]);
        if (parity) {
            uint8_t mask = data[6];
            for (int i = 0; i < 6; i++) data[i] ^= mask;
        } else {
            uint8_t mask = data[5];
            for (int i = 0; i < 5; i++) data[i] ^= mask;
            data[6] ^= mask;
        }
        uint8_t old5 = data[5], old6 = data[6];
        data[5] = (old5 & 0xAA) | (old6 & 0x55);
        data[6] = (old5 & 0x55) | (old6 & 0xAA);
    }

    bool checkCompletion() {
        if (bitCounter_ < COMPLETION_MIN || bitCounter_ > COMPLETION_MAX) return false;

        uint8_t data[8];
        for (int i = 0; i < 8; i++) data[i] = dataBuffer_[i + 1];

        xorDeobfuscate(data);

        uint8_t checksum = 0;
        for (int i = 0; i < 7; i++) checksum += data[i];
        if (checksum != data[7]) return false;

        uint64_t packed = 0;
        for (int i = 0; i < 8; i++) packed = (packed << 8) | data[i];

        result_.data = packed;
        result_.dataBits = 64;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
                         ((uint32_t)data[2] << 8) | data[3];
        result_.crc = data[7];
        result_.crcValid = true;
        result_.encrypted = false;
        result_.canEmulate = false;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPMazdaSiemens)
