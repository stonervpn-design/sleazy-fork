#pragma once
/**
 * @file PPMazdaV0.h
 * @brief Mazda V0 key fob protocol decoder.
 *
 * Manchester, te_short=250us, te_long=500us (te_delta 100, event tol 120),
 * OOK. Frame: >=16 Manchester '1' preamble bits, 0xD7 sync byte, 64 data bits.
 * The 64 decoded bits are bitwise-inverted, then XOR-deobfuscated to recover
 * serial/button/counter, validated by an additive checksum (low byte).
 * Decode-only: upstream TX is an external encode plugin (enc_mazda_v0), not a
 * simple static encoder, so no generatePulseData is provided.
 * Faithful port of valkyrie-firmware lib/subghz/protocols/mazda_v0.c
 */

#include "PPProtocol.h"

class PPMazdaV0 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Mazda";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 100, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
        manchState_ = MS_Start1;
        preambleCount_ = 0;
        preamblePattern_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        bool dataBit = false;
        int ev;

        switch (parserStep_) {
        case StepReset:
            if (level && DURATION_DIFF(duration, 250) < 120u) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepPreamble;
                manchState_ = MS_Mid1;
                preambleCount_ = 0;
                preamblePattern_ = 0;
            }
            break;

        case StepPreamble:
            ev = getEvent(duration, level);
            if (ev < 0) { parserStep_ = StepReset; break; }
            if (manchAdvance(ev, dataBit)) {
                preamblePattern_ = (uint8_t)((preamblePattern_ << 1) | (dataBit ? 1 : 0));
                if (dataBit) {
                    preambleCount_++;
                } else if (preambleCount_ <= PREAMBLE_ONES - 1u) {
                    preambleCount_ = 0;
                    preamblePattern_ = 0;
                    break;
                }
                if ((preamblePattern_ == SYNC_BYTE) && (preambleCount_ > PREAMBLE_ONES - 1u)) {
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    parserStep_ = StepData;
                }
            }
            break;

        case StepData:
            ev = getEvent(duration, level);
            if (ev < 0) { parserStep_ = StepReset; break; }
            if (manchAdvance(ev, dataBit)) {
                addBit(dataBit ? 1 : 0);
                if (decodeCountBit_ == 64) {
                    bool found = extractData();
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    preambleCount_ = 0;
                    preamblePattern_ = 0;
                    manchState_ = MS_Start1;
                    parserStep_ = StepReset;
                    if (found) return true;
                }
            }
            break;
        }
        return false;
    }

private:
    enum { StepReset = 0, StepPreamble = 5, StepData = 6 };
    static constexpr uint8_t SYNC_BYTE = 0xD7;
    static constexpr uint16_t PREAMBLE_ONES = 16;

    uint8_t preamblePattern_ = 0;
    uint16_t preambleCount_ = 0;

    // Standard Flipper Manchester decoder (lib/toolbox/manchester_decoder).
    enum { ME_ShortLow = 0, ME_ShortHigh = 2, ME_LongLow = 4, ME_LongHigh = 6 };
    enum { MS_Start1 = 0, MS_Mid1 = 1, MS_Mid0 = 2, MS_Start0 = 3 };
    uint8_t manchState_ = MS_Start1;

    // Event detection with the upstream tolerance of te_delta + 20 = 120us.
    static int getEvent(uint32_t duration, bool level) {
        if (DURATION_DIFF(duration, 250) < 120u) return level ? ME_ShortLow : ME_ShortHigh;
        if (DURATION_DIFF(duration, 500) < 120u) return level ? ME_LongLow : ME_LongHigh;
        return -1;
    }

    bool manchAdvance(int event, bool& outBit) {
        static const uint8_t transitions[4] = {0x01, 0x91, 0x9B, 0xFB};
        uint8_t ns = (uint8_t)((transitions[manchState_] >> event) & 0x3);
        if (ns == manchState_) { manchState_ = MS_Mid1; return false; }
        bool result = false;
        if (ns == MS_Mid0) { outBit = false; result = true; }
        else if (ns == MS_Mid1) { outBit = true; result = true; }
        manchState_ = ns;
        return result;
    }

    static uint8_t popcount8(uint8_t x) {
        uint8_t c = 0;
        while (x) { c += x & 1; x >>= 1; }
        return c;
    }

    static uint8_t calcChecksum(uint32_t serial, uint8_t button, uint32_t counter) {
        counter &= 0xFFFFFu;
        return (uint8_t)(((serial >> 24) & 0xFF) + ((serial >> 16) & 0xFF) +
                         ((serial >> 8) & 0xFF) + (serial & 0xFF) + ((counter >> 8) & 0xFF) +
                         (counter & 0xFF) +
                         ((((counter >> 16) & 0x0F) | ((button & 0x0F) << 4)) & 0xFF));
    }

    // Port of mazda_v0_decode_key + checksum gate. Returns true only when the
    // additive checksum matches (the point at which upstream fires its callback).
    bool extractData() {
        uint64_t raw = ~decodeData_;  // upstream: generic.data = ~decode_data
        uint8_t data[8];
        for (int i = 0; i < 8; i++) data[i] = (uint8_t)((raw >> ((7 - i) * 8)) & 0xFF);

        const bool parity = (popcount8(data[7]) & 1) != 0;
        const uint8_t limit = parity ? 6 : 5;
        const uint8_t mask = data[limit];
        for (uint8_t i = 0; i < limit; i++) data[i] ^= mask;
        if (!parity) data[6] ^= mask;

        const uint8_t counterLo = (data[5] & 0x55) | (data[6] & 0xAA);
        const uint8_t counterMid = (data[6] & 0x55) | (data[5] & 0xAA);

        uint32_t serial = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
                          ((uint32_t)data[2] << 8) | (uint32_t)data[3];
        uint8_t button = (data[4] >> 4) & 0x0F;
        uint32_t counter = (((uint32_t)data[4] & 0x0F) << 16) | ((uint32_t)counterMid << 8) |
                           (uint32_t)counterLo;

        if (calcChecksum(serial, button, counter) != (uint8_t)raw) return false;

        result_.data = raw;
        result_.dataBits = 64;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = serial;
        result_.button = button;
        result_.counter = counter;
        result_.crc = (uint8_t)raw;
        result_.crcValid = true;
        result_.encrypted = false;
        result_.canEmulate = false;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPMazdaV0)
