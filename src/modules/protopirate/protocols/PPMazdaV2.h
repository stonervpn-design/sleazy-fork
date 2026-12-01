#pragma once
/**
 * @file PPMazdaV2.h
 * @brief Mazda V2 key fob protocol decoder.
 *
 * Half-bit Manchester, te_short=500us, te_long=1000us, te_delta=150 (<=).
 * Durations < 250us are a noise filter and dropped. Frame = 8-bit 0xEC sync
 * + 63 data bits; the 63 bits are left-shifted one (LSB padded 0) into a
 * 64-bit word. No in-frame CRC -> structural gate: hop0 top-2 bits == 01,
 * hop3 bit2 == 0, button-whitelist {0x06,0x0A,0x0E}. Serial is an 8-bit
 * per-remote constant; cnt is a cleartext 8-bit field spread over hop2/hop3.
 * Decode-only (rolling code; upstream TX is a counter-advancing table-driven
 * encoder, not a plain re-transmit) -> no generatePulseData.
 * Faithful port of valkyrie-firmware lib/subghz/protocols/mazda_v2.c
 */

#include "PPProtocol.h"

class PPMazdaV2 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Mazda V2";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {500, 1000, 150, 63};
        return t;
    }

    void reset() override {
        resetDecoder();
        halfBit_ = false;
        allCount_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        if (duration < NOISE_MIN) return false;  // noise filter

        bool isShort = DURATION_DIFF(duration, 500) <= 150u;
        bool isLong = DURATION_DIFF(duration, 1000) <= 150u;

        switch (parserStep_) {
        case StepReset:
            if (isShort) {
                parserStep_ = StepCollect;
                allCount_ = 0;
                halfBit_ = true;
            }
            break;

        case StepCollect:
            if (allCount_ >= PROCESS_AT) {
                bool found = processFrame();
                parserStep_ = StepReset;
                return found;
            }
            if (isLong) {
                if (allCount_ < CAP) allBits_[allCount_++] = level ? 1 : 0;
                halfBit_ = false;
            } else if (isShort) {
                if (halfBit_) {
                    if (allCount_ < CAP) allBits_[allCount_++] = level ? 1 : 0;
                    halfBit_ = false;
                } else {
                    halfBit_ = true;
                }
            } else {
                bool found = processFrame();
                parserStep_ = StepReset;
                return found;
            }
            break;
        }
        return false;
    }

private:
    enum { StepReset = 0, StepCollect = 1 };
    static constexpr uint8_t SYNC_BITS = 8;
    static constexpr uint8_t DATA_BITS = 63;
    static constexpr uint8_t FRAME_BITS = SYNC_BITS + DATA_BITS;  // 71
    static constexpr uint16_t CAP = 400;
    static constexpr uint16_t PROCESS_AT = 380;
    static constexpr uint32_t NOISE_MIN = 250;

    bool halfBit_ = false;
    uint16_t allCount_ = 0;
    uint8_t allBits_[CAP] = {};

    // Scan the collected half-bit stream for the 0xEC sync, then validate +
    // extract. Returns true only when a structurally valid frame is found.
    bool processFrame() {
        static const uint8_t sync[SYNC_BITS] = {1, 1, 1, 0, 1, 1, 0, 0};  // 0xEC MSB-first
        uint16_t n = allCount_;
        if (n < FRAME_BITS) return false;

        int syncPos = -1;
        uint16_t searchEnd = (uint16_t)(n - FRAME_BITS);
        for (uint16_t i = 0; i <= searchEnd; i++) {
            bool match = true;
            for (uint8_t j = 0; j < SYNC_BITS; j++) {
                if (allBits_[i + j] != sync[j]) { match = false; break; }
            }
            if (match) { syncPos = (int)i; break; }
        }
        if (syncPos < 0) return false;

        uint16_t dataStart = (uint16_t)(syncPos + SYNC_BITS);
        if ((uint16_t)(n - dataStart) < DATA_BITS) return false;

        uint64_t data = 0;
        for (uint8_t i = 0; i < DATA_BITS; i++) {
            data = (data << 1) | (allBits_[dataStart + i] & 1);
        }
        data = (data << 1);  // pad LSB with 0 to fill 64 bits

        uint8_t hop0 = (uint8_t)(data >> 40);
        if ((hop0 & 0xC0) != 0x40) return false;  // top-2 bits must be 01
        uint8_t hop3 = (uint8_t)(data >> 16);
        if ((hop3 & 0x04) != 0) return false;  // bit2 must be 0
        uint8_t btn = (uint8_t)(data >> 56);
        uint8_t btn7 = btn & 0x7F;
        if (btn7 != 0x06 && btn7 != 0x0A && btn7 != 0x0E) return false;  // button whitelist

        uint8_t serial = (uint8_t)(data >> 48);
        uint8_t hop2 = (uint8_t)(data >> 24);
        uint8_t cntLo = hop3 >> 3;
        uint8_t cntHi = hop2 & 0x07;
        uint8_t cnt = (uint8_t)((cntHi << 5) | cntLo);

        result_.data = data;
        result_.dataBits = DATA_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = serial;
        result_.button = btn;
        result_.counter = cnt;
        result_.crcValid = true;  // structural gate passed (no in-frame CRC)
        result_.encrypted = true;
        result_.canEmulate = false;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPMazdaV2)
