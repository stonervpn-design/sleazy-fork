#pragma once
/**
 * @file PPMercedes.h
 * @brief Mercedes / Maybach key fob decoder.
 *
 * OOK/ASK (AM), Manchester Te=500µs, 112-bit (14-byte) payload.
 * 3700µs lead gap, 55x {HIGH 500 / LOW 500} preamble, sync double-low, then
 * 112 Manchester bits (bit1 = LOW->HIGH, bit0 = HIGH->LOW), MSB-first.
 * Layout: b0..3 UID, b4 button, b5..6 counter, b7 checksum (display only),
 * b8..13 opaque rolling/auth bytes. Decode-only: upstream TX is an external
 * encode_plugin ("enc_mercedes"), a byte-identical replay, so no encoder here.
 * Ported from Valkyrie mercedes.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include <cstring>

class PPMercedes : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Mercedes";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {500, 1000, 125, 112};
        return t;
    }

    void reset() override {
        resetDecoder();
        preambleCount_ = 0;
        dataReset();
    }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            // Wait for the lead gap (a long LOW), then count the preamble.
            if (!level && duration >= BOUNDARY_MIN_US) {
                parserStep_ = StepPreamble;
                preambleCount_ = 0;
            }
            break;

        case StepPreamble:
            if (isShort(duration)) {
                preambleCount_++;
            } else if (!level && isLong(duration) &&
                       preambleCount_ >= (PREAMBLE_PAIRS * 2 - 6)) {
                // Sync double-low after a solid preamble: start the data phase.
                parserStep_ = StepData;
                dataReset();
            } else if (!level && duration >= BOUNDARY_MIN_US) {
                preambleCount_ = 0;   // another lead gap: restart
            } else {
                parserStep_ = StepReset;
                preambleCount_ = 0;
            }
            break;

        case StepData:
            if (isShort(duration)) {
                if (feedManchester(level, false)) return true;
            } else if (isLong(duration)) {
                if (feedManchester(level, true)) return true;
            } else {
                bool f = report();
                dataReset();
                parserStep_ = StepReset;
                if (f) return true;
            }
            break;
        }
        return false;
    }

private:
    static constexpr uint16_t PREAMBLE_PAIRS   = 55;
    static constexpr uint32_t BOUNDARY_MIN_US  = 1500;
    static constexpr uint16_t WIRE_BITS        = 112;
    static constexpr uint8_t  WIRE_BYTES       = 14;

    enum { StepReset = 0, StepPreamble, StepData };

    // Flipper manchester_decoder states/events (reset state = Mid1).
    enum { MS_Start1 = 0, MS_Mid1 = 1, MS_Mid0 = 2, MS_Start0 = 3 };
    enum { ME_ShortLow = 0, ME_ShortHigh = 2, ME_LongLow = 4, ME_LongHigh = 6 };

    uint16_t preambleCount_ = 0;
    uint8_t  manchState_ = MS_Mid1;
    uint8_t  bytes_[WIRE_BYTES] = {0};
    uint16_t bitCount_ = 0;

    static bool isShort(uint32_t d) { return DURATION_DIFF(d, 500) < 125; }
    static bool isLong(uint32_t d)  { return DURATION_DIFF(d, 1000) < 125; }

    void dataReset() {
        bitCount_ = 0;
        manchState_ = MS_Mid1;
        memset(bytes_, 0, sizeof(bytes_));
    }

    // Standard Flipper Manchester FSM (verbatim transition table).
    bool manchAdvance(int event, bool& bit) {
        static const uint8_t trans[4] = {0x01, 0x91, 0x9B, 0xFB};
        uint8_t ns = (uint8_t)((trans[manchState_] >> event) & 0x3);
        if (ns == manchState_) { manchState_ = MS_Mid1; return false; }
        bool result = false;
        if (ns == MS_Mid0) { bit = false; result = true; }
        else if (ns == MS_Mid1) { bit = true; result = true; }
        manchState_ = ns;
        return result;
    }

    void addBit(bool bit) {
        if (bitCount_ >= WIRE_BITS) return;
        if (bit) bytes_[bitCount_ >> 3] |= (uint8_t)(1U << (7 - (bitCount_ & 7)));
        bitCount_++;
    }

    bool feedManchester(bool level, bool isLongPulse) {
        int event;
        if (isLongPulse) event = level ? ME_LongHigh : ME_LongLow;
        else             event = level ? ME_ShortHigh : ME_ShortLow;
        bool dataBit;
        if (manchAdvance(event, dataBit)) {
            addBit(dataBit);
            if (bitCount_ == WIRE_BITS) return report();
        }
        return false;
    }

    static bool frameValid(const uint8_t* raw) {
        uint32_t uid = ((uint32_t)raw[0] << 24) | ((uint32_t)raw[1] << 16) |
                       ((uint32_t)raw[2] << 8) | raw[3];
        return uid != 0 && uid != 0xFFFFFFFFu;
    }

    // Returns true when a full, valid frame is assembled into result_.
    bool report() {
        if (bitCount_ < WIRE_BITS) return false;
        if (!frameValid(bytes_)) return false;

        uint64_t data = 0;
        for (int i = 0; i < 8; i++) data = (data << 8) | bytes_[i];
        uint64_t data2 = 0;
        for (int i = 8; i < 14; i++) data2 = (data2 << 8) | bytes_[i];  // 48 bits

        result_.data = data;
        result_.data2 = data2;
        result_.dataBits = WIRE_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = (uint32_t)(data >> 32);              // UID = b0..b3
        result_.button = bytes_[4];
        result_.counter = ((uint16_t)bytes_[5] << 8) | bytes_[6];
        result_.crc = bytes_[7];                              // display-only sum
        result_.crcValid = true;
        result_.encrypted = false;
        result_.canEmulate = false;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPMercedes)
