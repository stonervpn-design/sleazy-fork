#pragma once
/**
 * @file PPMic6sc2.h
 * @brief Microchip 6SC2 car remote decoder (decode-only).
 *
 * OOK Manchester (zero-bit). te_short=250us (half-bit clock), te_long=500us,
 * te_delta=100us, 64-bit payload. Upstream is 315.1 MHz AM (frequency left at
 * PP default per spec; note it is 315 MHz, not 433). Up to 88 bits / 11 bytes:
 *   b[0..1]  raw preamble 0x55 0x54
 *   b[2..5]  32-bit encrypted rolling code (reverse8 per byte, big-endian)
 *   b[6]     reverse8 -> low nibble button
 *   b[7..8]  16-bit sequence (reverse8(b8)<<8 | reverse8(b7))
 *   b[9]     checksum ; b[10] trailing (0 for 80-bit frame)
 * Integrity: XOR of b[2..10] == 0. Rolling-code fob, upstream has a NULL
 * encoder (no TX) — decode-only. Manchester slicer + state machine inlined from
 * Valkyrie toolbox/manchester_decoder.c. Ported faithfully from mic6sc2.c.
 */

#include "PPProtocol.h"

class PPMic6sc2 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Microchip 6SC2";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 100, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
        manchesterState_ = MStateMid1;
        softClear();
    }

    bool feed(bool level, uint32_t duration) override {
        int event = manchesterEvent(level, duration);

        if (event == MEvReset) {
            // Inter-frame gap / end of transmission.
            bool ok = processFrame();
            softReset();
            return ok;
        }

        bool dataBit = false;
        if (!manchesterAdvance(event, dataBit)) {
            return false;
        }

        // Append bit MSB-first into the frame byte buffer.
        if (bitCount_ < MAX_BITS) {
            if (dataBit) {
                frame_[bitCount_ >> 3] |= (uint8_t)(1U << (7U - (bitCount_ & 7U)));
            }
            bitCount_++;
        }

        // Sync gate on the fixed preamble.
        if (bitCount_ == 16) {
            if (frame_[0] != 0x55 || frame_[1] != 0x54) {
                softReset();
                return false;
            }
        }

        // Full-length frame: validate and emit, then realign for the repeat.
        if (bitCount_ >= MAX_BITS) {
            bool ok = processFrame();
            softReset();
            return ok;
        }
        return false;
    }

private:
    static constexpr uint16_t MAX_BYTES = 11;  // 88 bits
    static constexpr uint16_t MAX_BITS  = 88;
    static constexpr uint16_t MIN_BITS  = 80;  // b[0..9], b[10]=0

    uint8_t frame_[MAX_BYTES] = {0};
    uint16_t bitCount_ = 0;

    // Manchester state machine (toolbox/manchester_decoder.c).
    enum {
        MEvShortLow = 0,
        MEvShortHigh = 2,
        MEvLongLow = 4,
        MEvLongHigh = 6,
        MEvReset = 8,
    };
    enum {
        MStateStart1 = 0,
        MStateMid1 = 1,
        MStateMid0 = 2,
        MStateStart0 = 3,
    };
    int manchesterState_ = MStateMid1;

    int manchesterEvent(bool level, uint32_t duration) {
        auto& t = getTiming();
        if (DURATION_DIFF(duration, t.te_short) < t.te_delta)
            return level ? MEvShortLow : MEvShortHigh;
        if (DURATION_DIFF(duration, t.te_long) < t.te_delta)
            return level ? MEvLongLow : MEvLongHigh;
        return MEvReset;
    }

    // Returns true when a data bit is produced; writes it to `data`.
    bool manchesterAdvance(int event, bool& data) {
        static const uint8_t transitions[] = {0b00000001, 0b10010001, 0b10011011, 0b11111011};
        bool result = false;
        int newState;
        if (event == MEvReset) {
            newState = MStateMid1;
        } else {
            newState = (transitions[manchesterState_] >> event) & 0x3;
            if (newState == manchesterState_) {
                newState = MStateMid1;
            } else if (newState == MStateMid0) {
                data = false;
                result = true;
            } else if (newState == MStateMid1) {
                data = true;
                result = true;
            }
        }
        manchesterState_ = newState;
        return result;
    }

    void softClear() {
        for (uint16_t i = 0; i < MAX_BYTES; i++) frame_[i] = 0;
        bitCount_ = 0;
    }

    void softReset() {
        softClear();
        bool tmp = false;
        manchesterAdvance(MEvReset, tmp);  // reset Manchester state
    }

    static uint8_t rev8(uint8_t v) { return pp_reverse8(v); }

    bool processFrame() {
        if (bitCount_ < MIN_BITS) return false;
        const uint8_t* b = frame_;

        if (b[0] != 0x55 || b[1] != 0x54) return false;

        // Integrity: XOR of b[2..10] must be zero.
        uint8_t xorSum = 0;
        for (uint8_t i = 2; i < 11; i++) xorSum ^= b[i];
        if (xorSum != 0) return false;

        uint32_t encrypted = ((uint32_t)rev8(b[5]) << 24) |
                             ((uint32_t)rev8(b[4]) << 16) |
                             ((uint32_t)rev8(b[3]) << 8) |
                             (uint32_t)rev8(b[2]);
        uint8_t button = rev8(b[6]) & 0x0F;
        uint16_t sequence = (uint16_t)((rev8(b[8]) << 8) | rev8(b[7]));

        // Core payload bytes b[2..9] big-endian as the 64-bit key.
        uint64_t data = 0;
        for (uint8_t i = 2; i < 10; i++) data = (data << 8) | b[i];

        result_.protocolName = PROTOCOL_NAME;
        result_.data = data;
        result_.dataBits = 64;
        result_.serial = encrypted;
        result_.button = button;
        result_.counter = sequence;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPMic6sc2)
