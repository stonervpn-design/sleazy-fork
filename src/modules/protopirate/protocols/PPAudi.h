#pragma once
/**
 * @file PPAudi.h
 * @brief Audi (Pandora) key fob protocol decoder/encoder.
 *
 * PWM/OOK (AM650), Te=550µs: bit1 = HIGH 1100 / LOW 550, bit0 = HIGH 550 / LOW 1100.
 * Header HIGH 2500 / LOW 850, 64 data bits = 8 bytes LSB-first within each byte.
 * Payload: b0..b2 = UID/serial, b3..b5 = scrambled rolling payload (4-round
 * carry-chain scramble + parity), b6 = button, b7 = checksum.
 * The scramble is fully invertible (ported from audi.c), so plaintext counter is
 * recovered on decode. On-wire bytes are stored verbatim so TX replays the wire.
 * Ported from Valkyrie audi.c (decoder + documented wire; encoder is replay).
 */

#include "PPProtocol.h"
#include "PPCommon.h"
#include <cstring>

class PPAudi : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Audi";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_SHORT, TE_LONG, TE_DELTA, WIRE_BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
        dataReset();
        lastRawValid_ = false;
        parityOk_ = false;
        memset(rawData_, 0, sizeof(rawData_));
        memset(lastRawData_, 0, sizeof(lastRawData_));
    }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            if (level && duration >= HEADER_MIN_US) {
                parserStep_ = StepHeaderLow;
            }
            break;

        case StepHeaderLow:
            if (!level && DURATION_DIFF(duration, HEADER_LOW) < TE_DELTA * 2U) {
                parserStep_ = StepData;
                dataReset();
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepData:
            if (level) {
                if (duration >= HEADER_MIN_US) {
                    bool got = report();
                    parserStep_ = StepHeaderLow;
                    return got;
                }
                if (isShort(duration) || isLong(duration)) {
                    pendingHigh_ = duration;
                    haveHigh_ = true;
                } else {
                    bool got = report();
                    dataReset();
                    parserStep_ = StepReset;
                    return got;
                }
            } else {
                if (!haveHigh_) {
                    bool got = report();
                    dataReset();
                    parserStep_ = StepReset;
                    return got;
                }
                haveHigh_ = false;

                const bool highLong = isLong(pendingHigh_);
                const bool highShort = isShort(pendingHigh_);
                const bool lowLong = isLong(duration);
                const bool lowShort = isShort(duration);

                if (highLong && lowShort) {
                    addWireBit(true);
                } else if (highShort && lowLong) {
                    addWireBit(false);
                } else if (highShort && !lowShort && !lowLong) {
                    addWireBit(false);
                    bool got = report();
                    dataReset();
                    parserStep_ = StepReset;
                    return got;
                } else {
                    bool got = report();
                    dataReset();
                    parserStep_ = StepReset;
                    return got;
                }

                if (bitCount_ == WIRE_BITS) {
                    bool got = report();
                    dataReset();
                    parserStep_ = StepReset;
                    return got;
                }
            }
            break;
        }
        return false;
    }

    // TX: replay the stored on-wire (scrambled) bytes. Wire format is fully
    // documented and verified in audi.c; this reproduces it per-repeat x5.
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> pulses;
        uint8_t bytes[WIRE_BYTES];
        for (int i = 0; i < (int)WIRE_BYTES; i++) {
            bytes[i] = (uint8_t)(r.data >> (8 * (WIRE_BYTES - 1 - i)));
        }
        for (int rep = 0; rep < REPEATS; rep++) {
            pulses.push_back({(int32_t)HEADER_HIGH});
            pulses.push_back({-(int32_t)HEADER_LOW});
            for (uint16_t b = 0; b < WIRE_BITS; b++) {
                bool bit = (bytes[b >> 3] >> (b & 7)) & 1;  // LSB-first per byte
                if (bit) {
                    pulses.push_back({(int32_t)TE_LONG});
                    pulses.push_back({-(int32_t)TE_SHORT});
                } else {
                    pulses.push_back({(int32_t)TE_SHORT});
                    pulses.push_back({-(int32_t)TE_LONG});
                }
            }
            pulses.push_back({-(int32_t)GAP_US});
        }
        return pulses;
    }

private:
    static constexpr uint32_t TE_SHORT = 550U;
    static constexpr uint32_t TE_LONG = 1100U;
    static constexpr uint32_t TE_DELTA = 137U;
    static constexpr uint32_t HEADER_HIGH = 2500U;
    static constexpr uint32_t HEADER_LOW = 850U;
    static constexpr uint32_t GAP_US = 850U;
    static constexpr uint32_t HEADER_MIN_US = 1900U;
    static constexpr uint16_t WIRE_BYTES = 8U;
    static constexpr uint16_t WIRE_BITS = 64U;
    static constexpr int REPEATS = 5;
    static constexpr uint8_t SCRAMBLE_ROUNDS = 4U;

    enum {
        StepReset = 0,
        StepHeaderLow,
        StepData,
    };

    uint32_t pendingHigh_ = 0;
    bool haveHigh_ = false;
    uint8_t bytes_[WIRE_BYTES] = {0};
    uint16_t bitCount_ = 0;
    uint8_t rawData_[WIRE_BYTES] = {0};
    uint8_t lastRawData_[WIRE_BYTES] = {0};
    bool lastRawValid_ = false;
    bool parityOk_ = false;

    static bool isShort(uint32_t d) { return DURATION_DIFF(d, TE_SHORT) < TE_DELTA; }
    static bool isLong(uint32_t d) { return DURATION_DIFF(d, TE_LONG) < TE_DELTA; }

    void dataReset() {
        bitCount_ = 0;
        haveHigh_ = false;
        pendingHigh_ = 0;
        memset(bytes_, 0, sizeof(bytes_));
    }

    void addWireBit(bool bit) {
        if (bitCount_ >= WIRE_BITS) return;
        if (bit) bytes_[bitCount_ >> 3] |= (uint8_t)(1U << (bitCount_ & 7));
        bitCount_++;
    }

    static uint8_t bitAt(uint8_t x, uint8_t n) { return (uint8_t)((x >> n) & 1U); }

    static uint8_t parity(uint8_t b3, uint8_t b4, uint8_t b5) {
        return (uint8_t)(bitAt(b3, 3) ^ bitAt(b4, 4) ^ bitAt(b4, 6) ^ bitAt(b4, 7) ^
                         bitAt(b5, 4) ^ bitAt(b5, 7));
    }

    // One inverse scramble iteration over {b3,b4,b5}. Returns parity self-check.
    static bool unscrambleIteration(uint8_t block[3]) {
        const uint8_t o0 = block[0];
        const uint8_t o1 = block[1];
        const uint8_t o2 = block[2];
        const uint8_t p = (uint8_t)(o0 & 1U);

        const uint8_t in0 = (uint8_t)(((o0 >> 1) & 0x7FU) | ((o1 & 1U) << 7));
        const uint8_t in1 = (uint8_t)(((o1 >> 1) & 0x7FU) | ((o2 & 1U) << 7));
        uint8_t in2Low7 = (uint8_t)((o2 >> 1) & 0x7FU);

        const uint8_t known = (uint8_t)(bitAt(in0, 3) ^ bitAt(in1, 4) ^ bitAt(in1, 6) ^
                                        bitAt(in1, 7) ^ bitAt(in2Low7, 4));
        const uint8_t in2Bit7 = (uint8_t)(p ^ known);
        const uint8_t in2 = (uint8_t)(in2Low7 | (in2Bit7 << 7));

        block[0] = in0;
        block[1] = in1;
        block[2] = in2;
        return parity(in0, in1, in2) == p;
    }

    static bool decryptBlock(uint8_t raw[WIRE_BYTES]) {
        uint8_t block[3] = {raw[3], raw[4], raw[5]};
        bool ok = true;
        for (uint8_t r = 0; r < SCRAMBLE_ROUNDS; r++) {
            ok = unscrambleIteration(block) && ok;
        }
        raw[3] = block[0];
        raw[4] = block[1];
        raw[5] = block[2];
        return ok;
    }

    static uint32_t uid(const uint8_t raw[WIRE_BYTES]) {
        return ((uint32_t)raw[0] << 16U) | ((uint32_t)raw[1] << 8U) | raw[2];
    }

    static bool frameValid(const uint8_t raw[WIRE_BYTES]) {
        const uint32_t u = uid(raw);
        return u != 0U && u != 0xFFFFFFU;
    }

    // Returns true if a new (non-duplicate) valid frame was captured.
    bool report() {
        if (bitCount_ < WIRE_BITS) return false;
        if (!frameValid(bytes_)) return false;
        if (lastRawValid_ && memcmp(lastRawData_, bytes_, WIRE_BYTES) == 0) return false;

        memcpy(rawData_, bytes_, WIRE_BYTES);
        memcpy(lastRawData_, bytes_, WIRE_BYTES);
        lastRawValid_ = true;

        uint8_t plain[WIRE_BYTES];
        memcpy(plain, rawData_, WIRE_BYTES);
        parityOk_ = decryptBlock(plain);

        uint64_t data = 0;
        for (int i = 0; i < (int)WIRE_BYTES; i++) data = (data << 8) | rawData_[i];

        result_.data = data;
        result_.dataBits = WIRE_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = uid(rawData_);
        result_.button = rawData_[6];
        result_.counter = (uint32_t)(((uint16_t)plain[3] << 8U) | plain[4]);
        result_.crc = rawData_[7];
        result_.crcValid = parityOk_;
        result_.encrypted = true;
        result_.canEmulate = true;
        result_.type = "Audi";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPAudi)
