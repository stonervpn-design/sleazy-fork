#pragma once
/**
 * @file PPAudiV1.h
 * @brief Audi/VAG V1 key fob protocol decoder (88-bit).
 *
 * Manchester, 260/520µs, SYNC ~3000µs LOW, HEADER ~2000µs HIGH, >=20 short
 * preamble pairs, trigger LONG, then 88 Manchester data bits.
 * Frame: [Serial:32][Button:8][Hop:48]. Button upper nibble = ID (0xE=Lock,
 * 0xB=Unlock); 8-bit counter split across hop bits {42..47} and button low bits.
 * Hop is a Feistel cipher with unknown lookup tables — not recoverable from the
 * .c (roundtrip prediction table lives in an external plugin). Decode-only:
 * serial/button/counter exposed, raw hop preserved. No simple encoder upstream.
 * Ported from Valkyrie audi_v1.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPAudiV1 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Audi V1";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_SHORT, TE_LONG, TE_DELTA, DATA_BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
        preambleCount_ = 0;
        data64_ = 0;
        remaining_ = 0;
        hop_ = 0;
        btnByte_ = 0;
        fmanch_ = 1;  // Manchester reset -> Mid1
    }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            if (!level && DURATION_DIFF(duration, TE_SYNC) <= TE_SYNC_DELTA) {
                parserStep_ = StepWaitHeader;
            }
            break;

        case StepWaitHeader:
            if (level && DURATION_DIFF(duration, TE_HEADER) <= TE_HEADER_DELTA) {
                parserStep_ = StepPreamble;
                preambleCount_ = 0;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepPreamble:
            if (DURATION_DIFF(duration, TE_SHORT) <= TE_DELTA) {
                preambleCount_++;
            } else if (DURATION_DIFF(duration, TE_LONG) <= TE_DELTA &&
                       preambleCount_ >= PREAMBLE_COUNT) {
                parserStep_ = StepData;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                data64_ = 0;
                remaining_ = 0;
                fmanch_ = 1;  // reset
                // process trigger LONG as separator (advance state, discard bit)
                bool d;
                manchAdvance(level ? 6 : 4, d);
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepData: {
            int event = -1;
            if (DURATION_DIFF(duration, TE_SHORT) <= TE_DELTA) {
                event = level ? 2 : 0;  // ShortHigh : ShortLow
            } else if (DURATION_DIFF(duration, TE_LONG) <= TE_DELTA) {
                event = level ? 6 : 4;  // LongHigh : LongLow
            }

            if (event >= 0) {
                bool bit;
                if (manchAdvance(event, bit)) {
                    decodeData_ = (decodeData_ << 1) | (bit ? 1 : 0);
                    decodeCountBit_++;
                    if (decodeCountBit_ == 64) {
                        data64_ = decodeData_;
                        decodeData_ = 0;
                    }
                }
            }

            if (decodeCountBit_ > DATA_BITS) {
                parserStep_ = StepReset;
                decodeData_ = 0;
                decodeCountBit_ = 0;
                break;
            }

            // Gap / invalid timing ends the data phase.
            if (event < 0) {
                bool done = false;
                if (decodeCountBit_ == DATA_BITS) {
                    done = checkComplete();
                }
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepReset;
                return done;
            }
            break;
        }
        }
        return false;
    }

private:
    static constexpr uint32_t TE_SHORT = 260;
    static constexpr uint32_t TE_LONG = 520;
    static constexpr uint32_t TE_DELTA = 130;
    static constexpr uint32_t TE_SYNC = 3000;
    static constexpr uint32_t TE_HEADER = 2000;
    static constexpr uint32_t TE_SYNC_DELTA = 800;
    static constexpr uint32_t TE_HEADER_DELTA = 500;
    static constexpr uint32_t DATA_BITS = 88;
    static constexpr uint16_t PREAMBLE_COUNT = 20;
    static constexpr uint8_t BTN_LOCK = 0x0E;
    static constexpr uint8_t BTN_UNLOCK = 0x0B;

    enum {
        StepReset = 0,
        StepWaitHeader,
        StepPreamble,
        StepData,
    };

    uint16_t preambleCount_ = 0;
    uint64_t data64_ = 0;    // first 64 bits
    uint32_t remaining_ = 0; // remaining 24 bits
    uint64_t hop_ = 0;
    uint8_t btnByte_ = 0;

    // ──── Faithful Flipper Manchester decoder (lib/toolbox/manchester_decoder.c)
    // States Start1=0, Mid1=1, Mid0=2, Start0=3; reset -> Mid1.
    // Events ShortLow=0, ShortHigh=2, LongLow=4, LongHigh=6.
    uint8_t fmanch_ = 1;
    bool manchAdvance(int event, bool& bit) {
        static const uint8_t trans[4] = {0b00000001, 0b10010001, 0b10011011, 0b11111011};
        uint8_t ns = (uint8_t)((trans[fmanch_] >> event) & 0x3);
        if (ns == fmanch_) { fmanch_ = 1; return false; }
        fmanch_ = ns;
        if (ns == 2) { bit = false; return true; }
        if (ns == 1) { bit = true; return true; }
        return false;
    }

    static uint8_t extractCounter(uint64_t hop, uint8_t btnByte) {
        uint8_t hopBits = (hop >> 42) & 0x3F;
        uint8_t btnLo = btnByte & 0x03;
        return hopBits | (btnLo << 6);
    }

    bool checkComplete() {
        remaining_ = decodeData_ & 0xFFFFFF;
        btnByte_ = (uint8_t)((data64_ >> 24) & 0xFF);
        hop_ = ((data64_ & 0xFFFFFFULL) << 24) | remaining_;

        uint32_t serial = (uint32_t)(data64_ >> 32);
        uint8_t btnId = (btnByte_ >> 4) & 0x0F;

        if ((btnId != BTN_LOCK && btnId != BTN_UNLOCK) || serial == 0) {
            return false;
        }

        result_.data = data64_;
        result_.data2 = remaining_;
        result_.dataBits = DATA_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = serial;
        result_.button = btnId;
        result_.counter = extractCounter(hop_, btnByte_);
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = (btnId == BTN_LOCK) ? "Lock" : "Unlock";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPAudiV1)
