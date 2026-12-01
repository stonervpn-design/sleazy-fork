#pragma once
/**
 * @file PPHormannBisecur.h
 * @brief Hormann BiSecur rolling-code remote decoder (decode-only).
 *
 * 868 MHz 2-FSK, Manchester-encoded with a BiSecur-specific Manchester state
 * machine: te_short=208us, te_long=416us, te_delta=104us, 176-bit (22 bytes).
 * Preamble = alternating short pulses, one very-long HIGH (te_long*4), then three
 * alternating te_long pulses, then 176 Manchester bits packed MSB-first into a
 * 22-byte buffer. A frame is emitted only if the trailing CRC-8 (data[21])
 * validates: type 0x50 => ~(crc8(data+1,20,0x07,0x00) ^ 0x55),
 *            type 0x70 => crc8le(data,21,0x07,0xFF).
 * Fields: type=data[0], serial=data[1..4], data=data[5..12], data2=data[13..20].
 * Upstream has no encoder (encoder vtable is all NULL), so TX is not applicable —
 * decode-only. Ported from Valkyrie hormann_bisecur.c (incl. its custom
 * manchester_advance_alt) + blocks/math.c crc helpers.
 *
 * NOTE: this is an FM/868 protocol; presetName is set to "FM476" as a sensible
 * default but the integrator should confirm the exact 2-FSK deviation preset.
 */

#include "PPProtocol.h"

class PPHormannBisecur : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Hormann BiSecur";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {208, 416, 104, 176};
        return t;
    }

    void reset() override {
        parserStep_ = StepReset;
        memset(data_, 0, sizeof(data_));
        bitCount_ = 0;
        manchesterStateAlt_ = MANCHESTER_RESET_STATE;
        syncCnt_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        uint32_t durationShort = t.te_short;
        uint32_t durationLong = t.te_long;
        uint32_t durationDelta = t.te_delta;
        uint32_t durationHalfShort = durationShort / 2;

        int event = MEvReset;

        switch (parserStep_) {
        case StepReset:
            if (!level &&
                DURATION_DIFF(duration, durationShort + durationHalfShort) < durationDelta) {
                parserStep_ = StepPreambleAltShort;
            }
            break;

        case StepPreambleAltShort:
            if (DURATION_DIFF(duration, durationShort) < durationDelta) {
                break;
            }
            if (level && DURATION_DIFF(duration, durationLong * 4) < durationDelta) {
                parserStep_ = StepPreambleHighVeryLong;
                break;
            }
            parserStep_ = StepReset;
            break;

        case StepPreambleHighVeryLong:
            if (!level && DURATION_DIFF(duration, durationLong) < durationDelta) {
                syncCnt_ = 3;
                parserStep_ = StepPreambleAltLong;
                break;
            }
            parserStep_ = StepReset;
            break;

        case StepPreambleAltLong:
            if (level == (bool)((syncCnt_-- & 1)) &&
                DURATION_DIFF(duration, durationLong) < durationDelta) {
                if (!syncCnt_) {
                    manchesterStateAlt_ = MANCHESTER_RESET_STATE; // prime (Reset event)
                    parserStep_ = StepFoundData;
                }
                break;
            }
            parserStep_ = StepReset;
            break;

        case StepFoundData:
            if (DURATION_DIFF(duration, durationShort) < durationDelta ||
                (bitCount_ == getTiming().min_count_bit - 1 && duration > durationShort)) {
                event = !level ? MEvShortHigh : MEvShortLow;
            }
            if (DURATION_DIFF(duration, durationLong) < durationDelta) {
                event = !level ? MEvLongHigh : MEvLongLow;
            }

            if (event == MEvReset) {
                reset();
            } else {
                bool newLevel = false;
                if (manchesterAdvanceAlt(event, newLevel)) {
                    if (addBitBisecur(newLevel)) {
                        return true;
                    }
                }
            }
            break;
        }
        return false;
    }

private:
    uint8_t data_[22] = {0};
    uint32_t bitCount_ = 0;
    uint8_t syncCnt_ = 0;
    uint8_t type_ = 0;
    uint8_t crc_ = 0;

    enum {
        StepReset = 0,
        StepPreambleAltShort,
        StepPreambleHighVeryLong,
        StepPreambleAltLong,
        StepFoundData,
    };

    // Manchester events (match toolbox ManchesterEvent values)
    enum {
        MEvShortLow = 0,
        MEvShortHigh = 2,
        MEvLongLow = 4,
        MEvLongHigh = 6,
        MEvReset = 8,
    };
    // Manchester states (match toolbox ManchesterState)
    enum {
        MStateStart1 = 0,
        MStateMid1 = 1,
        MStateMid0 = 2,
        MStateStart0 = 3,
    };
    static constexpr int MANCHESTER_RESET_STATE = MStateMid1;
    int manchesterStateAlt_ = MANCHESTER_RESET_STATE;

    // Ported verbatim from hormann_bisecur.c manchester_advance_alt().
    bool manchesterAdvanceAlt(int event, bool& data) {
        bool result = false;
        int newState = MANCHESTER_RESET_STATE;

        if (event == MEvReset) {
            newState = MANCHESTER_RESET_STATE;
        } else if (manchesterStateAlt_ == MStateStart1) {
            if (event == MEvShortLow) {
                newState = MStateMid1;
                result = true;
                data = false;
            } else if (event == MEvLongLow) {
                newState = MStateStart0;
                result = true;
                data = false;
            } else {
                newState = MANCHESTER_RESET_STATE;
            }
        } else if (manchesterStateAlt_ == MStateMid1) {
            if (event == MEvShortHigh) {
                newState = MStateStart1;
            } else if (event == MEvShortLow) {
                newState = MStateStart0;
            } else {
                newState = MANCHESTER_RESET_STATE;
            }
        } else if (manchesterStateAlt_ == MStateStart0) {
            if (event == MEvShortHigh) {
                newState = MStateMid0;
                result = true;
                data = true;
            } else if (event == MEvLongHigh) {
                newState = MStateStart1;
                result = true;
                data = true;
            } else {
                newState = MANCHESTER_RESET_STATE;
            }
        } else if (manchesterStateAlt_ == MStateMid0) {
            if (event == MEvShortLow) {
                newState = MStateStart0;
            } else if (event == MEvShortHigh) {
                newState = MStateStart1;
            } else {
                newState = MANCHESTER_RESET_STATE;
            }
        }

        manchesterStateAlt_ = newState;
        return result;
    }

    // Returns true when a complete, CRC-valid 176-bit frame is ready.
    bool addBitBisecur(bool level) {
        if (bitCount_ >= getTiming().min_count_bit) {
            return false;
        }
        if (level) {
            uint8_t byteIndex = bitCount_ / 8;
            uint8_t bitIndex = bitCount_ % 8;
            data_[byteIndex] |= 1 << (7 - bitIndex);
        }
        bitCount_++;

        if (bitCount_ >= getTiming().min_count_bit) {
            parseData();
            if (!checkCrc()) {
                reset();
                return false;
            }
            return extractData();
        }
        return false;
    }

    void parseData() {
        type_ = data_[0];

        uint32_t serial = 0;
        for (uint8_t i = 1; i < 5; i++) serial = (serial << 8) | data_[i];

        uint64_t d = 0;
        for (uint8_t i = 5; i < 13; i++) d = (d << 8) | data_[i];

        uint64_t d2 = 0;
        for (uint8_t i = 13; i < 21; i++) d2 = (d2 << 8) | data_[i];

        crc_ = data_[21];

        result_.serial = serial;
        result_.data = d;
        result_.data2 = d2;
    }

    bool checkCrc() {
        if (type_ != 0x50 && type_ != 0x70) return false;
        return calcCrc() == crc_;
    }

    uint8_t calcCrc() const {
        switch (type_) {
        case 0x50:
            return (uint8_t)(~(crc8(data_ + 1, 20, 0x07, 0x00) ^ 0x55));
        case 0x70:
            return crc8le(data_, 21, 0x07, 0xFF);
        }
        return 0;
    }

    static uint8_t crc8(const uint8_t* message, size_t size, uint8_t poly, uint8_t init) {
        uint8_t remainder = init;
        for (size_t b = 0; b < size; ++b) {
            remainder ^= message[b];
            for (uint8_t bit = 0; bit < 8; ++bit) {
                if (remainder & 0x80) remainder = (remainder << 1) ^ poly;
                else remainder = (remainder << 1);
            }
        }
        return remainder;
    }

    static uint8_t crc8le(const uint8_t* message, size_t size, uint8_t poly, uint8_t init) {
        uint8_t remainder = pp_reverse8(init);
        poly = pp_reverse8(poly);
        for (size_t b = 0; b < size; ++b) {
            remainder ^= message[b];
            for (uint8_t bit = 0; bit < 8; ++bit) {
                if (remainder & 1) remainder = (remainder >> 1) ^ poly;
                else remainder = (remainder >> 1);
            }
        }
        return remainder;
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.dataBits = 176;
        result_.crc = crc_;
        result_.crcValid = true;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = (type_ == 0x50) ? "Type 0x50"
                     : (type_ == 0x70) ? "Type 0x70"
                                       : PROTOCOL_NAME;
        result_.presetName = "FM476";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPHormannBisecur)
