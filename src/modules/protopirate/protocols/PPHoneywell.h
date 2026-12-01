#pragma once
/**
 * @file PPHoneywell.h
 * @brief Honeywell security sensor decoder (Manchester, CRC-checked).
 *
 * Manchester-coded, te_short=143us, te_long=280us, te_delta=51us.
 * Shifts bits until a 16-bit preamble (0x3FFE/0x7FFE/0xFFFE) aligns, then
 * validates a CRC16 over the 32-bit payload (poly 0x8050 for channels
 * 2/4/A, 0x8005 for channel 8). On success the fields are repacked into a
 * 64-bit value exactly as upstream. Decode-only: the Manchester framing is
 * ported inline (no Flipper toolbox dependency); upstream TX is an external
 * enc_honeywell plugin and the CRC repack is not re-synthesised here.
 * Ported from Valkyrie honeywell.c (name "Honeywell Sec").
 */

#include "PPProtocol.h"

class PPHoneywell : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Honeywell Sec";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {143, 280, 51, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
        manchesterState_ = MSMid1;
        packed_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        int event = MEReset;
        if (!level) {
            if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                event = MEShortLow;
            } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2) {
                event = MELongLow;
            }
        } else {
            if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                event = MEShortHigh;
            } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2) {
                event = MELongHigh;
            }
        }

        if (event != MEReset) {
            bool data = false;
            if (manchesterAdvance((uint8_t)event, &data)) {
                if (addBitAndCheck(data)) {
                    return extractData();
                }
            }
        } else {
            decodeData_ = 0;
            decodeCountBit_ = 0;
        }
        return false;
    }

private:
    // Manchester event/state enums (from Flipper toolbox manchester_decoder.h)
    enum { MEShortLow = 0, MEShortHigh = 2, MELongLow = 4, MELongHigh = 6, MEReset = 8 };
    enum { MSStart1 = 0, MSMid1 = 1, MSMid0 = 2, MSStart0 = 3 };

    uint8_t  manchesterState_ = MSMid1;
    uint64_t packed_          = 0;

    // Direct port of manchester_advance(): returns true if a data bit was produced.
    bool manchesterAdvance(uint8_t event, bool* data) {
        static const uint8_t transitions[] = {0b00000001, 0b10010001, 0b10011011, 0b11111011};
        bool result = false;
        uint8_t newState = (uint8_t)((transitions[manchesterState_] >> event) & 0x3);
        if (newState == manchesterState_) {
            newState = MSMid1;
        } else if (newState == MSMid0) {
            if (data) *data = false;
            result = true;
        } else if (newState == MSMid1) {
            if (data) *data = true;
            result = true;
        }
        manchesterState_ = newState;
        return result;
    }

    static uint16_t crc16(const uint8_t message[], unsigned nBytes,
                          uint16_t polynomial, uint16_t init) {
        uint16_t remainder = init;
        for (unsigned byte = 0; byte < nBytes; ++byte) {
            remainder ^= (uint16_t)(message[byte] << 8);
            for (unsigned bit = 0; bit < 8; ++bit) {
                if (remainder & 0x8000) {
                    remainder = (uint16_t)((remainder << 1) ^ polynomial);
                } else {
                    remainder = (uint16_t)(remainder << 1);
                }
            }
        }
        return remainder;
    }

    // Port of subghz_protocol_decoder_honeywell_addbit(): shifts bit in,
    // returns true when a full, CRC-valid frame is captured (packed_ set).
    bool addBitAndCheck(bool data) {
        decodeData_ = (decodeData_ << 1) | (data ? 1 : 0);
        decodeCountBit_++;

        if (decodeCountBit_ < 62) {
            return false;
        }

        uint16_t preamble = (uint16_t)((decodeData_ >> 48) & 0xFFFF);
        if (preamble == 0b0011111111111110 || preamble == 0b0111111111111110 ||
            preamble == 0b1111111111111110) {
            uint8_t datatocrc[4];
            datatocrc[0] = (uint8_t)((decodeData_ >> 40) & 0xFF);
            datatocrc[1] = (uint8_t)((decodeData_ >> 32) & 0xFF);
            datatocrc[2] = (uint8_t)((decodeData_ >> 24) & 0xFF);
            datatocrc[3] = (uint8_t)((decodeData_ >> 16) & 0xFF);
            uint8_t channel = (uint8_t)((decodeData_ >> 44) & 0xF);
            uint16_t crc_calc = 0;
            if (channel == 0x2 || channel == 0x4 || channel == 0xA) {
                crc_calc = crc16(datatocrc, 4, 0x8050, 0);
            } else if (channel == 0x8) {
                crc_calc = crc16(datatocrc, 4, 0x8005, 0);
            } else {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                return false;
            }
            uint16_t crc = (uint16_t)(decodeData_ & 0xFFFF);
            if (crc == crc_calc) {
                uint64_t d = decodeData_;
                packed_ =
                    ((((((uint64_t)0xFF << 16) | ((d >> 40) & 0xFFFF)) << 16) |
                      ((d >> 24) & 0xFFFF))
                     << 16 |
                     ((d >> 8) & 0xFFFF))
                        << 8 |
                    (d & 0xFF);
                decodeData_ = 0;
                decodeCountBit_ = 0;
                return true;
            } else {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                return false;
            }
        } else if (decodeCountBit_ >= 64) {
            decodeData_ = 0;
            decodeCountBit_ = 0;
            return false;
        }
        return false;
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = packed_;
        result_.dataBits = 64;
        result_.serial = 0;   // upstream field split lives in the display plugin
        result_.button = 0;
        result_.counter = 0;
        result_.crc = (uint8_t)(packed_ & 0xFF);
        result_.crcValid = true;   // only reached after CRC16 match
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        result_.type = "Honeywell Sec";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPHoneywell)
