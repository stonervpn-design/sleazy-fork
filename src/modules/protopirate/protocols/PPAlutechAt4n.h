#pragma once
/**
 * @file PPAlutechAt4n.h
 * @brief Alutech AT-4N rolling-code gate fob decoder (decode-only).
 *
 * PWM: te_short=400us, te_long=800us, te_delta=140us, 72-bit.
 * Header = >9 te_short HIGH pulses then a ~te_short*10 gap, then 72 PWM bits:
 * bit 1 = te_short HIGH + te_long LOW, bit 0 = te_long HIGH + te_short LOW; a
 * gap >= te_short*2+te_delta ends the frame. The 72 bits split into a 64-bit
 * encrypted payload followed by an 8-bit trailing CRC. The frame is accepted
 * only when the trailing byte equals reverse8(crc8_0x31(reverse64(payload))),
 * matching the upstream callback gate.
 *
 * Recovering serial/counter requires the Alutech "rainbow table" (a 32-byte
 * magic-constant block the TEA-style decrypt is seeded with). The upstream .c
 * decoder itself does NOT recover them — decryption happens only in its encoder
 * (gen_data) using that table — so this faithful decode-only port exposes the
 * validated 64-bit payload + CRC and sets encrypted=true. Upstream TX is an
 * external host encode_plugin (enc_alutech_at_4n), so TX is NOT ported.
 * Ported from Valkyrie alutech_at_4n.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPAlutechAt4n : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Alutech AT-4N";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {400, 800, 140, 72};
        return t;
    }

    void reset() override {
        resetDecoder();
        payload_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (level && DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                parserStep_ = StepCheckPreambula;
                headerCount_++;
            }
            break;

        case StepCheckPreambula:
            if (!level && DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                parserStep_ = StepReset;
                break;
            }
            if ((headerCount_ > 9) &&
                DURATION_DIFF(duration, t.te_short * 10) < t.te_delta * 10) {
                parserStep_ = StepSaveDuration;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
                headerCount_ = 0;
            }
            break;

        case StepSaveDuration:
            if (level) {
                teLast_ = duration;
                parserStep_ = StepCheckDuration;
            }
            break;

        case StepCheckDuration:
            if (!level) {
                if (duration >= (t.te_short * 2 + t.te_delta)) {
                    // Final bit, decided from te_last alone.
                    if (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) {
                        addBit(1);
                    } else if (DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 2) {
                        addBit(0);
                    }
                    parserStep_ = StepReset;
                    bool found = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        uint8_t rxCrc = (uint8_t)(decodeData_ & 0xFF);
                        uint8_t calcCrc = (uint8_t)pp_reverse8(crc8(pp_reverse64(payload_)));
                        if ((lastPayload_ != payload_) && (calcCrc == rxCrc)) {
                            lastPayload_ = payload_;
                            crcIn_ = rxCrc;
                            found = extractData();
                        }
                    }
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    headerCount_ = 0;
                    payload_ = 0;
                    if (found) return true;
                } else if ((DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                           (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2)) {
                    addBit(1);
                    if (decodeCountBit_ == 64) { payload_ = decodeData_; decodeData_ = 0; }
                    parserStep_ = StepSaveDuration;
                } else if ((DURATION_DIFF(teLast_, t.te_long) < t.te_delta * 2) &&
                           (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    addBit(0);
                    if (decodeCountBit_ == 64) { payload_ = decodeData_; decodeData_ = 0; }
                    parserStep_ = StepSaveDuration;
                } else {
                    parserStep_ = StepReset;
                    headerCount_ = 0;
                }
            } else {
                parserStep_ = StepReset;
                headerCount_ = 0;
            }
            break;
        }
        return false;
    }

private:
    uint64_t payload_ = 0;       // first 64 bits (encrypted)
    uint64_t lastPayload_ = 0;
    uint8_t  crcIn_ = 0;

    enum {
        StepReset = 0,
        StepCheckPreambula,
        StepSaveDuration,
        StepCheckDuration,
    };

    // CRC-8 poly 0x31 over the 8 little-endian bytes of `data`
    // (alutech_at_4n.c subghz_protocol_alutech_at_4n_crc).
    static uint8_t crc8(uint64_t data) {
        uint8_t crc = 0xFF;
        for (uint8_t y = 0; y < 8; y++) {
            crc = crc ^ (uint8_t)(data >> (y * 8));
            for (uint8_t i = 0; i < 8; i++) {
                if (crc & 0x80) { crc <<= 1; crc ^= 0x31; }
                else crc <<= 1;
            }
        }
        return crc;
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = payload_;
        result_.dataBits = 72;
        result_.crc = crcIn_;
        result_.crcValid = true;
        result_.encrypted = true;
        result_.canEmulate = false;
        result_.type = PROTOCOL_NAME;
        // serial/counter require the Alutech rainbow table (absent in pp); the
        // upstream .c decoder likewise does not recover them here.
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPAlutechAt4n)
