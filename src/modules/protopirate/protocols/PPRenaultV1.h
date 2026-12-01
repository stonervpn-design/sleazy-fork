#pragma once
/**
 * @file PPRenaultV1.h
 * @brief Renault V1 (Largus / Hitag2) key fob decoder.
 *
 * Manchester, ~125us short / ~250us long, with a per-level adaptive short/long
 * threshold. Frame = a long transit gap (LO ~1500 then HI ~1000), a 16-bit sync
 * word (0x0001 after inversion), then 64 + 24 payload bits (inverted as
 * decoded). Gated on the fixed sync word AND an XOR checksum over the 11 payload
 * bytes. The payload is raw Hitag2 ciphertext: serial and button are exposed in
 * the clear, but the rolling counter lives only in the decrypted IV (recovered
 * by an offline bruteforce not present here), so counter is reported as 0 and
 * the frame is marked encrypted. Decode-only (upstream encoder is external and
 * needs the recovered IV). Ported from Valkyrie renault_v1.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPRenaultV1 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Renault V1";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {125, 250, 100, 88};
        return t;
    }

    void reset() override {
        resetDecoder();
        sync_ = 0;
        teHi_ = TE_SEED_HI;
        teLo_ = TE_SEED_LO;
        data2_ = 0;
        manchState_ = MS_Mid1;
    }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            if ((!level) && duration >= GAP_LO_MIN && duration <= GAP_LO_MAX) {
                teLast_ = duration;
                parserStep_ = StepCheckSync;
            }
            break;

        case StepCheckSync:
            if (level && duration >= GAP_HI_MIN && duration <= GAP_HI_MAX &&
                teLast_ >= GAP_LO_MIN && teLast_ <= GAP_LO_MAX) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                manchState_ = MS_Start1; // gap ends HIGH; first sync half-bit LOW
                teHi_ = TE_SEED_HI;
                teLo_ = TE_SEED_LO;
                parserStep_ = StepDecodeData;
            } else {
                parserStep_ = StepReset;
                if ((!level) && duration >= GAP_LO_MIN && duration <= GAP_LO_MAX) {
                    teLast_ = duration;
                    parserStep_ = StepCheckSync;
                }
            }
            break;

        case StepDecodeData: {
            if (duration < PULSE_MIN) break; // envelope glitch: ignore, keep frame
            if (duration > PULSE_MAX) {
                parserStep_ = StepReset;
                if ((!level) && duration >= GAP_LO_MIN && duration <= GAP_LO_MAX) {
                    teLast_ = duration;
                    parserStep_ = StepCheckSync;
                }
                break;
            }

            uint16_t* te = level ? &teHi_ : &teLo_;
            uint32_t thr = ((uint32_t)*te * 3u) / 2u;
            if (thr < THR_MIN) thr = THR_MIN;
            if (thr > THR_MAX) thr = THR_MAX;

            int event;
            if (duration <= thr) {
                event = level ? ME_ShortHigh : ME_ShortLow;
                uint32_t upd = ((uint32_t)*te * 7u + duration) / 8u;
                if (upd < TE_TRACK_MIN) upd = TE_TRACK_MIN;
                if (upd > TE_TRACK_MAX) upd = TE_TRACK_MAX;
                *te = (uint16_t)upd;
            } else {
                event = level ? ME_LongHigh : ME_LongLow;
            }

            bool data;
            if (!manchAdvance(event, data)) break;
            decodeData_ = (decodeData_ << 1) | (data ? 1 : 0);
            decodeCountBit_++;

            if (decodeCountBit_ == SYNC_BIT_COUNT) {
                sync_ = (uint16_t)(~decodeData_);
                decodeData_ = 0;
            } else if (decodeCountBit_ == (SYNC_BIT_COUNT + DATA_1_SIZE)) {
                result_.data = ~decodeData_;
                decodeData_ = 0;
            } else if (decodeCountBit_ == (SYNC_BIT_COUNT + DATA_1_SIZE + DATA_2_SIZE)) {
                data2_ = (~decodeData_) & 0xFFFFFF;
                uint8_t family = (uint8_t)(result_.data >> 32);
                bool found = false;
                if (((sync_ & 0xFFFF) == SYNC_WORD) && ((family & 0xF0) != 0x30) &&
                    payloadCrcOk(result_.data, data2_)) {
                    fillFields();
                    found = true;
                }
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepReset;
                if (found) return true;
            }
            break;
        }
        }
        return false;
    }

private:
    static constexpr uint32_t GAP_LO_MIN = 1150, GAP_LO_MAX = 2200;
    static constexpr uint32_t GAP_HI_MIN = 800,  GAP_HI_MAX = 1150;
    static constexpr uint32_t PULSE_MIN = 50, PULSE_MAX = 520;
    static constexpr uint16_t TE_SEED_HI = 120, TE_SEED_LO = 150;
    static constexpr uint16_t TE_TRACK_MIN = 70, TE_TRACK_MAX = 185;
    static constexpr uint32_t THR_MIN = 150, THR_MAX = 210;
    static constexpr uint32_t SYNC_BIT_COUNT = 16;
    static constexpr uint32_t DATA_1_SIZE = 64;
    static constexpr uint32_t DATA_2_SIZE = 24;
    static constexpr uint16_t SYNC_WORD = 0x0001;

    uint16_t sync_ = 0;
    uint16_t teHi_ = TE_SEED_HI;
    uint16_t teLo_ = TE_SEED_LO;
    uint64_t data2_ = 0;

    enum { StepReset = 0, StepCheckSync, StepDecodeData };

    // Standard Flipper Manchester decoder.
    enum { ME_ShortLow = 0, ME_ShortHigh = 2, ME_LongLow = 4, ME_LongHigh = 6 };
    enum { MS_Start1 = 0, MS_Mid1 = 1, MS_Mid0 = 2, MS_Start0 = 3 };
    uint8_t manchState_ = MS_Mid1;

    bool manchAdvance(int event, bool& bit) {
        static const uint8_t transitions[4] = {0x01, 0x91, 0x9B, 0xFB};
        uint8_t ns = (uint8_t)((transitions[manchState_] >> event) & 0x3);
        if (ns == manchState_) { manchState_ = MS_Mid1; return false; }
        bool result = false;
        if (ns == MS_Mid0) { bit = false; result = true; }
        else if (ns == MS_Mid1) { bit = true; result = true; }
        manchState_ = ns;
        return result;
    }

    static void packPayload(uint64_t data, uint64_t data2, uint8_t out[11]) {
        for (int i = 0; i < 8; i++) out[i] = (uint8_t)(data >> (56 - 8 * i));
        for (int i = 0; i < 3; i++) out[8 + i] = (uint8_t)(data2 >> (16 - 8 * i));
    }

    static bool payloadCrcOk(uint64_t data, uint64_t data2) {
        uint8_t p[11];
        packPayload(data, data2, p);
        uint8_t crc = 0;
        for (int i = 0; i < 10; i++) crc ^= p[i];
        return crc == p[10];
    }

    void fillFields() {
        result_.dataBits = DATA_1_SIZE + DATA_2_SIZE; // 88
        result_.data2 = data2_;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = (uint32_t)(result_.data >> 32);
        result_.button = (uint8_t)((result_.data >> 28) & 0x0F);
        result_.counter = 0;   // only recoverable from the decrypted IV (offline BF)
        result_.crcValid = true;
        result_.encrypted = true;
        result_.canEmulate = false;
    }
};

PP_REGISTER_PROTOCOL(PPRenaultV1)
