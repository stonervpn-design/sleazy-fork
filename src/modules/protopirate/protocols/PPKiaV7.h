#pragma once
/**
 * @file PPKiaV7.h
 * @brief Kia V7 key fob protocol decoder/encoder.
 *
 * Manchester (G.E. Thomas) encoding: te_short=250us, te_long=500us, 64-bit.
 * Fixed-code style frame (plaintext serial/button/counter + CRC-8). The 64-bit
 * on-air word is the bitwise complement of the logical key; header byte = 0x4C.
 *   serial  : 28-bit (bytes 3..6)
 *   counter : 16-bit (bytes 1..2)
 *   button  : 4-bit  (low nibble of byte 6)
 *   crc     : byte 7 = CRC-8 (init 0x4C, poly 0x7F) over bytes 0..6
 * Ported from Valkyrie kia_v7.c (decode) + enc_kia_v7.c (TX waveform).
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPKiaV7 : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "KIA V7";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 100, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
        preambleCount_ = 0;
        manchState_ = Mid1;
    }

    bool feed(bool level, uint32_t duration) override {
        switch (parserStep_) {
        case StepReset:
            if (level && isShort(duration)) {
                parserStep_ = StepPreamble;
                teLast_ = duration;
                preambleCount_ = 0;
                manchState_ = Mid1;
            }
            break;

        case StepPreamble:
            if (level) {
                if (isLong(duration) && isShort(teLast_)) {
                    if (preambleCount_ > (KIA_V7_PREAMBLE_MIN_PAIRS - 1U)) {
                        decodeData_ = 0;
                        decodeCountBit_ = 0;
                        preambleCount_ = 0;
                        // Seed the 4 known sync bits (1,0,1,1).
                        addBit(1); addBit(0); addBit(1); addBit(1);
                        teLast_ = duration;
                        parserStep_ = StepSyncLow;
                    } else {
                        parserStep_ = StepReset;
                    }
                } else if (isShort(duration)) {
                    teLast_ = duration;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                if (isShort(duration) && isShort(teLast_)) {
                    preambleCount_++;
                } else {
                    parserStep_ = StepReset;
                }
            }
            break;

        case StepSyncLow:
            if (!level && isShort(duration) && isLong(teLast_)) {
                teLast_ = duration;
                parserStep_ = StepData;
            }
            break;

        case StepData: {
            bool isS = isShort(duration);
            bool isL = isLong(duration);
            ManchesterEvent event = EventReset;
            if (isS) {
                event = (ManchesterEvent)((uint8_t)(level & 1U) << 1U);
            } else if (isL) {
                event = level ? EventLongHigh : EventLongLow;
            }

            if (isS || isL) {
                bool data = false;
                if (manchAdvance(event, &data)) {
                    addBit(data ? 1 : 0);
                }
            }

            if (decodeCountBit_ == 64) {
                uint64_t candidate = ~decodeData_;
                uint8_t hdr = (uint8_t)((candidate >> 56) & 0xFF);
                bool found = false;
                if (hdr == KIA_V7_HEADER) {
                    found = extractData(candidate);  // true iff CRC valid
                }
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepReset;
                manchState_ = Mid1;
                if (found) return true;
            }
            break;
        }
        }
        return false;
    }

    // Rebuild the Manchester TX waveform (ported from enc_kia_v7.c). r.data holds
    // the 64-bit on-air (complemented) key as recovered at decode time.
    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> pulses;
        auto& t = getTiming();
        const int32_t sh = (int32_t)t.te_short;

        // Preamble: KIA_V7_PREAMBLE_PAIRS short high/low cells.
        for (size_t i = 0; i < KIA_V7_PREAMBLE_PAIRS; i++) {
            pulses.push_back({ sh});
            pulses.push_back({-sh});
        }
        // Lead-in short high before data.
        pulses.push_back({sh});
        // 64 data bits, MSB first: 1 -> high,low ; 0 -> low,high.
        for (int32_t bit = 63; bit >= 0; bit--) {
            bool v = ((r.data >> bit) & 1ULL) != 0ULL;
            pulses.push_back({v ?  sh : -sh});
            pulses.push_back({v ? -sh :  sh});
        }
        // Trailing short high + tail gap.
        pulses.push_back({sh});
        pulses.push_back({-(int32_t)KIA_V7_TAIL_GAP_US});
        return pulses;
    }

private:
    uint16_t preambleCount_ = 0;

    uint32_t uidSerial_ = 0;

    enum {
        StepReset = 0,
        StepPreamble,
        StepSyncLow,
        StepData,
    };

    static constexpr uint8_t  KIA_V7_HEADER = 0x4C;
    static constexpr uint16_t KIA_V7_PREAMBLE_MIN_PAIRS = 16;
    static constexpr size_t   KIA_V7_PREAMBLE_PAIRS = 0x13F;  // 319
    static constexpr uint32_t KIA_V7_TAIL_GAP_US = 0x7D0;     // 2000us

    // ---- inline G.E.-Thomas Manchester FSM (ported from manchester_decoder.c) ----
    enum ManchesterState : uint8_t { Start1 = 0, Mid1 = 1, Mid0 = 2, Start0 = 3 };
    enum ManchesterEvent : uint8_t {
        EventShortLow = 0, EventShortHigh = 2,
        EventLongLow = 4, EventLongHigh = 6, EventReset = 8
    };
    uint8_t manchState_ = Mid1;

    bool manchAdvance(ManchesterEvent event, bool* dataOut) {
        static const uint8_t transitions[] = {0b00000001, 0b10010001, 0b10011011, 0b11111011};
        bool result = false;
        uint8_t ns;
        if (event == EventReset) {
            ns = Mid1;
        } else {
            ns = (transitions[manchState_] >> event) & 0x3;
            if (ns == manchState_) {
                ns = Mid1;
            } else if (ns == Mid0) {
                if (dataOut) *dataOut = false;
                result = true;
            } else if (ns == Mid1) {
                if (dataOut) *dataOut = true;
                result = true;
            }
        }
        manchState_ = ns;
        return result;
    }

    bool isShort(uint32_t d) const {
        auto& t = getTiming();
        return DURATION_DIFF(d, t.te_short) < t.te_delta;
    }
    bool isLong(uint32_t d) const {
        auto& t = getTiming();
        return DURATION_DIFF(d, t.te_long) < t.te_delta;
    }

    static uint8_t kiaV7Crc8(const uint8_t* data, size_t len) {
        uint8_t crc = 0x4C;
        for (size_t i = 0; i < len; i++) {
            crc ^= data[i];
            for (uint8_t bit = 0; bit < 8; bit++) {
                bool msb = (crc & 0x80U) != 0U;
                crc <<= 1U;
                if (msb) crc ^= 0x7FU;
            }
        }
        return crc;
    }

    bool extractData(uint64_t candidate) {
        uint8_t bytes[8];
        for (size_t i = 0; i < 8; i++) {
            bytes[i] = (uint8_t)((candidate >> ((7U - i) * 8U)) & 0xFF);
        }

        uint32_t serial = (((uint32_t)bytes[3]) << 20U) | (((uint32_t)bytes[4]) << 12U) |
                          (((uint32_t)bytes[5]) << 4U) | (((uint32_t)bytes[6]) >> 4U);
        uint16_t counter = ((uint16_t)bytes[1] << 8U) | (uint16_t)bytes[2];
        uint8_t button = bytes[6] & 0x0F;
        uint8_t crcCalc = kiaV7Crc8(bytes, 7);
        uint8_t crcPkt = bytes[7];

        result_.protocolName = PROTOCOL_NAME;
        result_.data = candidate;
        result_.dataBits = 64;
        result_.serial = serial & 0x0FFFFFFFU;
        result_.button = button;
        result_.counter = counter;
        result_.crc = crcPkt;
        result_.crcValid = (crcCalc == crcPkt);
        result_.encrypted = false;
        result_.canEmulate = true;

        return result_.crcValid;
    }
};

PP_REGISTER_PROTOCOL(PPKiaV7)
