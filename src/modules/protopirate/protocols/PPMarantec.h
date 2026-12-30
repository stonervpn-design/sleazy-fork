#pragma once
/**
 * @file PPMarantec.h
 * @brief Marantec 49-bit remote decoder.
 *
 * Manchester-encoded, 49-bit. te_short=1000us, te_long=2000us, te_delta=200us.
 * Frame preceded by a (te_long*5) gap; the decode register is seeded with a
 * leading 1 (decode_data=1, count=1) and Manchester symbols are shifted in. A
 * (te_long*2) gap ends the frame. The low byte is a CRC-8 (poly 0x1D, init
 * 0x01) over the 6 payload bytes (data>>48 .. data>>8); frames failing CRC are
 * dropped. Decode-only upstream (encoder is an external SD plugin).
 * Ported from Valkyrie marantec.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPMarantec : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Marantec";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {1000, 2000, 200, 49};
        return t;
    }

    void reset() override {
        resetDecoder();
        manchState_ = kManchReset;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        uint8_t event = kEventReset;

        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_long * 5) < t.te_delta * 8)) {
                parserStep_ = StepDecoderData;
                decodeData_ = 1;
                decodeCountBit_ = 1;
                manchState_ = kManchReset;
            }
            break;

        case StepDecoderData:
            if (!level) {
                if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    event = kEventShortLow;
                } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta) {
                    event = kEventLongLow;
                } else if (duration >= (t.te_long * 2 + t.te_delta)) {
                    bool ret = false;
                    if (decodeCountBit_ == t.min_count_bit) {
                        uint64_t d = decodeData_;
                        uint8_t tdata[6] = {
                            (uint8_t)(d >> 48), (uint8_t)(d >> 40), (uint8_t)(d >> 32),
                            (uint8_t)(d >> 24), (uint8_t)(d >> 16), (uint8_t)(d >> 8)};
                        if (crc8(tdata, sizeof(tdata)) == (uint8_t)(d & 0xFF)) {
                            ret = extractData();
                        }
                    }
                    decodeData_ = 1;
                    decodeCountBit_ = 1;
                    manchState_ = kManchReset;
                    if (ret) return true;
                    break;  // event stays Reset; nothing shifted
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                    event = kEventShortHigh;
                } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta) {
                    event = kEventLongHigh;
                } else {
                    parserStep_ = StepReset;
                }
            }

            if (event != kEventReset) {
                bool data = false;
                if (manchAdvance(event, &data)) {
                    decodeData_ = (decodeData_ << 1) | (data ? 1 : 0);
                    decodeCountBit_++;
                }
            }
            break;
        }
        return false;
    }

private:
    // Manchester FSM (mirrors lib/toolbox/manchester_decoder.c)
    static constexpr uint8_t kEventShortLow  = 0;
    static constexpr uint8_t kEventShortHigh = 2;
    static constexpr uint8_t kEventLongLow   = 4;
    static constexpr uint8_t kEventLongHigh  = 6;
    static constexpr uint8_t kEventReset     = 8;
    static constexpr uint8_t kManchReset     = 1;  // ManchesterStateMid1

    uint8_t manchState_ = kManchReset;

    enum {
        StepReset = 0,
        StepDecoderData,
    };

    bool manchAdvance(uint8_t event, bool* data) {
        static const uint8_t transitions[4] = {0x01, 0x91, 0x9B, 0xFB};
        if (event == kEventReset) {
            manchState_ = kManchReset;
            return false;
        }
        uint8_t ns = (uint8_t)((transitions[manchState_] >> event) & 0x3);
        if (ns == manchState_) {
            manchState_ = kManchReset;
            return false;
        }
        bool result = false;
        if (ns == 2) {            // ManchesterStateMid0 -> data 0
            if (data) *data = false;
            result = true;
        } else if (ns == 1) {     // ManchesterStateMid1 -> data 1
            if (data) *data = true;
            result = true;
        }
        manchState_ = ns;
        return result;
    }

    static uint8_t crc8(const uint8_t* data, size_t len) {
        uint8_t crc = 0x01;
        for (size_t i = 0; i < len; i++) {
            crc ^= data[i];
            for (size_t j = 0; j < 8; j++) {
                if ((crc & 0x80) != 0)
                    crc = (uint8_t)((crc << 1) ^ 0x1D);
                else
                    crc <<= 1;
            }
        }
        return crc;
    }

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = 49;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = (uint32_t)(((decodeData_ >> 12) & 0xFFFFFF00ULL) | ((decodeData_ >> 8) & 0xFF));
        result_.crc = (uint8_t)(decodeData_ & 0xFF);
        result_.crcValid = true;
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPMarantec)
