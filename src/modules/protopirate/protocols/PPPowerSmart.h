#pragma once
/**
 * @file PPPowerSmart.h
 * @brief Power Smart (gate/garage) remote decoder.
 *
 * Manchester-encoded, 64-bit. te_short=225us, te_long=450us, te_delta=100us
 * (long tolerance = te_delta*2). No gap preamble: symbols shift continuously and
 * the decoded register is inverted (decode_data = (decode_data<<1) | !data). A
 * frame is accepted when the register matches the fixed header
 * (0xFD000000AA000000 under mask 0xFF000000FF000000) AND passes the structural
 * validity check. Decode-only upstream (encoder is an external SD plugin).
 * Ported from Valkyrie power_smart.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPPowerSmart : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Power Smart";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {225, 450, 100, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
        manchState_ = kManchReset;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        uint8_t event = kEventReset;

        if (!level) {
            if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                event = kEventShortLow;
            } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2) {
                event = kEventLongLow;
            }
        } else {
            if (DURATION_DIFF(duration, t.te_short) < t.te_delta) {
                event = kEventShortHigh;
            } else if (DURATION_DIFF(duration, t.te_long) < t.te_delta * 2) {
                event = kEventLongHigh;
            }
        }

        if (event != kEventReset) {
            bool data = false;
            if (manchAdvance(event, &data)) {
                decodeData_ = (decodeData_ << 1) | (data ? 0 : 1);  // inverted
            }
            if ((decodeData_ & PACKET_HEADER_MASK) == PACKET_HEADER) {
                if (checkValid(decodeData_)) {
                    bool ok = extractData();
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    if (ok) return true;
                }
            }
        } else {
            decodeData_ = 0;
            decodeCountBit_ = 0;
            manchState_ = kManchReset;
        }
        return false;
    }

private:
    static constexpr uint64_t PACKET_HEADER      = 0xFD000000AA000000ULL;
    static constexpr uint64_t PACKET_HEADER_MASK = 0xFF000000FF000000ULL;

    // Manchester FSM (mirrors lib/toolbox/manchester_decoder.c)
    static constexpr uint8_t kEventShortLow  = 0;
    static constexpr uint8_t kEventShortHigh = 2;
    static constexpr uint8_t kEventLongLow   = 4;
    static constexpr uint8_t kEventLongHigh  = 6;
    static constexpr uint8_t kEventReset     = 8;
    static constexpr uint8_t kManchReset     = 1;  // ManchesterStateMid1

    uint8_t manchState_ = kManchReset;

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
        if (ns == 2) {
            if (data) *data = false;
            result = true;
        } else if (ns == 1) {
            if (data) *data = true;
            result = true;
        }
        manchState_ = ns;
        return result;
    }

    static bool checkValid(uint64_t packet) {
        uint32_t data_1 = (uint32_t)((packet >> 40) & 0xFFFF);
        uint32_t data_2 = (uint32_t)((~packet >> 8) & 0xFFFF);
        uint8_t data_3 = (uint8_t)(packet >> 32) & 0xFF;
        uint8_t data_4 = (uint8_t)(((~packet) & 0xFF) - 1);
        return (data_1 == data_2) && (data_3 == data_4);
    }

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = 64;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = (uint32_t)((decodeData_ >> 40) & 0xFFFF);
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPPowerSmart)
