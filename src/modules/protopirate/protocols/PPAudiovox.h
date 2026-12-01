#pragma once
/**
 * @file PPAudiovox.h
 * @brief Audiovox PRO-OE3B car remote protocol decoder (fixed code).
 *
 * OOK PWM on the HIGH mark @ ~303.4 MHz: short mark ~445us -> 1, long ~895us ->
 * 0; sync mark ~1368us anchors/repeats a frame; gap >= ~1.3ms ends the row.
 * 25-bit frame, MSB-first. No CRC — validated by rtl_433 sanity checks
 * (ported from src/devices/audiovox_pro_oe3b.c). Decode-only (fixed-code
 * remote; upstream has no real encoder).
 * Ported from Valkyrie audiovox.c.
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPAudiovox : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Audiovox";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_SHORT, TE_LONG, 180, FRAME_BITS};
        return t;
    }

    void reset() override {
        resetDecoder();
    }

    bool feed(bool level, uint32_t duration) override {
        found_ = false;

        switch(parserStep_) {
        case StepReset:
            // Wait for a sync mark to anchor the frame.
            if(level && duration >= LONG_SYNC_MID && duration < SYNC_MAX) {
                parserStep_ = StepData;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            }
            break;

        case StepData:
            if(level) {
                if(duration < MARK_MIN) {
                    parserStep_ = StepReset;
                } else if(duration < SHORT_LONG_MID) {
                    addBit(1);  // short = 1
                } else if(duration < LONG_SYNC_MID) {
                    addBit(0);  // long = 0
                } else if(duration < SYNC_MAX) {
                    process();  // repeated frame begins
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                } else {
                    process();  // over-long mark: end of transmission
                    parserStep_ = StepReset;
                }
                if(decodeCountBit_ > MAX_BITS) parserStep_ = StepReset;
            } else {
                if(duration >= GAP_RESET) {
                    process();
                    parserStep_ = StepReset;
                }
                // shorter gaps are inter-bit spacing: ignore
            }
            break;
        }
        return found_;
    }

private:
    static constexpr uint32_t TE_SHORT = 445;
    static constexpr uint32_t TE_LONG  = 895;
    static constexpr uint32_t MARK_MIN = 150;
    static constexpr uint32_t SHORT_LONG_MID = 670;
    static constexpr uint32_t LONG_SYNC_MID = 1131;
    static constexpr uint32_t SYNC_MAX = 1600;
    static constexpr uint32_t GAP_RESET = 1300;
    static constexpr uint16_t FRAME_BITS = 25;
    static constexpr uint32_t MAX_BITS = 40;

    enum { StepReset = 0, StepData };

    bool found_ = false;

    // rtl_433 sanity-check parse of a 25-bit MSB-first frame.
    static bool parse(uint64_t data, uint16_t& idOut, uint8_t& btnOut) {
        uint8_t b0 = (uint8_t)((data >> 17) & 0xFF);  // bits 0..7
        uint8_t b1 = (uint8_t)((data >> 9) & 0xFF);   // bits 8..15
        uint8_t b2 = (uint8_t)((data >> 1) & 0xFF);   // bits 16..23

        if((b2 & 0xAA) || (b2 == 0x55)) return false;  // (1) raw byte2 sanity

        uint8_t i0 = (uint8_t)~b0;
        uint8_t i1 = (uint8_t)~b1;
        uint8_t i2 = (uint8_t)~b2;

        uint16_t id = (uint16_t)((i0 << 8) | i1);      // (3) id sanity
        if(id == 0 || id == 0xFFFF) return false;

        int matches = 0;
        uint8_t mask = 0x01;
        for(int i = 0; i < 4; i++) { if(i2 & mask) matches++; mask <<= 2; }
        if(!matches) return false;                     // (4) a button flag set

        idOut = id;
        btnOut = i2 & 0x55;
        return true;
    }

    void process() {
        if(decodeCountBit_ != FRAME_BITS) return;
        uint16_t id; uint8_t btn;
        if(!parse(decodeData_, id, btn)) return;

        result_.data = decodeData_;
        result_.data2 = 0;
        result_.dataBits = FRAME_BITS;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = id;
        result_.button = btn;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = true;   // sanity checks passed (no CRC in protocol)
        result_.type = nullptr;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.presetName = "AM650";
        found_ = true;
    }
};

PP_REGISTER_PROTOCOL(PPAudiovox)
