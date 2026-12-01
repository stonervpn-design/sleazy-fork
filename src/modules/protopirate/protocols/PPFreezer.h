#pragma once
/**
 * @file PPFreezer.h
 * @brief Freezer gate remote decoder (fixed 24-bit OOK).
 *
 * te_short=250us, te_long=500us, te_delta=120us, 24-bit.
 * Symbols are classified by a split (short 120..375us, long 375..700us),
 * not DURATION_DIFF windows. A cell opens on a LOW and closes on a HIGH:
 *   bit1 = short LOW + long HIGH,  bit0 = long LOW + short HIGH.
 * Frames are bracketed by a long (>= te_short*30) LOW gap and are only
 * reported when the same 24-bit code arrives twice in a row.
 * Decode-only: upstream ships an external enc_freezer plugin.
 * Ported from Valkyrie freezer.c.
 */

#include "PPProtocol.h"

class PPFreezer : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Freezer";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {250, 500, 120, 24};
        return t;
    }

    void reset() override {
        resetDecoder();
        lastData_ = 0;
    }

    bool feed(bool level, uint32_t duration) override {
        const uint32_t gapMin = (uint32_t)getTiming().te_short * GAP_MIN_TE;

        switch (parserStep_) {
        case StepReset:
            if ((!level) && (duration >= gapMin)) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepStart;
            }
            break;

        case StepStart:
            if (level && isShort(duration)) {
                parserStep_ = StepSaveDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:  // a cell opens on the low
            if (level) {
                parserStep_ = StepReset;
                break;
            }
            if (duration >= gapMin) {
                bool report = false;
                if ((decodeCountBit_ == getTiming().min_count_bit) &&
                    (decodeData_ == lastData_) && lastData_) {
                    report = true;
                }
                if (decodeCountBit_ == getTiming().min_count_bit) {
                    lastData_ = decodeData_;
                } else {
                    lastData_ = 0;
                }
                if (report) {
                    bool ok = extractData();
                    decodeData_ = 0;
                    decodeCountBit_ = 0;
                    parserStep_ = StepStart;
                    return ok;
                }
                decodeData_ = 0;
                decodeCountBit_ = 0;
                parserStep_ = StepStart;
                break;
            }
            teLast_ = duration;
            parserStep_ = StepCheckDuration;
            break;

        case StepCheckDuration:  // and closes on the high
            if (!level) {
                parserStep_ = StepReset;
                break;
            }
            if (isShort(teLast_) && isLong(duration)) {
                addBit(1);
                parserStep_ = StepSaveDuration;
            } else if (isLong(teLast_) && isShort(duration)) {
                addBit(0);
                parserStep_ = StepSaveDuration;
            } else {
                lastData_ = 0;
                parserStep_ = StepReset;
            }
            break;
        }
        return false;
    }

private:
    static constexpr uint32_t SYMBOL_MIN   = 120;
    static constexpr uint32_t SYMBOL_SPLIT = 375;  // short at or under, long above
    static constexpr uint32_t SYMBOL_MAX   = 700;
    static constexpr uint32_t GAP_MIN_TE   = 30;

    uint64_t lastData_ = 0;

    enum {
        StepReset = 0,
        StepStart,
        StepSaveDuration,
        StepCheckDuration,
    };

    static bool isShort(uint32_t d) { return (d >= SYMBOL_MIN) && (d <= SYMBOL_SPLIT); }
    static bool isLong(uint32_t d)  { return (d > SYMBOL_SPLIT) && (d <= SYMBOL_MAX); }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 24;
        result_.serial = (uint32_t)((decodeData_ >> 4) & 0xFFFFF);
        result_.button = (uint8_t)(decodeData_ & 0xF);
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = true;   // validated by double-reception
        result_.encrypted = false;
        result_.canEmulate = canEmulate();
        result_.type = "Freezer 24bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPFreezer)
