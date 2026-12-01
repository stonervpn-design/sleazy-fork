#pragma once
/**
 * @file PPFiatSpa.h
 * @brief Fiat SPA key fob protocol decoder.
 *
 * Manchester: te_short=200us, te_long=400us. 150-pair short preamble, ~800us
 * gap, then 71 Manchester bits: 64 (fix+hop) + 7 (end byte). data is packed as
 * (hop<<32)|fix. Decode-only (upstream encoder is an external plugin).
 * Ported from Valkyrie fiat_spa.c
 */

#include "PPProtocol.h"
#include "PPCommon.h"

class PPFiatSpa : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Fiat SPA";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {TE_SHORT, TE_LONG, TE_DELTA, 64};
        return t;
    }

    void reset() override {
        resetDecoder();
        preambleCount_ = 0;
        dataLow_ = 0; dataHigh_ = 0;
        bitCount_ = 0;
        hop_ = 0; fix_ = 0; endbyte_ = 0;
        manchState_ = MS_Mid1;
    }

    bool feed(bool level, uint32_t duration) override {
        uint32_t diff;

        switch (parserStep_) {
        case StepReset:
            if (!level) return false;
            diff = DURATION_DIFF(duration, TE_SHORT);
            if (diff < TE_DELTA) {
                dataLow_ = 0; dataHigh_ = 0;
                parserStep_ = StepPreamble;
                preambleCount_ = 0;
                bitCount_ = 0;
                manchReset();
            }
            break;

        case StepPreamble:
            if (level) {
                diff = DURATION_DIFF(duration, TE_SHORT);
                if (diff < TE_DELTA) preambleCount_++;
                else parserStep_ = StepReset;
                return false;
            }
            diff = DURATION_DIFF(duration, TE_SHORT);
            if (diff < TE_DELTA) {
                preambleCount_++;
            } else {
                if (preambleCount_ >= PREAMBLE_PAIRS) {
                    diff = DURATION_DIFF(duration, GAP_US);
                    if (diff < TE_DELTA) {
                        parserStep_ = StepData;
                        preambleCount_ = 0;
                        dataLow_ = 0; dataHigh_ = 0;
                        bitCount_ = 0;
                        manchReset();
                        return false;
                    }
                }
                parserStep_ = StepReset;
            }
            if (preambleCount_ >= PREAMBLE_PAIRS && parserStep_ == StepPreamble) {
                diff = DURATION_DIFF(duration, GAP_US);
                if (diff < TE_DELTA) {
                    parserStep_ = StepData;
                    preambleCount_ = 0;
                    dataLow_ = 0; dataHigh_ = 0;
                    bitCount_ = 0;
                    manchReset();
                    return false;
                }
            }
            break;

        case StepData: {
            int event = -1;
            diff = DURATION_DIFF(duration, TE_SHORT);
            if (diff < TE_DELTA) {
                event = level ? ME_ShortLow : ME_ShortHigh;
            } else {
                diff = DURATION_DIFF(duration, TE_LONG);
                if (diff < TE_DELTA) {
                    event = level ? ME_LongLow : ME_LongHigh;
                }
            }
            if (event >= 0) {
                bool bitVal;
                if (manchAdvance(event, bitVal)) {
                    uint32_t newBit = bitVal ? 1 : 0;
                    uint32_t carry = (dataLow_ >> 31) & 1;
                    dataLow_ = (dataLow_ << 1) | newBit;
                    dataHigh_ = (dataHigh_ << 1) | carry;
                    bitCount_++;
                    if (bitCount_ == 64) {
                        fix_ = dataLow_;
                        hop_ = dataHigh_;
                        dataLow_ = 0; dataHigh_ = 0;
                    }
                    if (bitCount_ == 0x47) {
                        return emit();
                    }
                }
            } else {
                if (bitCount_ == 0x47) {
                    return emit();
                } else if (bitCount_ < 64) {
                    parserStep_ = StepReset;
                }
            }
            break;
        }
        }
        return false;
    }

private:
    static constexpr uint32_t TE_SHORT = 200;
    static constexpr uint32_t TE_LONG  = 400;
    static constexpr uint32_t TE_DELTA = 100;
    static constexpr uint32_t GAP_US   = 800;
    static constexpr uint32_t PREAMBLE_PAIRS = 150;

    uint16_t preambleCount_ = 0;
    uint32_t dataLow_ = 0, dataHigh_ = 0;
    uint8_t  bitCount_ = 0;
    uint32_t hop_ = 0, fix_ = 0;
    uint8_t  endbyte_ = 0;

    enum { StepReset = 0, StepPreamble, StepData };

    // Standard Flipper Manchester decoder (lib/toolbox/manchester_decoder).
    enum { ME_ShortLow = 0, ME_ShortHigh = 2, ME_LongLow = 4, ME_LongHigh = 6 };
    enum { MS_Start1 = 0, MS_Mid1 = 1, MS_Mid0 = 2, MS_Start0 = 3 };
    uint8_t manchState_ = MS_Mid1;

    void manchReset() { manchState_ = MS_Mid1; }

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

    bool emit() {
        endbyte_ = (uint8_t)(dataLow_ & 0x7F);
        uint64_t data = ((uint64_t)hop_ << 32) | fix_;

        result_.data = data;
        result_.dataBits = 71;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = fix_;
        result_.button = endbyte_;
        result_.counter = hop_;
        result_.encrypted = true;
        result_.canEmulate = false;

        dataLow_ = 0; dataHigh_ = 0;
        bitCount_ = 0;
        parserStep_ = StepReset;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPFiatSpa)
