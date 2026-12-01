#pragma once
/**
 * @file PPSuperrollo.h
 * @brief Superrollo GW60 (HCS361) roller-shutter remote decoder/encoder.
 *
 * 64-bit OOK PWM @433.92. te_short=450us, te_long=900us, te_delta=200us.
 * bit 1 = te_short high + te_long low; bit 0 = te_long high + te_short low.
 * Preamble = >=4 x (short high + long low), sync = (short*10 high + short*10 low).
 * The frame is an HCS361 rolling code (KeeLoq family); this decodes/replays the
 * raw captured 64-bit frame only — it does NOT predict the next rolling code.
 * Ported from Valkyrie superrollo.c (inline encoder ported; serialize dropped).
 */

#include "PPProtocol.h"

class PPSuperrollo : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Superrollo";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {450, 900, 200, 64};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& k = getTiming();

        switch (parserStep_) {
        case StepReset:
            if (level) {
                if (DURATION_DIFF(duration, k.te_short) < k.te_delta) {
                    headerCount_++;
                    parserStep_ = StepPreambleLow;
                } else if (headerCount_ >= 4 &&
                           DURATION_DIFF(duration, k.te_short * 10) < k.te_delta * 10) {
                    parserStep_ = StepSyncLow;
                } else {
                    headerCount_ = 0;
                }
            } else {
                headerCount_ = 0;
            }
            break;

        case StepPreambleLow:
            if (!level && DURATION_DIFF(duration, k.te_long) < k.te_delta) {
                parserStep_ = StepReset;
            } else {
                parserStep_ = StepReset;
                headerCount_ = 0;
            }
            break;

        case StepSyncLow:
            if (!level && DURATION_DIFF(duration, k.te_short * 10) < k.te_delta * 10) {
                parserStep_ = StepSave;
                decodeData_ = 0;
                decodeCountBit_ = 0;
            } else {
                parserStep_ = StepReset;
                headerCount_ = 0;
            }
            break;

        case StepSave:
            if (level) {
                teLast_ = duration;
                parserStep_ = StepCheck;
            } else if (duration >= k.te_short * 12) {
                if (emitFrame()) return true;
            }
            break;

        case StepCheck:
            if (!level) {
                if (DURATION_DIFF(teLast_, k.te_short) < k.te_delta &&
                    DURATION_DIFF(duration, k.te_long) < k.te_delta) {
                    addCountedBit(1);
                    parserStep_ = StepSave;
                } else if (DURATION_DIFF(teLast_, k.te_long) < k.te_delta &&
                           DURATION_DIFF(duration, k.te_short) < k.te_delta) {
                    addCountedBit(0);
                    parserStep_ = StepSave;
                } else if (duration >= k.te_short * 12) {
                    if (emitFrame()) return true;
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

    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> p;
        auto& k = getTiming();
        const int32_t S = (int32_t)k.te_short;
        const int32_t L = (int32_t)k.te_long;

        // preamble: 4 x (short high + long low)
        for (int i = 0; i < 4; i++) {
            p.push_back({S});
            p.push_back({-L});
        }
        // sync
        p.push_back({(int32_t)(k.te_short * 10)});
        p.push_back({-(int32_t)(k.te_short * 10)});
        // 64 data bits, MSB first
        uint16_t bits = r.dataBits ? r.dataBits : 64;
        for (int i = (int)bits - 1; i >= 0; --i) {
            if ((r.data >> i) & 1ULL) { // bit 1 = short high + long low
                p.push_back({S});
                p.push_back({-L});
            } else {                    // bit 0 = long high + short low
                p.push_back({L});
                p.push_back({-S});
            }
        }
        // inter-frame gap
        p.push_back({-(int32_t)(k.te_short * 14)});
        return p;
    }

private:
    enum {
        StepReset = 0,
        StepPreambleLow,
        StepSyncLow,
        StepSave,
        StepCheck,
    };

    // Upstream allows up to min_count_bit+3 trailing bit-slots: only the first
    // min_count_bit are shifted into decode_data, extras just advance the count.
    void addCountedBit(uint8_t bit) {
        if (decodeCountBit_ < getTiming().min_count_bit) {
            addBit(bit);
        } else {
            decodeCountBit_++;
        }
    }

    bool emitFrame() {
        auto& k = getTiming();
        bool found = false;
        if (decodeCountBit_ >= k.min_count_bit && decodeCountBit_ <= k.min_count_bit + 3) {
            found = extractData();
        }
        parserStep_ = StepReset;
        decodeData_ = 0;
        decodeCountBit_ = 0;
        headerCount_ = 0;
        return found;
    }

    bool extractData() {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = decodeData_;
        result_.dataBits = 64;
        result_.serial = 0;     // upstream exposes no serial/button split
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = false;
        result_.encrypted = true;   // HCS361 rolling code (not decrypted here)
        result_.canEmulate = true;
        result_.type = "Superrollo HCS361 64bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPSuperrollo)
