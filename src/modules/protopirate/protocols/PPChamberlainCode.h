#pragma once
/**
 * @file PPChamberlainCode.h
 * @brief Chamberlain Code (security+) remote decoder/encoder.
 *
 * OOK, te_short=1000us, te_long=3000us. Trinary symbols coded as 4-bit
 * nibbles (STOP/1/0). Decodes to a 7/8/9-bit DIP value. Static code.
 * Ported from Valkyrie chamberlain_code.c (+ enc_chamberlain_code.c).
 */

#include "PPProtocol.h"

class PPChamberlainCode : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Cham_Code";

    static constexpr uint64_t BIT_STOP = 0x1;   // 0b0001
    static constexpr uint64_t BIT_1    = 0x3;   // 0b0011
    static constexpr uint64_t BIT_0    = 0x7;   // 0b0111

    static constexpr uint64_t MASK_7 = 0xF000000FF0FULL;
    static constexpr uint64_t MASK_8 = 0xF00000F00FULL;
    static constexpr uint64_t MASK_9 = 0xF000000000FULL;
    static constexpr uint64_t CHECK_7 = 0x10000001101ULL;
    static constexpr uint64_t CHECK_8 = 0x1000001001ULL;
    static constexpr uint64_t CHECK_9 = 0x10000000001ULL;

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return true; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {1000, 3000, 200, 10};
        return t;
    }

    void reset() override { resetDecoder(); }

    bool feed(bool level, uint32_t duration) override {
        auto& t = getTiming();
        switch (parserStep_) {
        case StepReset:
            if ((!level) && (DURATION_DIFF(duration, t.te_short * 39) < t.te_delta * 20)) {
                parserStep_ = StepFoundStartBit;
            }
            break;

        case StepFoundStartBit:
            if (level && (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                decodeData_ = 0;
                decodeCountBit_ = 0;
                decodeData_ = decodeData_ << 4 | BIT_STOP;
                decodeCountBit_++;
                parserStep_ = StepSaveDuration;
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepSaveDuration:
            if (!level) {
                if (duration > t.te_short * 5) {
                    bool found = false;
                    if (decodeCountBit_ >= t.min_count_bit) {
                        if (checkMaskAndParse()) {
                            found = true;
                        }
                    }
                    parserStep_ = StepReset;
                    if (found) return extractData();
                } else {
                    teLast_ = duration;
                    parserStep_ = StepCheckDuration;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;

        case StepCheckDuration:
            if (level) {
                if ((DURATION_DIFF(teLast_, t.te_short * 3) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_short) < t.te_delta)) {
                    decodeData_ = decodeData_ << 4 | BIT_STOP;
                    decodeCountBit_++;
                    parserStep_ = StepSaveDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_short * 2) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_short * 2) < t.te_delta)) {
                    decodeData_ = decodeData_ << 4 | BIT_1;
                    decodeCountBit_++;
                    parserStep_ = StepSaveDuration;
                } else if (
                    (DURATION_DIFF(teLast_, t.te_short) < t.te_delta) &&
                    (DURATION_DIFF(duration, t.te_short * 3) < t.te_delta)) {
                    decodeData_ = decodeData_ << 4 | BIT_0;
                    decodeCountBit_++;
                    parserStep_ = StepSaveDuration;
                } else {
                    parserStep_ = StepReset;
                }
            } else {
                parserStep_ = StepReset;
            }
            break;
        }
        return false;
    }

    std::vector<PPPulse> generatePulseData(const PPDecodeResult& r) override {
        std::vector<PPPulse> pulses;
        auto& t = getTiming();
        uint8_t bits = (uint8_t)(r.dataBits ? r.dataBits : 9);

        uint64_t data = bitToCode(r.data, bits);
        uint8_t spanBits;
        switch (bits) {
        case 7:
            data = ((data >> 4) << 16) | (data & 0xF) << 4 | CHECK_7;
            spanBits = 44;
            break;
        case 8:
            data = ((data >> 12) << 16) | (data & 0xFF) << 4 | CHECK_8;
            spanBits = 40;
            break;
        case 9:
            data = (data << 4) | CHECK_9;
            spanBits = 44;
            break;
        default:
            return pulses;  // invalid
        }

        // Build bit sequence: 36 leading zeros + spanBits of data (MSB first)
        std::vector<uint8_t> seq;
        for (uint8_t i = 0; i < 36; i++) seq.push_back(0);
        for (uint8_t i = spanBits; i > 0; i--) {
            seq.push_back((uint8_t)((data >> (i - 1)) & 1));
        }

        // Run-length OOK at te_short per chip (align-left), merging equal runs
        size_t i = 0;
        while (i < seq.size()) {
            uint8_t v = seq[i];
            size_t run = 0;
            while (i < seq.size() && seq[i] == v) { run++; i++; }
            int32_t dur = (int32_t)(run * t.te_short);
            pulses.push_back({v ? dur : -dur});
        }
        return pulses;
    }

private:
    enum {
        StepReset = 0,
        StepFoundStartBit,
        StepSaveDuration,
        StepCheckDuration,
    };

    static void bitWrite64(uint64_t& data, uint8_t pos, uint8_t val) {
        if (val) data |= ((uint64_t)1 << pos);
        else     data &= ~((uint64_t)1 << pos);
    }

    static uint64_t bitToCode(uint64_t data, uint8_t size) {
        uint64_t res = 0;
        for (uint8_t i = 0; i < size; i++) {
            if (!((data >> (size - i - 1)) & 1)) {
                res = res << 4 | BIT_0;
            } else {
                res = res << 4 | BIT_1;
            }
        }
        return res;
    }

    // Decodes nibble stream into actual bits; returns false on malformed symbol.
    static bool toBit(uint64_t& data, uint8_t size) {
        uint64_t tmp = data;
        uint64_t res = 0;
        for (uint8_t i = 0; i < size; i++) {
            if ((tmp & 0xFULL) == BIT_0) {
                bitWrite64(res, i, 0);
            } else if ((tmp & 0xFULL) == BIT_1) {
                bitWrite64(res, i, 1);
            } else {
                return false;
            }
            tmp >>= 4;
        }
        data = res;
        return true;
    }

    bool checkMaskAndParse() {
        if (decodeCountBit_ > getTiming().min_count_bit + 1) return false;

        if ((decodeData_ & MASK_7) == CHECK_7) {
            decodeCountBit_ = 7;
            decodeData_ &= ~MASK_7;
            decodeData_ = (decodeData_ >> 12) | ((decodeData_ >> 4) & 0xF);
        } else if ((decodeData_ & MASK_8) == CHECK_8) {
            decodeCountBit_ = 8;
            decodeData_ &= ~MASK_8;
            decodeData_ = decodeData_ >> 4 | BIT_0 << 8;
        } else if ((decodeData_ & MASK_9) == CHECK_9) {
            decodeCountBit_ = 9;
            decodeData_ &= ~MASK_9;
            decodeData_ >>= 4;
        } else {
            return false;
        }
        return toBit(decodeData_, (uint8_t)decodeCountBit_);
    }

    bool extractData() {
        result_.data = decodeData_;
        result_.dataBits = (uint16_t)decodeCountBit_;
        result_.protocolName = PROTOCOL_NAME;
        result_.serial = 0;
        result_.button = 0;
        result_.type = (decodeCountBit_ == 7) ? "7bit" :
                       (decodeCountBit_ == 8) ? "8bit" : "9bit";
        result_.encrypted = false;
        result_.canEmulate = true;
        parserStep_ = StepReset;
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPChamberlainCode)
