#pragma once
/**
 * @file PPTelcomaEdge.h
 * @brief Telcoma/Cardin EDGE remote decoder.
 *
 * 32-bit, Manchester half-bit coding @433.92 AM. te_short=1270us, te_long=2540us,
 * te_delta=520us. Each physical edge is a half-symbol; a short pulse is one half,
 * a long pulse is two halves. A high-half followed by a low-half = bit 1; a
 * low-half followed by a high-half = bit 0. On the inter-frame gap the 32/33-bit
 * accumulation is validated (top byte must be 0xFF) and emitted.
 * Ported from Valkyrie telcoma_edge.c. Decode-only: upstream TX is an external
 * encode plugin (enc_telcoma_edge), not a simple inline encoder.
 */

#include "PPProtocol.h"

class PPTelcomaEdge : public PPProtocol {
public:
    static constexpr const char* PROTOCOL_NAME = "Telcoma/Cardin EDGE";

    const char* getName() const override { return PROTOCOL_NAME; }
    bool canEmulate() const override { return false; }

    const PPTimingConst& getTiming() const override {
        static const PPTimingConst t = {1270, 2540, 520, 32};
        return t;
    }

    void reset() override {
        resetDecoder();
        halfPending_ = false;
        halfLevel_ = false;
    }

    bool feed(bool level, uint32_t duration) override {
        auto& k = getTiming();

        if (DURATION_DIFF(duration, k.te_short) < k.te_delta) {
            addHalf(level);
        } else if (DURATION_DIFF(duration, k.te_long) < k.te_delta) {
            addHalf(level);
            addHalf(level);
        } else {
            // Inter-frame gap: validate and emit.
            bool found = false;
            uint32_t count = decodeCountBit_;
            if (count == 32 || count == 33) {
                uint32_t key = (count == 33) ? (uint32_t)(decodeData_ >> 1)
                                             : (uint32_t)decodeData_;
                if ((key >> 24) == 0xFF) {
                    found = extractData(key);
                }
            }
            decodeData_ = 0;
            decodeCountBit_ = 0;
            halfPending_ = false;
            if (found) return true;
        }
        return false;
    }

private:
    bool halfPending_ = false;
    bool halfLevel_ = false;

    void addHalf(bool level) {
        if (!halfPending_) {
            halfPending_ = true;
            halfLevel_ = level;
            return;
        }
        halfPending_ = false;
        if (halfLevel_ && !level) {
            addBit(1);
        } else if (!halfLevel_ && level) {
            addBit(0);
        }
    }

    bool extractData(uint32_t key) {
        result_.protocolName = PROTOCOL_NAME;
        result_.data = key;
        result_.dataBits = 32;
        result_.serial = key & 0x00FFFFFF; // low 24 bits (top byte is the 0xFF marker)
        result_.button = 0;
        result_.counter = 0;
        result_.crc = 0;
        result_.crcValid = false;
        result_.encrypted = false;
        result_.canEmulate = false;
        result_.type = "Telcoma/Cardin EDGE 32bit";
        return true;
    }
};

PP_REGISTER_PROTOCOL(PPTelcomaEdge)
