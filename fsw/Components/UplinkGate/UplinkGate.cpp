#include "Components/UplinkGate/UplinkGate.hpp"
#include <cstring>
namespace Components {
UplinkGate::UplinkGate(const char* const compName)
    : UplinkGateComponentBase(compName), m_acc(0), m_rej(0) {
    for (U16 i = 0; i < N_APID; i++) {
        m_learned[i] = false;
        m_expected[i] = 0;
    }
}

void UplinkGate::dataIn_handler(FwIndexType, Fw::Buffer& data, const ComCfg::FrameContext& context) {
    U8* b = data.getData();
    const FwSizeType n = data.getSize();
    FwSizeType in = 0, out = 0;
    while (in + 5 <= n) {
        // TC primary header: frame length (10 bits) = total length - 1
        const FwSizeType flen = static_cast<FwSizeType>(((b[in + 2] & 0x03) << 8) | b[in + 3]) + 1;
        if (flen < 5 + 6 + 2 || in + flen > n) {
            // malformed: forward the remainder untouched; the TC deframer rejects and reports it
            std::memmove(b + out, b + in, n - in);
            out += n - in;
            in = n;
            break;
        }
        // Space Packet primary header starts after the 5-byte TC header: seq count = low 14 bits of bytes 2..3
        const U16 seq = static_cast<U16>(((b[in + 5 + 2] & 0x3F) << 8) | b[in + 5 + 3]);
        const U16 apid = static_cast<U16>((((b[in + 5] & 0x07) << 8) | b[in + 5 + 1]) % N_APID);
        bool ok;
        if (!m_learned[apid]) {
            ok = true;
            m_learned[apid] = true;
        } else {
            const U16 ahead = static_cast<U16>((seq - m_expected[apid]) & 0x3FFF);
            ok = ahead < WINDOW;
            if (ok && ahead != 0) this->log_WARNING_LO_UplinkGap(seq, m_expected[apid]);
        }
        if (ok) {
            m_expected[apid] = static_cast<U16>((seq + 1) & 0x3FFF);
            std::memmove(b + out, b + in, flen);
            out += flen;
            m_acc++;
        } else {
            this->log_WARNING_HI_UplinkRejected(seq, m_expected[apid]);
            m_rej++;
        }
        in += flen;
    }
    if (in < n) {   // trailing partial header: pass through
        std::memmove(b + out, b + in, n - in);
        out += n - in;
    }
    this->tlmWrite_Accepted(m_acc);
    this->tlmWrite_Rejected(m_rej);
    this->tlmWrite_ExpectedSeq(m_expected[0]);
    if (out == 0) {
        this->dataReturnOut_out(0, data, context);
        return;
    }
    data.setSize(out);
    this->dataOut_out(0, data, context);
}

void UplinkGate::dataReturnIn_handler(FwIndexType, Fw::Buffer& data, const ComCfg::FrameContext& context) {
    this->dataReturnOut_out(0, data, context);
}
}  // namespace Components
