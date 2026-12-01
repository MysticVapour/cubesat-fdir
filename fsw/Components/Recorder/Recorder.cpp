#include "Components/Recorder/Recorder.hpp"
#include <cstring>
namespace Components {
namespace {
template <typename T>
T rd(const U8* p) {
    T x;
    std::memcpy(&x, p, sizeof(T));
    return x;
}
constexpr U16 PKT_DP = 5;   // F Prime data-product packet type -> APID 5 on the ground
constexpr U32 PKTS_PER_SLOT = 2;
// Packets the recorder may push into ComQueue per tick. ComQueue's async queue holds 50 messages and
// is drained one message per scheduler round, so a burst must stay well below that.
constexpr U32 MAX_PKTS_PER_TICK = 40;
}  // namespace

Recorder::Recorder(const char* const compName)
    : RecorderComponentBase(compName), m_head(0), m_tail(0), m_used(0), m_overwritten(0), m_sci(0), m_sciLost(0),
      m_sciDown(0), m_sciSeq(0), m_rt(0), m_pb(0), m_link(false), m_auto(true), m_rtEnable(true), m_hkWarned(false),
      m_sciWarned(false), m_budget(0) {}

void Recorder::store(const Fw::ComBuffer& data) {
    const U32 n = static_cast<U32>(data.getSize());
    const U32 rec = n + 2;
    while (m_used + rec > HK_BYTES) {   // overwrite oldest
        Fw::ComBuffer drop;
        (void)popOldest(drop);
        m_overwritten += static_cast<U32>(drop.getSize()) + 2;
        if (!m_hkWarned) {
            this->log_WARNING_LO_HkOverflow();
            m_hkWarned = true;
        }
    }
    const U8 len[2] = {static_cast<U8>(n & 0xFF), static_cast<U8>(n >> 8)};
    const U8* src = data.getBuffAddr();
    for (U32 i = 0; i < rec; i++) {
        m_hk[m_head] = (i < 2) ? len[i] : src[i - 2];
        m_head = (m_head + 1) % HK_BYTES;
    }
    m_used += rec;
}

bool Recorder::popOldest(Fw::ComBuffer& out) {
    if (m_used < 2) return false;
    const U32 n = static_cast<U32>(m_hk[m_tail]) | (static_cast<U32>(m_hk[(m_tail + 1) % HK_BYTES]) << 8);
    m_tail = (m_tail + 2) % HK_BYTES;
    U8 tmp[FW_COM_BUFFER_MAX_SIZE];
    for (U32 i = 0; i < n; i++) {
        tmp[i] = m_hk[m_tail];
        m_tail = (m_tail + 1) % HK_BYTES;
    }
    m_used -= n + 2;
    out.resetSer();
    (void)out.serializeFrom(tmp, n, Fw::Serialization::OMIT_LENGTH);
    return true;
}

void Recorder::tlmIn_handler(FwIndexType, Fw::ComBuffer& data, U32 context) {
    if (m_link && m_rtEnable && m_budget > 0) {
        this->tlmOut_out(0, data, context);   // real-time copy; not marked downlinked in the recorder
        m_rt++;
        m_budget--;
    }
    if (this->getTime().getSeconds() % HK_DECIM_S == 0) {
        store(data);
    }
}

void Recorder::evtIn_handler(FwIndexType, Fw::ComBuffer& data, U32 context) {
    if (m_link && m_rtEnable && m_budget > 0) {
        this->evtOut_out(0, data, context);
        m_rt++;
        m_budget--;
    }
    store(data);
}

void Recorder::run_handler(FwIndexType, U32 context) {
    // radio modem status: [u16 free][u8 tx_on][u8 lock][u32 rate]
    Sim::DevFrame r = this->devRead_out(0, Sim::DevId::RADIO_STATUS);
    U32 freeSlots = 0;
    bool tx = false, lock = false;
    if (r.get_valid() && r.get_age() <= 2 && r.get_len() >= 4) {
        const U8* d = &r.get_data()[0];
        freeSlots = rd<U16>(d);
        tx = d[2] != 0;
        lock = d[3] != 0;
    }
    m_link = tx && lock;
    m_budget = m_link ? freeSlots * PKTS_PER_SLOT : 0;
    if (m_budget > MAX_PKTS_PER_TICK) m_budget = MAX_PKTS_PER_TICK;
    // payload: [seq][u8 imaging][u32 bytes generated since last frame]
    Sim::DevFrame p = this->devRead_out(0, Sim::DevId::PAYLOAD);
    if (p.get_valid() && p.get_age() == 0 && p.get_len() >= 6) {
        const U32 b = rd<U32>(&p.get_data()[2]);
        const U32 room = SCI_CAP_BYTES - m_sci;
        if (b > room) {
            m_sciLost += b - room;
            m_sci = SCI_CAP_BYTES;
            if (!m_sciWarned) {
                this->log_WARNING_LO_SciOverflow();
                m_sciWarned = true;
            }
        } else {
            m_sci += b;
            m_sciWarned = false;
        }
    }
    // playback: oldest HK first, then science, within the modem budget (leave room for RT)
    if (m_link && m_auto) {
        U32 pb = (m_budget > 4) ? m_budget - 4 : 0;
        Fw::ComBuffer buf;
        while (pb > 0 && m_used > 0 && popOldest(buf)) {
            this->tlmOut_out(0, buf, context);
            m_pb++;
            pb--;
            m_budget--;
        }
        while (pb > 0 && m_sci > 0) {
            const U32 n = (m_sci < SCI_PKT) ? m_sci : SCI_PKT;
            buf.resetSer();
            (void)buf.serializeFrom(static_cast<U16>(PKT_DP));
            (void)buf.serializeFrom(m_sciSeq++);
            U8 fill[SCI_PKT];
            std::memset(fill, 0xA5, n);
            (void)buf.serializeFrom(fill, n, Fw::Serialization::OMIT_LENGTH);
            this->tlmOut_out(0, buf, context);
            m_sci -= n;
            m_sciDown += n;
            pb--;
            m_budget--;
        }
        if (m_used < HK_BYTES / 2) m_hkWarned = false;
    }
    if (++m_tick10 % 10 == 0) {
        this->tlmWrite_HkBytes(m_used);
        this->tlmWrite_HkPendingBytes(m_used);
        this->tlmWrite_HkOverwrittenBytes(m_overwritten);
        this->tlmWrite_SciBytes(m_sci);
        this->tlmWrite_SciLostBytes(m_sciLost);
        this->tlmWrite_SciDownBytes(m_sciDown);
        this->tlmWrite_RtPackets(m_rt);
        this->tlmWrite_PlaybackPackets(m_pb);
        this->tlmWrite_LinkUp(m_link);
    }
}

void Recorder::AUTO_DUMP_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, bool enable) {
    m_auto = enable;
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}
void Recorder::RT_ENABLE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, bool enable) {
    m_rtEnable = enable;
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}
void Recorder::CLEAR_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    m_head = m_tail = m_used = 0;
    m_sci = 0;
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}
}  // namespace Components
