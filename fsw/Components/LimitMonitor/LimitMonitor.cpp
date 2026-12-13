#include "Components/LimitMonitor/LimitMonitor.hpp"
#include <cstring>
namespace Components {
namespace {
constexpr U32 HOLDOFF_S = 60;
}
LimitMonitor::LimitMonitor(const char* const compName)
    : LimitMonitorComponentBase(compName), m_n(0), m_mode(Sim::Mode::BOOT), m_trips(0), m_last(0xFF), m_holdoff(0) {
    std::strncpy(m_seq, "seq/safe.bin", sizeof(m_seq) - 1);
    m_seq[sizeof(m_seq) - 1] = 0;
}
void LimitMonitor::addEntry(U32 chan, U8 type, F32 lo, F32 hi, U16 persist, U8 modeMask, U8 action) {
    FW_ASSERT(m_n < MAX_ENTRIES, m_n);
    Entry& e = m_e[m_n++];
    e.chan = chan;
    e.type = type;
    e.lo = lo;
    e.hi = hi;
    e.persist = persist;
    e.modeMask = modeMask;
    e.action = action;
    e.enabled = true;
    e.count = 0;
    m_gold[m_n - 1] = e;
}
void LimitMonitor::setSafeSequence(const char* path) {
    std::strncpy(m_seq, path, sizeof(m_seq) - 1);
    m_seq[sizeof(m_seq) - 1] = 0;
}
void LimitMonitor::modeIn_handler(FwIndexType, const Sim::Mode& mode) { m_mode = mode; }
void LimitMonitor::seqDone_handler(FwIndexType, FwOpcodeType, U32, const Fw::CmdResponse& response) {
    this->log_ACTIVITY_HI_SafeSequenceDone(response);
}
void LimitMonitor::LIMIT_ENABLE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 idx, bool enable) {
    if (idx >= m_n) {
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    m_e[idx].enabled = enable;
    m_gold[idx].enabled = enable;
    m_e[idx].count = 0;
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}
void LimitMonitor::LIMITS_ENABLE_ALL_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, bool enable) {
    for (U8 i = 0; i < m_n; i++) {
        m_e[i].enabled = enable;
        m_gold[i].enabled = enable;
        m_e[i].count = 0;
    }
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}
void LimitMonitor::fdirCtl_handler(FwIndexType, U32 inhibit, U32& trips, U32& violations) {
    m_inhibit = inhibit & INHIBIT_ALLOWED;
    m_inhibitAge = 0;
    trips = m_trips;
    violations = m_mask;
}
U32 LimitMonitor::scrub_handler(FwIndexType) {
    U32 n = 0;
    for (U8 i = 0; i < m_n; i++) {
        Entry& e = m_e[i];
        const Entry& g = m_gold[i];
        // the persistence counter is live data; everything else is configuration
        if (e.chan != g.chan || e.type != g.type || e.lo != g.lo || e.hi != g.hi || e.persist != g.persist ||
            e.modeMask != g.modeMask || e.action != g.action ||
            *reinterpret_cast<const U8*>(&e.enabled) != *reinterpret_cast<const U8*>(&g.enabled)) {
            e = g;
            n++;
        }
    }
    return n;
}
void LimitMonitor::run_handler(FwIndexType, U32) {
    if (m_inhibit != 0 && ++m_inhibitAge > 5) m_inhibit = 0;   // supervisor silent: all limits live again
    if (m_holdoff > 0) m_holdoff--;
    U32 mask = 0;
    const U8 modeBit = static_cast<U8>(1U << static_cast<U8>(m_mode.e));
    for (U8 k = 0; k < m_n; k++) {
        Entry& e = m_e[k];
        if (!e.enabled || !(e.modeMask & modeBit) || ((m_inhibit >> k) & 1)) {
            e.count = 0;
            continue;
        }
        Fw::Time tt;
        Fw::TlmBuffer buf;
        this->tlmGet_out(0, e.chan, tt, buf);
        if (buf.getSize() == 0) continue;   // never reported yet
        F32 v = 0;
        Fw::SerializeStatus st = Fw::FW_SERIALIZE_OK;
        switch (e.type) {
            case T_F32: st = buf.deserializeTo(v); break;
            case T_U32: { U32 x = 0; st = buf.deserializeTo(x); v = static_cast<F32>(x); break; }
            case T_U8: { U8 x = 0; st = buf.deserializeTo(x); v = static_cast<F32>(x); break; }
            case T_BOOL: { bool x = false; st = buf.deserializeTo(x); v = x ? 1.0f : 0.0f; break; }
            default: break;
        }
        if (st != Fw::FW_SERIALIZE_OK) continue;
        if (v < e.lo || v > e.hi) {
            if (e.count < 0xFFFF) e.count++;
            mask |= (1U << k);
            if (e.count == e.persist && e.action == A_EVENT) {
                this->log_WARNING_LO_LimitYellow(k, e.chan, v, e.lo, e.hi);
            } else if (e.count == e.persist) {
                this->log_WARNING_HI_LimitViolation(k, e.chan, v, e.lo, e.hi);
                if (e.action == A_SAFE && m_mode != Sim::Mode::SAFE && m_holdoff == 0) {
                    Fw::String f(m_seq);
                    Svc::SeqArgs args;
                    this->seqRun_out(0, f, args);
                    this->log_WARNING_HI_SafeSequenceStarted(k);
                    m_trips++;
                    m_last = k;
                    m_holdoff = HOLDOFF_S;
                }
            }
        } else {
            e.count = 0;
        }
    }
    m_mask = mask;
    this->tlmWrite_Trips(m_trips);
    this->tlmWrite_LastTrip(m_last);
    this->tlmWrite_ViolationMask(mask);
}
}  // namespace Components
