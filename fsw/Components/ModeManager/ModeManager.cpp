#include "Components/ModeManager/ModeManager.hpp"
namespace Components {
namespace {
constexpr U32 BOOT_S = 10;
constexpr F32 DETUMBLE_EXIT_DEG_S = 0.5f;
constexpr U32 DETUMBLE_EXIT_HOLD_S = 60;
constexpr F32 RETUMBLE_DEG_S = 3.0f;
constexpr U32 RETUMBLE_HOLD_S = 30;
}  // namespace

ModeManager::ModeManager(const char* const compName)
    : ModeManagerComponentBase(compName),
      m_mode(Sim::Mode::BOOT),
      m_t(0),
      m_lowRate(0),
      m_highRate(0),
      m_safeEntries(0),
      m_payloadEnable(true),
      m_lock(false) {}

void ModeManager::go(Sim::Mode m, U8 reason) {
    if (m == m_mode) {
        return;
    }
    this->log_ACTIVITY_HI_ModeChange(m_mode, m, reason);
    if (m == Sim::Mode::SAFE) {
        m_safeEntries++;
    }
    m_lastReason = reason;
    m_mode = m;
    m_t = 0;
    m_lowRate = m_highRate = 0;
    for (FwIndexType i = 0; i < 2; i++) {
        if (this->isConnected_modeOut_OutputPort(i)) this->modeOut_out(i, m_mode);
    }
}

void ModeManager::SET_MODE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, const Sim::Mode& mode) {
    bool ok = false;
    if (mode == Sim::Mode::SAFE) {
        ok = true;
    } else if (mode == Sim::Mode::NOMINAL) {
        ok = (m_mode == Sim::Mode::SAFE || m_mode == Sim::Mode::NOMINAL || m_mode == Sim::Mode::DOWNLINK);
    }
    if (!ok) {
        this->log_WARNING_LO_ModeRejected(mode, m_mode);
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    go(mode, R_GROUND);
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// FDIR authority over modes: operations -> SAFE, and SAFE -> NOMINAL. Nothing else; BOOT as request = read only.
bool ModeManager::fdirCtl_handler(FwIndexType, const Sim::Mode& req, Sim::Mode& current, U32& timeInMode, U8& lastReason) {
    bool done = false;
    if (req == Sim::Mode::SAFE && (m_mode == Sim::Mode::NOMINAL || m_mode == Sim::Mode::DOWNLINK)) {
        go(Sim::Mode::SAFE, R_FDIR);
        done = true;
    } else if (req == Sim::Mode::NOMINAL && m_mode == Sim::Mode::SAFE) {
        go(Sim::Mode::NOMINAL, R_FDIR);
        done = true;
    }
    current = m_mode;
    timeInMode = m_t;
    lastReason = m_lastReason;
    return done;
}

void ModeManager::PAYLOAD_ENABLE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, bool enable) {
    m_payloadEnable = enable;
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void ModeManager::run_handler(FwIndexType, U32) {
    m_t++;
    F32 rate = 0;
    bool sunlit = false, att = false;
    const bool gyroOk = this->adcsStatus_out(0, rate, sunlit, att);
    // carrier lock from the radio status frame (byte 4 of payload after seq is lock)
    Sim::DevFrame r = this->devRead_out(0, Sim::DevId::RADIO_STATUS);
    m_lock = r.get_valid() && r.get_age() <= 10 && r.get_len() >= 4 && r.get_data()[3] != 0;

    switch (m_mode.e) {
        case Sim::Mode::BOOT:
            if (m_t >= BOOT_S) go((gyroOk && rate < 1.5f) ? Sim::Mode::SAFE : Sim::Mode::DETUMBLE, R_BOOT_DONE);
            break;
        case Sim::Mode::DETUMBLE:
            m_lowRate = (gyroOk && rate < DETUMBLE_EXIT_DEG_S) ? m_lowRate + 1 : 0;
            if (m_lowRate >= DETUMBLE_EXIT_HOLD_S) go(Sim::Mode::SAFE, R_RATES_LOW);
            break;
        case Sim::Mode::SAFE:
        case Sim::Mode::NOMINAL:
        case Sim::Mode::DOWNLINK:
            m_highRate = (gyroOk && rate > RETUMBLE_DEG_S) ? m_highRate + 1 : 0;
            if (m_highRate >= RETUMBLE_HOLD_S) {
                go(Sim::Mode::DETUMBLE, R_RATES_HIGH);
                break;
            }
            if (m_mode == Sim::Mode::NOMINAL && m_lock) go(Sim::Mode::DOWNLINK, R_CARRIER);
            else if (m_mode == Sim::Mode::DOWNLINK && !m_lock) go(Sim::Mode::NOMINAL, R_CARRIER_LOST);
            break;
        default:
            break;
    }
    const bool tx = m_lock && m_mode != Sim::Mode::BOOT;
    const bool payload = (m_mode == Sim::Mode::NOMINAL) && m_payloadEnable;
    this->loadReq_out(0, payload, tx, true);
    // re-broadcast mode every second (subscribers may have been reset)
    for (FwIndexType i = 0; i < 2; i++) {
        if (this->isConnected_modeOut_OutputPort(i)) this->modeOut_out(i, m_mode);
    }
    this->tlmWrite_Mode(m_mode);
    this->tlmWrite_TimeInModeS(m_t);
    this->tlmWrite_SafeEntries(m_safeEntries);
    this->tlmWrite_CarrierLock(m_lock);
    this->tlmWrite_TxOn(tx);
    this->tlmWrite_PayloadOn(payload);
}
}  // namespace Components
