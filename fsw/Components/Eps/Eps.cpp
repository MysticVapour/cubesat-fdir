#include "Components/Eps/Eps.hpp"
#include <cmath>
#include <cstring>
namespace Components {
namespace {
template <typename T>
T rd(const U8* p) {
    T x;
    std::memcpy(&x, p, sizeof(T));
    return x;
}
constexpr F32 ADC_FULL = 4095.0f;
constexpr F32 V_FS = 10.0f;
constexpr F32 I_FS = 8.0f;
// on-board copy of the pack OCV table (2S), for SOC initialisation
const F32 SOC_T[12] = {0.0f, 0.05f, 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f, 0.9f, 1.0f};
const F32 OCV_T[12] = {6.00f, 6.60f, 6.90f, 7.10f, 7.24f, 7.34f, 7.44f, 7.58f, 7.76f, 7.94f, 8.14f, 8.36f};
constexpr F32 R_PACK = 0.0175f + 0.010f;   // nominal pack R0 + R1 at 25 C
constexpr F32 R_ARR = 3500.0f;             // K, resistance rise in the cold (cell characterisation)
constexpr F32 SOCV_TAU = 120.0f;           // s
F32 socFromOcv(F32 v) {
    if (v <= OCV_T[0]) return 0.0f;
    for (int i = 1; i < 12; i++) {
        if (v <= OCV_T[i]) return SOC_T[i - 1] + (SOC_T[i] - SOC_T[i - 1]) * (v - OCV_T[i - 1]) / (OCV_T[i] - OCV_T[i - 1]);
    }
    return 1.0f;
}
}  // namespace

Eps::Eps(const char* const compName)
    : EpsComponentBase(compName), m_reqPayload(false), m_reqTx(false), m_reqSt(true), m_heaterMode(0),
      m_heater(false), m_socInit(false), m_soc(0.5f), m_stale(0) {}

void Eps::loadReq_handler(FwIndexType, bool payload, bool tx, bool starTracker) {
    m_reqPayload = payload;
    m_reqTx = tx;
    m_reqSt = starTracker;
}

void Eps::HEATER_MODE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 mode) {
    if (mode > 2) {
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    m_heaterMode = mode;
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void Eps::SOC_SET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 soc) {
    m_soc = soc;
    m_socInit = true;
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void Eps::healthGet_handler(FwIndexType, Sim::EpsHealth& h) { h = m_h; }

U32 Eps::scrub_handler(FwIndexType) {
    const U8* a = reinterpret_cast<const U8*>(&m_c);
    const U8* b = reinterpret_cast<const U8*>(&m_cGold);
    U32 n = 0;
    for (FwSizeType i = 0; i < sizeof(Config); i++) n += a[i] != b[i];
    if (n > 0) m_c = m_cGold;
    return n;
}

void Eps::run_handler(FwIndexType, U32) {
    Sim::DevFrame e = this->devRead_out(0, Sim::DevId::EPS);
    Sim::DevFrame t = this->devRead_out(0, Sim::DevId::THERMAL);
    const bool epsOk = e.get_valid() && e.get_age() <= 20 && e.get_len() >= 13;
    F32 v = 0, i = 0;
    if (epsOk) {
        const U8* d = &e.get_data()[1];
        v = rd<U16>(d) / ADC_FULL * V_FS;
        i = (rd<U16>(d + 2) / ADC_FULL - 0.5f) * 2.0f * I_FS;
        Sim::F32x3 pan;
        F32 psol = 0;
        for (int k = 0; k < 3; k++) {
            pan[k] = rd<U16>(d + 4 + 2 * k) / ADC_FULL * I_FS;
            psol += pan[k] * v;
        }
        this->tlmWrite_PanelCurrent(pan);
        m_h.set_panelW(Sim::F32x3({pan[0] * v, pan[1] * v, pan[2] * v}));
        m_h.set_switchReadback(rd<U16>(d + 10));
        this->tlmWrite_SolarPowerW(psol);
        this->tlmWrite_SwitchReadback(rd<U16>(d + 10));
        // SOC: initialise from rested-voltage estimate, then coulomb-count (1 s steps)
        if (!m_socInit) {
            m_soc = socFromOcv(v - i * R_PACK);
            m_socInit = true;
        } else {
            m_soc += i * (1.0f / 3600.0f) / m_c.capacity_ah;
        }
        if (v >= m_c.full_v && std::fabs(i) < 0.15f) m_soc = 1.0f;   // top-of-charge resync
        m_soc = m_soc < 0.0f ? 0.0f : (m_soc > 1.0f ? 1.0f : m_soc);
        m_stale = 0;
    } else if (++m_stale == 5) {
        this->log_WARNING_HI_EpsStale();
    }
    F32 tb = 20.0f;
    if (t.get_valid() && t.get_len() >= 12) {
        const U8* d = &t.get_data()[1];
        // node order: battery, obc, wheels, structure, wing1, wing2 (0.1 C per count)
        tb = rd<I16>(d) * 0.1f;
        this->tlmWrite_BattTemp(tb);
        this->tlmWrite_ObcTemp(rd<I16>(d + 2) * 0.1f);
        this->tlmWrite_WheelTemp(rd<I16>(d + 4) * 0.1f);
        this->tlmWrite_StructTemp(rd<I16>(d + 6) * 0.1f);
        this->tlmWrite_WingTemp(Sim::F32x3({rd<I16>(d + 8) * 0.1f, rd<I16>(d + 10) * 0.1f, 0.0f}));
    }
    const bool prev = m_heater;
    if (m_heaterMode == 1) m_heater = true;
    else if (m_heaterMode == 2) m_heater = false;
    else if (tb < m_c.heater_on_c) m_heater = true;
    else if (tb > m_c.heater_off_c) m_heater = false;
    if (prev != m_heater) this->log_ACTIVITY_LO_HeaterChange(m_heater);

    const U16 bits = static_cast<U16>((m_reqPayload ? 1 : 0) | (m_reqTx ? 2 : 0) | (m_heater ? 4 : 0) | (m_reqSt ? 8 : 0));
    Sim::DevFrame sw;
    Sim::DevBytes b;
    b[0] = static_cast<U8>(bits & 0xFF);
    b[1] = static_cast<U8>(bits >> 8);
    sw.set(true, 0, 2, b);
    this->devWrite_out(0, Sim::DevId::SWITCHES, sw);

    m_h.set_valid(epsOk);
    m_h.set_volts(v);
    m_h.set_soc(m_soc);
    if (epsOk) {
        const F32 r = R_PACK * std::exp(R_ARR * (1.0f / (tb + 273.15f) - 1.0f / 298.15f));
        const F32 sv = socFromOcv(v - i * r);
        m_socVolt = m_socVolt < 0.0f ? sv : m_socVolt + (sv - m_socVolt) / SOCV_TAU;
        m_h.set_socVolt(m_socVolt);
    }
    m_h.set_battTemp(tb);
    m_h.set_switchCmd(bits);
    if (epsOk) {   // never publish values that were not measured
        this->tlmWrite_BattVoltage(v);
        this->tlmWrite_BattCurrent(i);
        this->tlmWrite_SocEstimate(m_soc);
    }
    this->tlmWrite_HeaterOn(m_heater);
    this->tlmWrite_SwitchCmd(bits);
    this->tlmWrite_EpsValid(epsOk);
}
}  // namespace Components
