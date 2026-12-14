#include "Components/Adcs/Adcs.hpp"
#include "Components/Adcs/AdcsParams.hpp"
#include <cstring>

using namespace Fsw;

namespace Components {

using namespace AdcsP;
namespace {
template <typename T>
T rd(const U8* p) {
    T x;
    std::memcpy(&x, p, sizeof(T));
    return x;
}
F32 f(double x) { return static_cast<F32>(x); }
Sim::F32x3 f3(V3 v, double s = 1.0) { return Sim::F32x3({f(v.x * s), f(v.y * s), f(v.z * s)}); }
}  // namespace

Adcs::Adcs(const char* const compName)
    : AdcsComponentBase(compName),
      m_mode(Sim::Mode::BOOT),
      m_tick(0),
      m_gyroValid(false),
      m_gyroStale(0),
      m_stNew(false),
      m_stStatus(0),
      m_stLastValidT(-1e9),
      m_sunValid(false),
      m_magNew(false),
      m_magPrevValid(false),
      m_magHave(false),
      m_wheelFail(0),
      m_gpsNew(false),
      m_orbitValid(false),
      m_lastGpsT(-1e9),
      m_attValid(false),
      m_unc(180.0),
      m_resetReq(false),
      m_dumping(false),
      m_pointErr(180.0) {
    for (int i = 0; i < 4; i++) {
        m_wheel[i] = 0;
        m_u[i] = 0;
    }
}

void Adcs::modeIn_handler(FwIndexType, const Sim::Mode& mode) {
    if (mode != m_mode) m_intSig = V3(0, 0, 0);
    m_mode = mode;
}

bool Adcs::statusGet_handler(FwIndexType, F32& rateNormDeg, bool& sunlit, bool& attValid) {
    rateNormDeg = f(norm(m_wGyro - m_bias) / D2R);
    sunlit = m_sunValid;
    attValid = m_attValid;
    return m_gyroValid;
}

void Adcs::SET_GAIN_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 idx, F32 value) {
    F32* g[] = {&m_g.kp_nadir, &m_g.kd_nadir, &m_g.k_sun, &m_g.kd_sun, &m_g.k_bdot, &m_g.k_dump, &m_g.dump_on, &m_g.dump_off};
    if (idx >= 8) {
        this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::VALIDATION_ERROR);
        return;
    }
    *g[idx] = value;
    m_gGold = m_g;   // a commanded change is the new golden copy
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void Adcs::RESET_ESTIMATE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    m_resetReq = true;
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void Adcs::run_handler(FwIndexType, U32) {
    const Fw::Time now = this->getTime();
    const double t = now.getSeconds() + now.getUSeconds() * 1e-6;
    m_tick++;
    if (m_permits != 0 && ++m_permitAge > 50) {   // supervisor silent for 5 s: fall back to the baseline
        m_permits = 0;
        m_wheelExcl = 0;
    }
    readSensors(t);
    if (fdirOn()) {
        fdiStep(t);
        fdiEstimate(t);
    } else {
        m_virtual = false;
        estimate();
    }
    control(t);
    writeActuators();
    if (m_tick % 10 == 0) {
        telemetry(t);
    }
}

void Adcs::readSensors(double t) {
    // ---- gyro
    Sim::DevFrame g = this->devRead_out(0, Sim::DevId::GYRO);
    if (g.get_valid() && g.get_age() == 0 && g.get_len() >= 14 && (g.get_data()[1] & 1)) {
        const U8* d = &g.get_data()[0];
        const I32 gc[3] = {rd<I32>(d + 2), rd<I32>(d + 6), rd<I32>(d + 10)};
        m_wGyro = V3(gc[0], gc[1], gc[2]) * GYRO_LSB;
        m_gyroValid = true;
        m_gyroStale = 0;
        fdiGyroFrame(gc);
    } else {
        m_gyroStale++;
        if (m_gyroStale == 3) {
            this->log_WARNING_HI_GyroStale(m_gyroStale);
        }
        if (m_gyroStale >= 3) {
            m_gyroValid = false;
        }
    }
    m_gyroDev = m_gyroValid;
    // ---- star tracker (5 Hz)
    m_stNew = false;
    Sim::DevFrame s = this->devRead_out(0, Sim::DevId::STAR_TRACKER);
    if (s.get_valid() && s.get_age() == 0 && s.get_len() >= 22) {
        const U8* d = &s.get_data()[0];
        const U8 st = d[1];
        if (st == 1 && m_stStatus != 1) {
            this->log_ACTIVITY_HI_StAcquired();
        } else if (st != 1 && m_stStatus == 1) {
            this->log_WARNING_LO_StLost(st);
        }
        m_stStatus = st;
        const I32 qc[4] = {rd<I32>(d + 2), rd<I32>(d + 6), rd<I32>(d + 10), rd<I32>(d + 14)};
        m_stSilent = 0;
        const bool usable = st == 1 && (fdiStFrame(qc) || !permit(P_ST));
        if (usable) {
            Q q;
            q.x = rd<I32>(d + 2) / 2147483647.0;
            q.y = rd<I32>(d + 6) / 2147483647.0;
            q.z = rd<I32>(d + 10) / 2147483647.0;
            q.w = rd<I32>(d + 14) / 2147483647.0;
            m_CbnMeas = transpose(C_SB) * q2dcm(qnorm(q));
            m_stNew = true;
            m_stLastValidT = t;
        }
    } else if (!s.get_valid() || s.get_age() > 10) {
        if (m_stStatus == 1) {
            this->log_WARNING_LO_StLost(0);
        }
        m_stStatus = 0;   // no frames at all (unpowered / failed)
        m_stSilent++;
    }
    // ---- sun sensors
    Sim::DevFrame c = this->devRead_out(0, Sim::DevId::CSS);
    if (c.get_valid() && c.get_age() <= 2 && c.get_len() >= 13) {
        const U8* d = &c.get_data()[1];
        double cnt[6];
        for (int i = 0; i < 6; i++) cnt[i] = rd<U16>(d + 2 * i) / 4095.0;
        V3 sraw(cnt[0] - cnt[1], cnt[2] - cnt[3], cnt[4] - cnt[5]);
        m_sunValid = norm(sraw) > 0.5;
        if (m_sunValid) m_sunB = unit(sraw);
        fdiCssFrame(cnt, t);
    } else {
        m_sunValid = false;
    }
    // ---- magnetometer: only the sample at the end of the MTQ-off window is used
    m_magNew = false;
    Sim::DevFrame m = this->devRead_out(0, Sim::DevId::MAG);
    if ((m_tick % 10) == 9 && m.get_valid() && m.get_age() == 0 && m.get_len() >= 13) {
        const U8* d = &m.get_data()[1];
        m_magPrev = m_magB;
        m_magPrevValid = m_magHave;
        m_magB = V3(rd<I32>(d), rd<I32>(d + 4), rd<I32>(d + 8)) * MAG_LSB;
        m_magNew = true;
        m_magHave = true;
        const I32 mc[3] = {rd<I32>(d), rd<I32>(d + 4), rd<I32>(d + 8)};
        fdiMagFrame(mc);
    }
    // ---- wheels
    Sim::DevFrame w = this->devRead_out(0, Sim::DevId::RW_TACH);
    if (w.get_valid() && w.get_len() >= 18) {
        const U8* d = &w.get_data()[1];
        for (int i = 0; i < 4; i++) m_wheel[i] = rd<I32>(d + 4 * i) * RW_RPM_LSB * 2 * PI / 60.0;
        m_wheelFail = d[16];
    }
    // ---- GPS (1 Hz) -> J2000 orbit
    m_gpsNew = false;
    Sim::DevFrame p = this->devRead_out(0, Sim::DevId::GPS);
    if (p.get_valid() && p.get_age() == 0 && p.get_len() >= 26 && p.get_data()[1] == 1) {
        const U8* d = &p.get_data()[2];
        const V3 rP(rd<I32>(d), rd<I32>(d + 4), rd<I32>(d + 8));
        const V3 vP = V3(rd<I32>(d + 12), rd<I32>(d + 16), rd<I32>(d + 20)) * 1e-3;
        const M3 C = ecef2eci(t);
        m_rN = C * rP;
        m_vN = C * (vP + cross(V3(0, 0, W_EARTH), rP));
        m_orbitValid = true;
        m_gpsNew = true;
        m_lastGpsT = t;
    } else if (m_orbitValid) {
        // two-body dead reckoning between fixes
        const double r = norm(m_rN);
        m_vN = m_vN + (-MU / (r * r * r) * DT) * m_rN;
        m_rN = m_rN + DT * m_vN;
        if (t - m_lastGpsT > 600.0) {
            m_orbitValid = false;   // stale beyond 10 min: do not trust nadir reference
        }
    }
}

void Adcs::estimate() {
    const V3 w = m_wGyro - m_bias;
    if (m_gyroValid) {
        m_Cbn = dcmprop(m_Cbn, w, DT);
    }
    m_unc += UNC_GROWTH_DEG_S * DT;
    if (m_stNew) {
        // without gyro propagation the estimate is frozen while the body turns: a star tracker fix then
        // resets the attitude directly and must never be fed into the gyro-bias estimate
        if (!m_attValid || m_resetReq || !m_gyroValid) {
            m_Cbn = m_CbnMeas;
            m_attValid = true;
            m_resetReq = false;
            this->log_ACTIVITY_HI_EstimateInit();
        } else {
            const V3 th = dcmerr(m_CbnMeas, m_Cbn);
            m_Cbn = rotp(KQ * th) * m_Cbn;
            m_bias = m_bias - (KB / ST_DT) * th;
        }
        m_Cbn = ortho(m_Cbn);
        m_unc = ST_SIGMA_DEG;
    }
    if (m_unc > UNC_INVALID_DEG) {
        m_attValid = false;
    }
}

void Adcs::control(double) {
    const V3 w = m_wGyro - m_bias;
    V3 tau(0, 0, 0);
    // wheel momentum (body)
    m_H = V3(0, 0, 0);
    for (int i = 0; i < 4; i++) m_H = m_H + (RW_JS * m_wheel[i]) * G[i];
    const double Hm = norm(m_H) * 1e3;
    // MTQ time-sharing: compute at tick%10==9 (after clean magnetometer sample), apply ticks 0..6
    if (m_magNew) {
        m_mNext = V3(0, 0, 0);
        // with the magnetometer rejected, momentum management runs on the model field instead
        if (permit(P_MAG) && m_magBad && m_attValid && m_bModelOk && m_mode != Sim::Mode::DETUMBLE) {
            m_magB = m_Cbn * m_bModelN;
        }
        const double b2 = dot(m_magB, m_magB);
        if (m_mode == Sim::Mode::DETUMBLE && m_magPrevValid) {
            const V3 bdot = m_magB - m_magPrev;   // per 1 s
            m_mNext = (-static_cast<double>(m_g.k_bdot)) * bdot;
        } else if ((m_mode == Sim::Mode::SAFE || m_mode == Sim::Mode::NOMINAL || m_mode == Sim::Mode::DOWNLINK) &&
                   b2 > 1e-14) {
            if (Hm > m_g.dump_on) m_dumping = true;
            if (Hm < m_g.dump_off) m_dumping = false;
            if (m_dumping) m_mNext = (m_g.k_dump / b2) * cross(m_H, m_magB);
        }
        for (int i = 0; i < 3; i++) {
            const double v = m_mNext[i];
            m_mNext[i] = v > MTQ_MAX ? MTQ_MAX : (v < -MTQ_MAX ? -MTQ_MAX : v);
        }
    }
    const U32 phase = m_tick % 10;
    if (phase == 0) m_m = m_mNext;
    if (phase >= 7) m_m = V3(0, 0, 0);

    if (permit(P_SUN) && m_cssBad != 0 && m_attValid && m_orbitValid) {   // failed head: model Sun vector
        m_sunValid = m_sunlit > 0;
        if (m_sunValid) m_sunB = m_sunModelB;
    }
    m_pointErr = 180.0;
    switch (m_mode.e) {
        case Sim::Mode::SAFE:
            if (m_gyroValid) {
                if (m_sunValid) {
                    tau = (static_cast<double>(m_g.k_sun)) * cross(V3(0, 1, 0), m_sunB) - static_cast<double>(m_g.kd_sun) * w;
                    m_pointErr = std::acos(std::fmax(-1.0, std::fmin(1.0, m_sunB.y))) / D2R;
                } else {
                    tau = (-static_cast<double>(m_g.kd_sun)) * w;
                }
            }
            break;
        case Sim::Mode::NOMINAL:
        case Sim::Mode::DOWNLINK:
            if (m_gyroValid && m_attValid && m_orbitValid) {
                const V3 z = unit(-m_rN);
                V3 x = m_vN - dot(m_vN, z) * z;
                x = unit(x);
                const V3 y = cross(z, x);
                const M3 Crn = rows(x, y, z);
                const M3 Cbr = m_Cbn * transpose(Crn);
                const V3 sig = dcm2mrp(Cbr);
                // slew-rate limiting: clip the proportional term to |sigma| <= 0.1 (~23 deg) -> <~0.6 deg/s
                const double sn = norm(sig);
                const V3 sigc = sn > 0.1 ? (0.1 / sn) * sig : sig;
                const double n = norm(cross(m_rN, m_vN)) / dot(m_rN, m_rN);
                const V3 wRN_B = Cbr * V3(0, -n, 0);
                const V3 wBR = w - wRN_B;
                const V3 Iw(INERTIA[0] * w.x, INERTIA[1] * w.y, INERTIA[2] * w.z);
                // integral action rejects constant disturbances -- chiefly wheel bearing friction, which the
                // torque-mode wheel drive does not compensate -- with anti-windup on the integral torque
                m_intSig = m_intSig + DT * sigc;
                V3 ti = (static_cast<double>(m_g.ki_nadir)) * m_intSig;
                const double tin = norm(ti);
                if (tin > INT_TAU_MAX) {
                    m_intSig = (INT_TAU_MAX / tin) * m_intSig;
                    ti = (INT_TAU_MAX / tin) * ti;
                }
                // gyroscopic feed-forward includes the stored wheel momentum: w x (I w + H_wheels)
                tau = (-static_cast<double>(m_g.kp_nadir)) * sigc - static_cast<double>(m_g.kd_nadir) * wBR - ti +
                      cross(w, Iw + m_H);
                m_pointErr = 4.0 * std::atan(norm(sig)) / D2R;
            } else if (m_gyroValid) {
                tau = (-static_cast<double>(m_g.kd_sun)) * w;   // knowledge lost: hold rates
            }
            break;
        default:
            break;
    }
    // allocation: u = -(3/4) G^T tau  (pyramid pseudo-inverse), uniform scaling on saturation
    double umax = 0;
    allocateWheels(tau);
    compensateFriction();
    for (int i = 0; i < 4; i++) umax = std::fmax(umax, std::fabs(m_u[i]));
    if (umax > 0.95 * RW_UMAX) {
        for (int i = 0; i < 4; i++) m_u[i] *= 0.95 * RW_UMAX / umax;
    }
    if (m_mode == Sim::Mode::BOOT || m_mode == Sim::Mode::DETUMBLE) {
        for (int i = 0; i < 4; i++) m_u[i] = 0;
    }
}

// Bearing friction feed-forward: the wheel drive is a pure torque source, so without this every zero crossing of a
// wheel kicks the body. At rest the sign follows the commanded torque, so that the wheel breaks away.
void Adcs::compensateFriction() {
    // Four wheels spinning (+,-,+,-) cancel out, so body feedback cannot see that mode. If the true friction is below
    // the nominal value, the feed-forward would spin it up to saturation; a weak damper keeps it bounded.
    if (m_wheelFail == 0 && m_wheelExcl == 0) {
        const double un = -RW_NULL_K * RW_JS * 0.25 * (m_wheel[0] - m_wheel[1] + m_wheel[2] - m_wheel[3]);
        for (int i = 0; i < 4; i++) m_u[i] += (i % 2 == 0) ? un : -un;
    }
    for (int i = 0; i < 4; i++) {
        if ((m_wheelFail >> i) & 1 || (m_wheelExcl >> i) & 1) continue;
        const double s = std::tanh(m_wheel[i] / RW_FC_W + m_u[i] / RW_FC_U);
        m_u[i] += RW_FC * s + RW_FV * m_wheel[i];
    }
}

void Adcs::writeActuators() {
    Sim::DevFrame rw;
    Sim::DevBytes b;
    for (int i = 0; i < 4; i++) {
        const I32 v = static_cast<I32>(std::lround(m_u[i] * 1e7));
        U8 tmp[4];
        std::memcpy(tmp, &v, 4);
        for (int k = 0; k < 4; k++) b[4 * i + k] = tmp[k];
    }
    rw.set(true, 0, 16, b);
    this->devWrite_out(0, Sim::DevId::RW_CMD, rw);
    Sim::DevFrame mt;
    Sim::DevBytes c;
    for (int i = 0; i < 3; i++) {
        const I16 v = static_cast<I16>(std::lround(m_m[i] / MTQ_MAX * 32767.0));
        U8 tmp[2];
        std::memcpy(tmp, &v, 2);
        c[2 * i] = tmp[0];
        c[2 * i + 1] = tmp[1];
    }
    mt.set(true, 0, 6, c);
    this->devWrite_out(0, Sim::DevId::MTQ_CMD, mt);
}

void Adcs::telemetry(double t) {
    const V3 w = m_wGyro - m_bias;
    const Q q = dcm2q(m_Cbn);
    double wmax = 0;
    Sim::F32x4 rpm, u;
    for (int i = 0; i < 4; i++) {
        rpm[i] = f(m_wheel[i] * 60 / (2 * PI));
        wmax = std::fmax(wmax, std::fabs(rpm[i]));
        u[i] = f(m_u[i] * 1e3);
    }
    this->tlmWrite_Mode(m_mode);
    this->tlmWrite_RateEstDeg(f3(w, 1 / D2R));
    this->tlmWrite_RateNormDeg(f(norm(w) / D2R));
    this->tlmWrite_BiasEstDegHr(f3(m_bias, 3600 / D2R));
    this->tlmWrite_QBN(Sim::F32x4({f(q.x), f(q.y), f(q.z), f(q.w)}));
    this->tlmWrite_AttValid(m_attValid);
    this->tlmWrite_AttUncertDeg(f(m_unc));
    this->tlmWrite_StStatus(m_stStatus);
    this->tlmWrite_StAgeS(f(t - m_stLastValidT));
    this->tlmWrite_SunVecB(f3(m_sunB));
    this->tlmWrite_SunValid(m_sunValid);
    this->tlmWrite_MagBnT(f3(m_magB, 1e9));
    this->tlmWrite_WheelRpm(rpm);
    this->tlmWrite_WheelRpmMax(f(wmax));
    this->tlmWrite_WheelFailMask(m_wheelFail);
    this->tlmWrite_HWheelsmNms(f(norm(m_H) * 1e3));
    this->tlmWrite_PointErrDeg(f(m_pointErr));
    this->tlmWrite_RwTorqueCmdmNm(u);
    this->tlmWrite_MtqCmdAm2(f3(m_mNext));
    this->tlmWrite_Dumping(m_dumping);
    this->tlmWrite_GpsValid(m_orbitValid);
    this->tlmWrite_GyroValid(m_gyroDev);   // device truth, also while a substitute rate is in use
}

}  // namespace Components
