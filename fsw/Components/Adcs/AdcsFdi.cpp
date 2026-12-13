// ADCS fault detection and accommodation (Phase 2). Method: analytic redundancy with fixed thresholds.
//  - stuck outputs: a healthy sensor here has noise well above one LSB, so bit-identical frames mean "stuck"
//  - gyro: rigid-body momentum balance (I w + H_wheels) catches bias steps; the same dynamics, corrected by
//    star tracker or magnetometer, give a substitute rate when the gyro is gone
//  - star tracker: innovation gate against the propagated estimate; magnetometer + field model arbitrate
//  - magnetometer: compared with the on-board field model
//  - wheels: motor torque commanded vs tachometer acceleration gives bearing friction per wheel
// Everything here reads raw device frames and flight state only.
#include <cmath>
#include "Components/Adcs/Adcs.hpp"
#include "Components/Adcs/AdcsParams.hpp"
#include "Components/Common/Geo.hpp"

using namespace Fsw;
namespace Components {
using namespace AdcsP;
namespace {
constexpr U32 STUCK_GYRO = 10;          // frames (1 s)
constexpr U32 STUCK_ST = 2;             // repeats (0.4 s)
constexpr U32 STUCK_MAG = 5;            // repeats (5 s)
constexpr U32 FRESH_ST = 10;            // changing frames before a stuck tracker is trusted again
constexpr double JUMP_DEG_S = 0.05;     // bias-step threshold, ~7 sigma of the 1 s momentum balance
constexpr double RATE_MAX_FDI = 1.0;    // deg/s: above this the momentum balance is not evaluated
constexpr double ST_GATE_DEG = 0.5;
constexpr double ST_RESET_DEG = 0.2;    // larger innovations reset the attitude, never the bias
constexpr U32 ST_ARB = 25;              // rejected fixes (5 s) before arbitration
constexpr double MAG_TOL_T = 2.5e-6;    // model + bias + attitude error is < 1 uT when healthy
constexpr double MAG_OK_T = 1.5e-6;
constexpr double AID_AFTER_S = 900.0;   // magnetometer attitude aiding after this star tracker gap
constexpr double AID_UNC_DEG = 2.0;     // attitude uncertainty credited to magnetometer aiding
constexpr double OBS_ALONE_S = 600.0;   // substitute rate with no attitude sensor: trusted this long
// Wheel drag, characterised on fault-free development runs: ~8e-8 N m s/rad at the speeds flown.
constexpr U32 DRAG_WIN = 200;           // ticks
constexpr double DRAG_MAX = 5.0e-7;     // N m s/rad, ~6x nominal: report
constexpr double DRAG_SEIZED = 5.0e-6;  // ~60x nominal: stop using the wheel
constexpr double DRAG_IMPULSE = 1.5e-5; // N m s, 4x the tachometer quantisation of one window
constexpr double FRIC_BREAK = 5.0e-5;   // N m, nominal breakaway torque
constexpr U32 DIP_WIN = 600;            // ticks per residual-dipole estimate
constexpr double DIP_GAIN = 0.1, DIP_MAX = 0.05;

double angleDeg(V3 a, V3 b) { return std::acos(std::fmax(-1.0, std::fmin(1.0, dot(unit(a), unit(b))))) / D2R; }
V3 invI(V3 h) { return {h.x / INERTIA[0], h.y / INERTIA[1], h.z / INERTIA[2]}; }
V3 mulI(V3 w) { return {INERTIA[0] * w.x, INERTIA[1] * w.y, INERTIA[2] * w.z}; }
}  // namespace

// ------------------------------------------------------------------ supervisor interface
void Adcs::permitIn_handler(FwIndexType, U8 permits, U8 wheelExclude) {
    m_permits = permits;
    m_wheelExcl = permits != 0 ? wheelExclude : 0;
    m_permitAge = 0;
}

void Adcs::healthGet_handler(FwIndexType, Sim::AdcsHealth& h) {
    const bool gyroBad = !m_gyroDev || m_gyroStuck;
    const V3 w = m_wGyro - m_bias;
    h.set(gyroBad, m_jumps, m_stStuck || m_stInconsistent || m_stSilent > 30, m_magBad, m_cssBad, m_wheelFail,
          m_wheelStalled, m_wheelDrag, m_virtual, m_attValid, attFine(), m_orbitValid, m_sunlit, static_cast<F32>(m_sunModelB.y),
          static_cast<F32>(norm(w) / D2R), static_cast<F32>(m_pointErr));
}

U32 Adcs::scrub_handler(FwIndexType) {
    const U8* a = reinterpret_cast<const U8*>(&m_g);
    const U8* b = reinterpret_cast<const U8*>(&m_gGold);
    U32 n = 0;
    for (FwSizeType i = 0; i < sizeof(Gains); i++) n += a[i] != b[i];
    if (n > 0) m_g = m_gGold;
    return n;
}

// ------------------------------------------------------------------ per-frame checks
void Adcs::fdiGyroFrame(const I32* c) {
    const bool same = c[0] == m_gLast[0] && c[1] == m_gLast[1] && c[2] == m_gLast[2];
    for (int i = 0; i < 3; i++) m_gLast[i] = c[i];
    m_gRepeat = same ? m_gRepeat + 1 : 0;
    if (m_gRepeat >= STUCK_GYRO) m_gyroStuck = true;
    if (m_gRepeat == 0) m_gyroStuck = false;
}

bool Adcs::fdiStFrame(const I32* q) {
    bool same = true;
    for (int i = 0; i < 4; i++) {
        same = same && q[i] == m_qLast[i];
        m_qLast[i] = q[i];
    }
    if (same) {
        m_qFresh = 0;
        if (++m_qRepeat >= STUCK_ST) m_stStuck = true;
    } else {
        m_qRepeat = 0;
        if (++m_qFresh >= FRESH_ST) m_stStuck = false;
    }
    return !m_stStuck && !same;
}

void Adcs::fdiMagFrame(const I32* c) {
    const bool same = c[0] == m_mLast[0] && c[1] == m_mLast[1] && c[2] == m_mLast[2];
    for (int i = 0; i < 3; i++) m_mLast[i] = c[i];
    m_mRepeat = same ? m_mRepeat + 1 : 0;
}

void Adcs::fdiCssFrame(const double* head, double t) {
    if (!fdirOn() || m_tick % 10 != 0) return;
    const V3 sN = sunEci(t);
    m_sunlit = m_orbitValid ? static_cast<I8>(sunlit(m_rN, sN)) : 0;
    if (m_attValid) m_sunModelB = m_Cbn * sN;
    if (!attFine() || m_sunlit <= 0 || norm(m_wGyro - m_bias) > RATE_MAX_FDI * D2R) return;
    for (int i = 0; i < 6; i++) {
        const double c = dot(CSS_N[i], m_sunModelB);
        if (c < 0.25) continue;                     // head not expected to see the Sun well: no evidence
        if (head[i] < 0.3 * c) {
            if (m_cssCnt[i] < 1000) m_cssCnt[i]++;
        } else {
            m_cssCnt[i] = 0;
            m_cssBad &= static_cast<U8>(~(1U << i));
        }
        if (m_cssCnt[i] >= 30) m_cssBad |= static_cast<U8>(1U << i);
    }
}

// ------------------------------------------------------------------ dynamics-based checks (10 Hz)
void Adcs::fdiStep(double t) {
    // wheel momentum change seen by the body; wheels with failed drives or no tachometer are left out
    V3 dH(0, 0, 0);
    V3 H(0, 0, 0);
    for (int i = 0; i < 4; i++) {
        const bool lost = (m_wheelFail >> i) & 1;
        if (!lost && m_wheelPrevOk) dH = dH + (RW_JS * (m_wheel[i] - m_wheelPrev[i])) * G[i];
        if (!lost) H = H + (RW_JS * m_wheel[i]) * G[i];
    }
    // a wheel dropping out makes its momentum vanish from the sum: restart the balance history
    bool wheelGlitch = false;
    const bool havePrev = m_wheelPrevOk;
    const double wPrev[4] = {m_wheelPrev[0], m_wheelPrev[1], m_wheelPrev[2], m_wheelPrev[3]};
    for (int i = 0; i < 4; i++) {
        if (m_wheelPrevOk && std::fabs(m_wheel[i] - m_wheelPrev[i]) * RW_JS > 1.2 * (RW_UMAX + 0.006) * DT) wheelGlitch = true;
        m_wheelPrev[i] = m_wheel[i];
    }
    m_wheelPrevOk = true;

    // ---- rate observer: rigid body driven by measured wheel reaction and known magnetorquer dipole
    const V3 gyr = cross(m_wObs, mulI(m_wObs) + H);
    const V3 mt = m_bModelOk && m_attValid ? cross(m_m + m_dipole, m_Cbn * m_bModelN) : V3(0, 0, 0);
    if (!wheelGlitch) m_wObs = m_wObs + invI(DT * (mt - gyr) - dH);
    const bool gyroOk = m_gyroDev && !m_gyroStuck;
    const V3 wMeas = m_wGyro - m_bias;

    learnDipole(wMeas, H, gyroOk && !wheelGlitch && m_wheelFail == 0 && m_jumpWait == 0 && m_bModelOk && attFine());

    // ---- bias step: momentum p = I w + H must change only by the small gyroscopic term
    if (gyroOk && !wheelGlitch && norm(wMeas) < RATE_MAX_FDI * D2R && m_wheelFail == 0) {
        m_p[m_pN % NP] = mulI(wMeas) + H;
        m_pN++;
        auto mean = [this](U32 from, U32 n) {       // mean of n samples ending `from` samples ago
            V3 s(0, 0, 0);
            for (U32 k = 0; k < n; k++) s = s + m_p[(m_pN - 1 - from - k) % NP];
            return (1.0 / n) * s;
        };
        if (m_jumpWait > 0) {
            if (--m_jumpWait == 0) {
                const V3 dw = invI(mean(0, 10) - m_pBefore);
                if (norm(dw) > JUMP_DEG_S * D2R && permit(P_JUMP)) {
                    m_bias = m_bias + dw;
                    m_jumps++;
                }
                m_pN = 0;
            }
        } else if (m_pN >= NP) {
            const V3 d = invI(mean(0, 10) - mean(10, 10) + (10 * DT) * cross(wMeas, mulI(wMeas) + H));
            if (norm(d) > JUMP_DEG_S * D2R) {
                m_pBefore = mean(20, 10);
                m_jumpWait = 12;
            }
        }
    } else {
        m_pN = 0;
        m_jumpWait = 0;
    }
    if (gyroOk && m_jumpWait == 0) m_wObs = m_wObs + 0.1 * (wMeas - m_wObs);

    // ---- wheel drag coefficient: momentum lost (torque in minus speed gained) per radian turned, 20 s windows
    if (havePrev) {
        for (int i = 0; i < 4; i++) {
            m_loss[i] += m_u[i] * DT - RW_JS * (m_wheel[i] - wPrev[i]);
            m_turn[i] += m_wheel[i] * DT;
        }
        m_winN++;
    }
    if (m_winN >= DRAG_WIN) {
        const double T = DRAG_WIN * DT;
        for (int i = 0; i < 4; i++) {
            const U8 bit = static_cast<U8>(1U << i);
            const double turned = std::fabs(m_turn[i]), loss = turned > 0 ? m_loss[i] * (m_turn[i] > 0 ? 1 : -1) : 0;
            // near standstill a healthy bearing may hold up to its breakaway torque: demand clear excess there
            const double stiction = turned < 15.0 * 2 * PI / 60.0 * T ? FRIC_BREAK * T : 0.0;
            const bool bad = !((m_wheelFail | m_wheelExcl) & bit) && loss - DRAG_MAX * turned - stiction > DRAG_IMPULSE;
            m_dragCnt[i] = bad ? static_cast<U8>(m_dragCnt[i] < 250 ? m_dragCnt[i] + 1 : 250) : 0;
            if (m_dragCnt[i] >= 2) {
                m_wheelDrag |= bit;
                if (loss > DRAG_SEIZED * turned) m_wheelStalled |= bit;
            }
            m_loss[i] = m_turn[i] = 0;
        }
        m_winN = 0;
    }

    // ---- field model and magnetometer check, once per second with the clean (MTQ-off) sample
    if (!m_magNew) return;
    m_bModelOk = m_orbitValid;
    if (m_orbitValid) {
        const M3 Cne = ecef2eci(t);
        m_bModelN = Cne * wmmEcef(transpose(Cne) * m_rN, t);
    }
    if (m_mRepeat >= STUCK_MAG) {
        m_magBad = true;
        m_magOk = 0;
        return;
    }
    if (!m_bModelOk) return;
    const bool attGood = attFine() && t - m_stUsedT < 30.0 && !m_stStuck && !m_stInconsistent &&
                         norm(wMeas) < RATE_MAX_FDI * D2R;
    const double err = attGood ? norm(m_magB - m_Cbn * m_bModelN) : std::fabs(norm(m_magB) - norm(m_bModelN));
    if (err > MAG_TOL_T) {
        m_magOk = 0;
        if (++m_magOff >= 5) m_magBad = true;
    } else {
        m_magOff = 0;
        if (err < MAG_OK_T && m_mRepeat == 0 && attGood && ++m_magOk >= 60) m_magBad = false;
    }
}

// Residual magnetic dipole from the 60 s momentum balance: d(I w + H)/dt + w x (I w + H) = (m_cmd + m_res) x B.
// Learned only while gyro, wheels and attitude are healthy; used by the observer when the gyro is not.
void Adcs::learnDipole(V3 w, V3 H, bool ok) {
    if (!ok || norm(w) > RATE_MAX_FDI * D2R) {
        m_dipN = 0;
        return;
    }
    const V3 p = mulI(w) + H, b = m_Cbn * m_bModelN;
    // ends of the window are 2 s means, to average gyro noise
    if (m_dipN == 0) m_dipP0 = m_dipP1 = m_dipGyr = m_dipB = m_dipCmd = V3(0, 0, 0);
    if (m_dipN < 20) m_dipP0 = m_dipP0 + 0.05 * p;
    if (m_dipN >= 10 && m_dipN < DIP_WIN + 10) {        // between the centres of the two means
        m_dipGyr = m_dipGyr + DT * cross(w, p);
        m_dipB = m_dipB + (1.0 / DIP_WIN) * b;
        m_dipCmd = m_dipCmd + DT * cross(m_m, b);
    }
    if (m_dipN >= DIP_WIN) m_dipP1 = m_dipP1 + 0.05 * p;
    if (++m_dipN < DIP_WIN + 20) return;
    m_dipN = 0;
    const V3 tau = (1.0 / (DIP_WIN * DT)) * (m_dipP1 - m_dipP0 + m_dipGyr - m_dipCmd);
    const V3 e = tau - cross(m_dipole, m_dipB);
    m_dipole = m_dipole + (DIP_GAIN / dot(m_dipB, m_dipB)) * cross(m_dipB, e);
    const double n = norm(m_dipole);
    if (n > DIP_MAX) m_dipole = (DIP_MAX / n) * m_dipole;
}

// ------------------------------------------------------------------ estimation with substitution
void Adcs::fdiEstimate(double t) {
    const double stAge = t - m_stLastValidT;
    const bool gyroOk = m_gyroDev && !m_gyroStuck;
    const bool magOk = !m_magBad && m_bModelOk && m_magHave;
    if (!gyroOk && permit(P_GYRO)) {
        // keep flying on the observer while something still observes the attitude, or briefly without
        m_virtual = stAge < OBS_ALONE_S || magOk;
        m_gyroValid = m_virtual;
        m_wGyro = m_wObs + m_bias;                  // downstream code subtracts the bias again
    } else {
        m_virtual = false;
        if (m_gyroStuck && !permit(P_GYRO)) m_gyroValid = m_gyroDev;
    }
    if (m_gyroValid) m_Cbn = dcmprop(m_Cbn, m_wGyro - m_bias, DT);
    m_unc += (m_virtual ? 20.0 : 1.0) * UNC_GROWTH_DEG_S * DT;

    if (m_stNew) {
        if (!m_attValid || m_resetReq || !m_gyroValid) {
            m_Cbn = m_CbnMeas;
            m_attValid = true;
            m_resetReq = false;
            m_stReject = 0;
            m_unc = ST_SIGMA_DEG;
            this->log_ACTIVITY_HI_EstimateInit();
        } else {
            const V3 th = dcmerr(m_CbnMeas, m_Cbn);
            const M3 E = m_CbnMeas * transpose(m_Cbn);
            const double ang = std::acos(std::fmax(-1.0, std::fmin(1.0, 0.5 * (E.m[0][0] + E.m[1][1] + E.m[2][2] - 1)))) / D2R;
            bool use = ang < ST_GATE_DEG + 3.0 * m_unc || !permit(P_ST);
            if (!use) {
                m_stReject++;
                if (m_stReject >= ST_ARB && magOk) {   // magnetometer sample is at most 1 s old
                    // third witness: which attitude agrees with the measured field?
                    const double eSt = angleDeg(m_magB, m_CbnMeas * m_bModelN);
                    const double eEst = angleDeg(m_magB, m_Cbn * m_bModelN);
                    if (eSt < 2.5 && eSt <= eEst + 0.3) use = true;
                    else if (eEst < 2.5 && eSt > eEst + 1.0) m_stInconsistent = true;
                }
                if (m_stReject >= 3000) use = true;      // 10 min unresolved: the independent sensor wins
            }
            if (use) {
                m_stReject = 0;
                m_stInconsistent = false;
                if (ang > ST_RESET_DEG) {
                    m_Cbn = m_CbnMeas;
                } else if (m_virtual) {
                    m_Cbn = rotp(0.108 * th) * m_Cbn;
                    m_wObs = m_wObs + 0.018 * th;
                } else {
                    m_Cbn = rotp(KQ * th) * m_Cbn;
                    m_bias = m_bias - (KB / ST_DT) * th;
                }
                m_unc = ST_SIGMA_DEG;
            } else {
                m_stLastValidT = m_stUsedT;              // a rejected fix does not count as a fix
            }
        }
        if (m_stReject == 0) m_stUsedT = t;
        m_Cbn = ortho(m_Cbn);
    } else if (m_magNew && magOk && m_attValid && m_gyroValid && norm(m_bModelN) > 1e-6 &&
               (stAge > AID_AFTER_S || (stAge > 10.0 && (m_virtual || m_stStuck || m_stInconsistent || m_stSilent > 30)))) {
        // magnetometer attitude aiding: corrects the two axes normal to the field, which sweeps round the orbit
        const V3 th = cross(unit(m_magB), unit(m_Cbn * m_bModelN));
        if (m_virtual) {
            m_Cbn = rotp(0.04 * th) * m_Cbn;
            m_wObs = m_wObs + 4.0e-4 * th;
        } else {
            m_Cbn = rotp(3.0e-3 * th) * m_Cbn;
            m_bias = m_bias - 2.0e-6 * th;
        }
        m_unc = std::fmin(m_unc, AID_UNC_DEG);
    }
    if (m_unc > UNC_INVALID_DEG) m_attValid = false;
}

// ------------------------------------------------------------------ wheel allocation
void Adcs::allocateWheels(V3 tau) {
    int ex = -1, nEx = 0;
    for (int i = 0; i < 4; i++) {
        if ((m_wheelExcl >> i) & 1) {
            ex = i;
            nEx++;
        }
    }
    if (nEx != 1) {   // all four wheels: pyramid pseudo-inverse (baseline)
        for (int i = 0; i < 4; i++) m_u[i] = -0.75 * dot(G[i], tau);
        return;
    }
    // three wheels: exact solution of sum(u_i G_i) = -tau by Cramer's rule
    int k[3], n = 0;
    for (int i = 0; i < 4; i++)
        if (i != ex) k[n++] = i;
    const double det = dot(G[k[0]], cross(G[k[1]], G[k[2]]));
    m_u[ex] = 0;
    m_u[k[0]] = -dot(tau, cross(G[k[1]], G[k[2]])) / det;
    m_u[k[1]] = -dot(tau, cross(G[k[2]], G[k[0]])) / det;
    m_u[k[2]] = -dot(tau, cross(G[k[0]], G[k[1]])) / det;
}
}  // namespace Components
