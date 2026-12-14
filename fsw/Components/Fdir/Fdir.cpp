#include "Components/Fdir/Fdir.hpp"
#include <cmath>
#include <cstddef>
#include "Os/File.hpp"
namespace Components {
namespace {
constexpr const char* NVM = "fdir_state.bin";
constexpr U32 MAGIC = 0x46444952;                 // "FDIR"
constexpr F32 SOC_EXCURSION = 0.36f, SOC_RESUME = 0.70f, SOC_RESUME_OTHER = 0.45f, SOC_MIN_HOT = 0.40f;
constexpr F32 SOCV_MARGIN = 0.06f;                // voltage-based charge is trusted to this much
constexpr F32 COLD_EXCURSION_C = -2.5f, COLD_RESUME_C = 12.0f, COLD_RESUME_OTHER = 3.0f, HOT_LEAVE_C = 41.0f;
constexpr U32 HOLD_TRIP_S = 300, HOLD_TRIP_MAX_S = 4800, HOLD_BOOT_S = 60, HOLD_EXCURSION_S = 10;
constexpr U8 RESUME_BUDGET = 12;                  // per 12 h window
constexpr U32 WINDOW_S = 12 * 3600;
constexpr U8 PERMITS = 0x1F;
constexpr F32 PANEL_W[3] = {24.94f, 24.94f, 24.94f};   // +Y facets at normal incidence, beginning of life (design value)
constexpr F32 PANEL_RATIO = 0.85f;                // healthy: ~1.15 (cold arrays) down to ~0.93 (hot); one wing lost: ~0.76
U8 bitOf(U8 m) { U8 k = 0; while (m > 1) { m >>= 1; k++; } return k; }
}  // namespace

Fdir::Fdir(const char* const compName)
    : FdirComponentBase(compName), m_enabled(false), m_tick(0), m_loaded(false), m_bootChecked(false), m_mask(0),
      m_jumpsSeen(0), m_trips(0), m_prevMode(0), m_excursion(0), m_safeSince(0), m_resumeHold(HOLD_TRIP_S),
      m_budgetMsg(false), m_heaterCnt(0), m_txCnt(0), m_solarCnt(0), m_socCnt(0), m_coldCnt(0), m_tripHold(HOLD_TRIP_S),
      m_tripPending(0), m_badPoint(0), m_accFailed(false) {
    for (U8 i = 0; i < NF; i++) m_clearCnt[i] = 0;
}

void Fdir::configure(bool enabled) { m_enabled = enabled; }

// ------------------------------------------------------------------ non-volatile record
U32 Fdir::crcOf(const Record& r) {
    const U8 b[12] = {static_cast<U8>(r.magic), static_cast<U8>(r.magic >> 8), static_cast<U8>(r.magic >> 16),
                      static_cast<U8>(r.magic >> 24), r.commissioned, r.opsWanted, r.wheelExcl, r.resumes,
                      static_cast<U8>(r.windowStart), static_cast<U8>(r.windowStart >> 8),
                      static_cast<U8>(r.windowStart >> 16), static_cast<U8>(r.windowStart >> 24)};
    U32 c = 0xFFFFFFFFU;
    for (U8 x : b) {
        c ^= x;
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ ((c & 1) ? 0xEDB88320U : 0U);
    }
    return ~c;
}

void Fdir::load() {
    m_loaded = true;
    Os::File f;
    Record r;
    if (f.open(NVM, Os::File::OPEN_READ) == Os::File::OP_OK) {
        FwSizeType n = sizeof(r);
        if (f.read(reinterpret_cast<U8*>(&r), n) == Os::File::OP_OK && n == sizeof(r) && r.magic == MAGIC && r.crc == crcOf(r)) {
            m_r = r;
        }
        f.close();
    }
}

void Fdir::store() {
    m_r.magic = MAGIC;
    m_r.crc = crcOf(m_r);
    Os::File f;
    if (f.open(NVM, Os::File::OPEN_CREATE, Os::File::OVERWRITE) == Os::File::OP_OK) {
        FwSizeType n = sizeof(m_r);
        (void)f.write(reinterpret_cast<const U8*>(&m_r), n);
        f.close();
    }
}

// ------------------------------------------------------------------ commands
void Fdir::FDIR_ENABLE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, bool enable) {
    m_enabled = enable;
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

void Fdir::FDIR_RESET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) {
    m_mask = 0;
    m_r.wheelExcl = 0;
    m_r.resumes = 0;
    m_accFailed = false;
    m_budgetMsg = false;
    store();
    this->cmdResponse_out(opCode, cmdSeq, Fw::CmdResponse::OK);
}

// declare on the first second a check reports a fault; clear after 60 s without it
void Fdir::declare(Sim::FdirFault::T f, bool present, U32 detail, F32 value) {
    const U32 bit = 1U << f;
    if (present) {
        m_clearCnt[f] = 0;
        if (!(m_mask & bit)) {
            m_mask |= bit;
            this->log_WARNING_HI_FaultDeclared(Sim::FdirFault(f), detail, value);
        }
    } else if ((m_mask & bit) && ++m_clearCnt[f] >= 60) {
        m_mask &= ~bit;
        this->log_ACTIVITY_HI_FaultCleared(Sim::FdirFault(f));
    }
}

void Fdir::run_handler(FwIndexType, U32) {
    if (m_tick++ % 10 != 0) return;
    if (!m_enabled) return;                       // permits and inhibits lapse on their own within 5 s
    if (!m_loaded) load();
    const U32 now = this->getTime().getSeconds();

    Sim::AdcsHealth a;
    this->adcsHealth_out(0, a);
    Sim::EpsHealth e;
    this->epsHealth_out(0, e);
    Sim::Mode mode;
    U32 tMode = 0, trips = 0, viol = 0;
    U8 reason = 0;
    (void)this->modeCtl_out(0, Sim::Mode::BOOT, mode, tMode, reason);
    const bool ops = mode == Sim::Mode::NOMINAL || mode == Sim::Mode::DOWNLINK;
    bool save = false;

    // ---------------------------------------------------------------- declarations
    if (!m_bootChecked) {
        m_bootChecked = true;
        if (m_r.commissioned) this->declare(Sim::FdirFault::COMPUTER_RESET, true, m_r.opsWanted, 0.0f);
    } else {
        this->declare(Sim::FdirFault::COMPUTER_RESET, false, 0, 0.0f);
    }
    U32 fixed = 0, where = 0;
    for (FwIndexType i = 0; i < 3; i++) {
        const U32 n = this->scrub_out(i);
        if (n > 0) where = static_cast<U32>(i);
        fixed += n;
    }
    this->declare(Sim::FdirFault::MEMORY, fixed > 0, where, static_cast<F32>(fixed));
    const bool settled = mode != Sim::Mode::BOOT;
    const U8 wheels = static_cast<U8>(a.get_wheelStatus() | a.get_wheelStalled() | a.get_wheelDrag());
    this->declare(Sim::FdirFault::REACTION_WHEEL, wheels != 0, wheels, a.get_rateDeg());
    const bool jump = a.get_gyroJumps() != m_jumpsSeen;
    m_jumpsSeen = a.get_gyroJumps();
    this->declare(Sim::FdirFault::GYRO, settled && (a.get_gyroBad() || jump), jump ? 1 : 0, a.get_rateDeg());
    this->declare(Sim::FdirFault::STAR_TRACKER, settled && a.get_stBad(), 0, a.get_pointErrDeg());
    this->declare(Sim::FdirFault::MAGNETOMETER, a.get_magBad(), 0, 0.0f);
    this->declare(Sim::FdirFault::SUN_SENSOR, a.get_cssBad() != 0, a.get_cssBad(), 0.0f);
    if (e.get_valid() && tMode > 5) {
        const U16 diff = static_cast<U16>(e.get_switchCmd() ^ e.get_switchReadback());
        m_heaterCnt = (diff & 4) ? static_cast<U16>(m_heaterCnt + 1) : 0;
        m_txCnt = (diff & 2) ? static_cast<U16>(m_txCnt + 1) : 0;
        this->declare(Sim::FdirFault::HEATER, m_heaterCnt >= 10, e.get_switchReadback(), e.get_battTemp());
        this->declare(Sim::FdirFault::TRANSMITTER, m_txCnt >= 10, e.get_switchReadback(), 0.0f);
        // array output vs the Sun geometry; only when the battery can take the power, because a full
        // battery makes a real converter back off and hides what the array could deliver
        const F32 c = a.get_sunCosY();
        if (a.get_attFine() && a.get_sunlit() > 0 && c > 0.25f && e.get_soc() < 0.97f) {
            F32 got = 0, want = 0;
            U32 worst = 0;
            F32 lo = 10;
            for (U32 k = 0; k < 3; k++) {
                got += e.get_panelW()[k];
                want += PANEL_W[k] * c;
                const F32 r = e.get_panelW()[k] / (PANEL_W[k] * c);
                if (r < lo) { lo = r; worst = k; }
            }
            m_solarCnt = (got / want < PANEL_RATIO) ? static_cast<U16>(m_solarCnt + 1) : 0;
            this->declare(Sim::FdirFault::SOLAR_ARRAY, m_solarCnt >= 60, worst, got / want);
        }
    }

    // ---------------------------------------------------------------- accommodation
    const U8 gone = static_cast<U8>(a.get_wheelStatus() | a.get_wheelStalled());
    if (gone != 0 && m_r.wheelExcl == 0) {        // authority: at most one wheel may be excluded
        m_r.wheelExcl = static_cast<U8>(1U << bitOf(gone));
        save = true;
        this->log_ACTIVITY_HI_WheelExcluded(m_r.wheelExcl);
    }
    const bool accommodating = m_r.wheelExcl != 0 || a.get_virtualGyro();
    // probation: an accommodation that does not hold pointing hands control back to the baseline limits
    if (ops && accommodating && a.get_pointErrDeg() > 10.0f) {
        if (++m_badPoint == 590 && !m_accFailed) {
            m_accFailed = true;
            this->log_WARNING_HI_AccommodationFailed(a.get_pointErrDeg());
        }
    } else {
        m_badPoint = 0;
        if (!accommodating) m_accFailed = false;
    }
    U32 inhibit = 0;
    if (!m_accFailed) {
        if (m_r.wheelExcl != 0 && (a.get_wheelStatus() & ~m_r.wheelExcl) == 0) inhibit |= 1U << 7;
        if (a.get_virtualGyro()) inhibit |= 1U << 9;
    }
    this->limitCtl_out(0, inhibit, trips, viol);
    this->adcsPermit_out(0, PERMITS, m_r.wheelExcl);

    // ---------------------------------------------------------------- what does the ground want?
    // A SAFE command arrives the same way from the ground and from the stored limit response; a limit trip
    // in the last 10 s identifies the latter.
    if (trips != m_trips) {
        m_tripPending = 10;
        m_excursion = 0;
        m_resumeHold = m_tripHold;                           // each trip in the window doubles the next wait
        m_tripHold = m_tripHold * 2 > HOLD_TRIP_MAX_S ? HOLD_TRIP_MAX_S : m_tripHold * 2;
    } else if (m_tripPending > 0) {
        m_tripPending--;
    }
    m_trips = trips;
    if (ops && !m_r.opsWanted) {                             // only the ground can start operations
        m_r.commissioned = m_r.opsWanted = 1;
        save = true;
    }
    if (mode.e != m_prevMode) {
        if (mode == Sim::Mode::SAFE) {
            m_safeSince = 0;
            if (reason == 3 && m_tripPending == 0 && m_r.opsWanted) {
                m_r.opsWanted = 0;                           // the ground wants SAFE: never override it
                save = true;
            }
        }
        m_prevMode = mode.e;
    }

    // ---------------------------------------------------------------- protective excursions
    // coulomb counting reads high after a capacity loss, so the voltage-based estimate can overrule it downwards
    const F32 soc = e.get_soc() < e.get_socVolt() + SOCV_MARGIN ? e.get_soc() : e.get_socVolt() + SOCV_MARGIN;
    m_socCnt = (e.get_valid() && soc < SOC_EXCURSION) ? static_cast<U16>(m_socCnt + 1) : 0;
    m_coldCnt = (e.get_valid() && e.get_battTemp() < COLD_EXCURSION_C) ? static_cast<U16>(m_coldCnt + 1) : 0;
    if (ops && m_r.opsWanted && (m_socCnt >= 10 || m_coldCnt >= 10)) {
        const bool power = m_socCnt >= 10;
        m_excursion = power ? Sim::FdirFault::SOLAR_ARRAY : Sim::FdirFault::HEATER;
        if (this->modeCtl_out(0, Sim::Mode::SAFE, mode, tMode, reason)) {
            this->log_ACTIVITY_HI_Excursion(power ? Sim::FdirFault::SOLAR_ARRAY : Sim::FdirFault::HEATER,
                                            power ? soc : e.get_battTemp());
            m_resumeHold = HOLD_EXCURSION_S;
            m_safeSince = 0;
            m_prevMode = mode.e;
        }
    }

    // ---------------------------------------------------------------- resume
    if (now - m_r.windowStart > WINDOW_S) {
        m_r.windowStart = now;
        m_r.resumes = 0;
        m_budgetMsg = false;
        m_tripHold = HOLD_TRIP_S;
        save = true;
    }
    if (mode == Sim::Mode::SAFE && m_r.opsWanted) {
        if (reason == 0) m_resumeHold = HOLD_BOOT_S;
        const F32 tb = e.get_battTemp();
        const bool hot = tb > HOT_LEAVE_C;                   // Sun-pointing overheats the battery: nadir is cooler
        const U32 ignore = hot ? (1U << 2) : 0U;             // ... so a hot-battery violation must not hold us here
        const bool energy = soc > (hot ? SOC_MIN_HOT : (m_excursion == Sim::FdirFault::SOLAR_ARRAY ? SOC_RESUME : SOC_RESUME_OTHER));
        const bool warm = tb > (m_excursion == Sim::FdirFault::HEATER ? COLD_RESUME_C : COLD_RESUME_OTHER);
        const bool ok = e.get_valid() && energy && warm && (viol & ~inhibit & ~ignore) == 0 && a.get_attValid() &&
                        a.get_orbitValid() && a.get_rateDeg() < 0.5f && (!a.get_gyroBad() || a.get_virtualGyro());
        m_safeSince = ok ? m_safeSince + 1 : 0;
        if (m_safeSince >= (hot ? HOLD_EXCURSION_S : m_resumeHold)) {
            if (m_r.resumes < RESUME_BUDGET) {
                m_r.resumes++;
                save = true;
                if (this->modeCtl_out(0, Sim::Mode::NOMINAL, mode, tMode, reason)) {
                    this->log_ACTIVITY_HI_Resume(m_r.resumes);
                }
                m_prevMode = mode.e;
                m_excursion = 0;
                m_safeSince = 0;
                m_resumeHold = HOLD_TRIP_S;
            } else if (!m_budgetMsg) {
                m_budgetMsg = true;
                this->log_WARNING_HI_ResumeBudgetSpent();
            }
        }
    }
    if (save) store();

    this->tlmWrite_FaultMask(m_mask);
    this->tlmWrite_Permits(PERMITS);
    this->tlmWrite_WheelExcluded(m_r.wheelExcl);
    this->tlmWrite_VirtualGyro(a.get_virtualGyro());
    this->tlmWrite_Excursion(m_excursion);
    this->tlmWrite_ResumesLeft(static_cast<U8>(RESUME_BUDGET - m_r.resumes));
}
}  // namespace Components
