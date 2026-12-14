#ifndef Components_Adcs_HPP
#define Components_Adcs_HPP
#include "Components/Adcs/AdcsComponentAc.hpp"
#include "Components/Ports/DevIdEnumAc.hpp"
#include "Components/Common/Vec.hpp"

namespace Components {

class Adcs final : public AdcsComponentBase {
  public:
    explicit Adcs(const char* const compName);
    // channel ids (local) published for the limit table
    static constexpr FwChanIdType CH_RATENORMDEG = CHANNELID_RATENORMDEG;
    static constexpr FwChanIdType CH_WHEELRPMMAX = CHANNELID_WHEELRPMMAX;
    static constexpr FwChanIdType CH_POINTERRDEG = CHANNELID_POINTERRDEG;
    static constexpr FwChanIdType CH_WHEELFAILMASK = CHANNELID_WHEELFAILMASK;
    static constexpr FwChanIdType CH_STAGES = CHANNELID_STAGES;
    static constexpr FwChanIdType CH_GYROVALID = CHANNELID_GYROVALID;
    ~Adcs() = default;
    //! Gains block (exposed to SEU injection)
    struct Gains {
        F32 kp_nadir = 0.0015f;   // N m per unit MRP
        F32 kd_nadir = 0.0135f;   // N m s
        F32 ki_nadir = 1.5e-5f;   // N m per (unit MRP * s)
        F32 k_sun = 0.0002f;      // N m (caps sun-acquisition slew near 1 deg/s)
        F32 kd_sun = 0.010f;      // N m s
        F32 k_bdot = 4.0e5f;      // A m^2 / (T/s)
        F32 k_dump = 0.002f;      // 1/s
        F32 dump_on = 3.0f;       // mNms
        F32 dump_off = 1.0f;      // mNms
    };
    Gains& gains() { return m_g; }

  private:
    void run_handler(FwIndexType portNum, U32 context) override;
    void modeIn_handler(FwIndexType portNum, const Sim::Mode& mode) override;
    bool statusGet_handler(FwIndexType portNum, F32& rateNormDeg, bool& sunlit, bool& attValid) override;
    void SET_GAIN_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 idx, F32 value) override;
    void RESET_ESTIMATE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;

    void healthGet_handler(FwIndexType portNum, Sim::AdcsHealth& h) override;
    void permitIn_handler(FwIndexType portNum, U8 permits, U8 wheelExclude) override;
    U32 scrub_handler(FwIndexType portNum) override;

    // ---- FDIR (AdcsFdi.cpp). Detection always uses raw frames; accommodation needs a live permit.
    enum Permit : U8 { P_GYRO = 1, P_ST = 2, P_MAG = 4, P_SUN = 8, P_JUMP = 16 };
    bool permit(U8 bit) const { return (m_permits & bit) != 0; }
    bool fdirOn() const { return m_permits != 0; }
    void fdiGyroFrame(const I32* counts);
    bool fdiStFrame(const I32* q);              // true = frame usable
    void fdiMagFrame(const I32* counts);
    void fdiCssFrame(const double* heads, double t);
    void fdiStep(double t);                     // observer, bias-step, wheel, magnetometer checks
    void fdiEstimate(double t);                 // replaces estimate() while FDIR is enabled
    bool attFine() const { return m_attValid && !m_virtual && m_unc < 0.6; }
    void learnDipole(Fsw::V3 w, Fsw::V3 H, bool ok);
    void allocateWheels(Fsw::V3 tau);
    void compensateFriction();

    void readSensors(double t);
    void estimate();
    void control(double t);
    void writeActuators();
    void telemetry(double t);

    Gains m_g;
    Sim::Mode m_mode;
    U32 m_tick;
    // sensors
    Fsw::V3 m_wGyro;
    bool m_gyroValid;
    U32 m_gyroStale;
    bool m_stNew;
    U8 m_stStatus;
    Fsw::M3 m_CbnMeas;
    double m_stLastValidT;
    Fsw::V3 m_sunB;
    bool m_sunValid;
    Fsw::V3 m_magB, m_magPrev;
    bool m_magNew, m_magPrevValid;
    bool m_magHave;
    double m_wheel[4];
    U8 m_wheelFail;
    bool m_gpsNew;
    Fsw::V3 m_rN, m_vN;
    bool m_orbitValid;
    double m_lastGpsT;
    // estimator
    Fsw::M3 m_Cbn;
    Fsw::V3 m_bias;
    bool m_attValid;
    double m_unc;
    bool m_resetReq;
    // control outputs
    double m_u[4];
    Fsw::V3 m_m;      // MTQ dipole applied during the on-window
    Fsw::V3 m_mNext;  // computed at end of off-window
    bool m_dumping;
    double m_pointErr;
    Fsw::V3 m_H;
    Fsw::V3 m_intSig;

    // ---- FDIR state
    Gains m_gGold;              // golden copy for the memory scrub
    U8 m_permits = 0;
    U8 m_wheelExcl = 0;
    U32 m_permitAge = 0;
    bool m_gyroDev = false;     // device truth: fresh, flagged-good frames are arriving
    bool m_gyroStuck = false, m_virtual = false;
    I32 m_gLast[3] = {0, 0, 0};
    U32 m_gRepeat = 0, m_jumps = 0;
    Fsw::V3 m_wObs;             // dynamics observer rate (bias-free, body)
    double m_wheelPrev[4] = {0, 0, 0, 0};
    bool m_wheelPrevOk = false;
    static constexpr int NP = 40;
    Fsw::V3 m_p[NP];            // total body momentum history, 10 Hz
    U32 m_pN = 0, m_jumpWait = 0;
    Fsw::V3 m_pBefore;
    I32 m_qLast[4] = {0, 0, 0, 0};
    U32 m_qRepeat = 0, m_qFresh = 0, m_stReject = 0, m_stSilent = 0;
    double m_stUsedT = -1e9;    // last star tracker fix actually used
    bool m_stStuck = false, m_stInconsistent = false;
    I32 m_mLast[3] = {0, 0, 0};
    U32 m_mRepeat = 0, m_magOff = 0, m_magOk = 0;
    bool m_magBad = false;
    Fsw::V3 m_bModelN;          // model field, inertial (T)
    bool m_bModelOk = false;
    Fsw::V3 m_sunModelB;
    I8 m_sunlit = 0;
    U32 m_cssCnt[6] = {0, 0, 0, 0, 0, 0};
    U8 m_cssBad = 0;
    double m_loss[4] = {0, 0, 0, 0}, m_allow[4] = {0, 0, 0, 0}, m_turn[4] = {0, 0, 0, 0}, m_uPrev[4] = {0, 0, 0, 0};
    double m_fLoss[4][3] = {{0}}, m_fAllow[4][3] = {{0}};
    U32 m_fricN = 0;
    U32 m_winN = 0;
    U8 m_dragCnt[4] = {0, 0, 0, 0};
    U8 m_wheelStalled = 0, m_wheelDrag = 0;
    Fsw::V3 m_dipole;                   // learned residual dipole (A m^2)
    Fsw::V3 m_dipP0, m_dipP1, m_dipGyr, m_dipB, m_dipCmd;
    U32 m_dipN = 0;
};

}  // namespace Components
#endif
