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
};

}  // namespace Components
#endif
