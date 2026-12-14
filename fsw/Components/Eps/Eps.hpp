#ifndef Components_Eps_HPP
#define Components_Eps_HPP
#include "Components/Eps/EpsComponentAc.hpp"
#include "Components/Ports/DevIdEnumAc.hpp"
namespace Components {
class Eps final : public EpsComponentBase {
  public:
    explicit Eps(const char* const compName);
    // channel ids (local) published for the limit table
    static constexpr FwChanIdType CH_BATTVOLTAGE = CHANNELID_BATTVOLTAGE;
    static constexpr FwChanIdType CH_SOCESTIMATE = CHANNELID_SOCESTIMATE;
    static constexpr FwChanIdType CH_BATTTEMP = CHANNELID_BATTTEMP;
    static constexpr FwChanIdType CH_OBCTEMP = CHANNELID_OBCTEMP;
    ~Eps() = default;
    struct Config {          // exposed to SEU injection
        F32 capacity_ah = 12.8f;
        F32 heater_on_c = 5.0f;
        F32 heater_off_c = 10.0f;
        F32 full_v = 8.30f;
    };
    Config& config() { return m_c; }
  private:
    void run_handler(FwIndexType portNum, U32 context) override;
    void loadReq_handler(FwIndexType portNum, bool payload, bool tx, bool starTracker) override;
    void HEATER_MODE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 mode) override;
    void SOC_SET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, F32 soc) override;
    void healthGet_handler(FwIndexType portNum, Sim::EpsHealth& h) override;
    U32 scrub_handler(FwIndexType portNum) override;
    Config m_c;
    Config m_cGold;          // golden copy (no command changes this block)
    Sim::EpsHealth m_h;
    bool m_reqPayload, m_reqTx, m_reqSt;
    U8 m_heaterMode;
    bool m_heater;
    bool m_socInit;
    F32 m_soc;
    F32 m_socVolt = -1.0f;
    U32 m_stale;
};
}  // namespace Components
#endif
