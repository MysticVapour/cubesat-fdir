#ifndef Components_ModeManager_HPP
#define Components_ModeManager_HPP
#include "Components/ModeManager/ModeManagerComponentAc.hpp"
#include "Components/Ports/DevIdEnumAc.hpp"
namespace Components {
class ModeManager final : public ModeManagerComponentBase {
  public:
    // reason codes for ModeChange events
    enum Reason : U8 { R_BOOT_DONE = 0, R_RATES_LOW = 1, R_RATES_HIGH = 2, R_GROUND = 3, R_CARRIER = 4, R_CARRIER_LOST = 5, R_FDIR = 6 };
    explicit ModeManager(const char* const compName);
    ~ModeManager() = default;
  private:
    void run_handler(FwIndexType portNum, U32 context) override;
    void SET_MODE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, const Sim::Mode& mode) override;
    void PAYLOAD_ENABLE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, bool enable) override;
    bool fdirCtl_handler(FwIndexType portNum, const Sim::Mode& req, Sim::Mode& current, U32& timeInMode, U8& lastReason) override;
    void go(Sim::Mode m, U8 reason);
    U8 m_lastReason = 0;
    Sim::Mode m_mode;
    U32 m_t;         // seconds in current mode
    U32 m_lowRate;   // consecutive seconds below detumble-exit rate
    U32 m_highRate;  // consecutive seconds above re-detumble rate
    U32 m_safeEntries;
    bool m_payloadEnable;
    bool m_lock;
};
}  // namespace Components
#endif
