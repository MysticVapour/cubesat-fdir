#ifndef Components_LimitMonitor_HPP
#define Components_LimitMonitor_HPP
#include "Components/LimitMonitor/LimitMonitorComponentAc.hpp"
namespace Components {
class LimitMonitor final : public LimitMonitorComponentBase {
  public:
    static constexpr U8 MAX_ENTRIES = 24;
    enum ValType : U8 { T_F32 = 0, T_U32 = 1, T_U8 = 2, T_BOOL = 3 };
    enum Action : U8 { A_EVENT = 0, A_SAFE = 1 };
    struct Entry {
        U32 chan = 0;
        U8 type = T_F32;
        F32 lo = 0, hi = 0;
        U16 persist = 1;
        U8 modeMask = 0xFF;   // bit per Sim::Mode
        U8 action = A_EVENT;
        bool enabled = false;
        U16 count = 0;
    };
    explicit LimitMonitor(const char* const compName);
    ~LimitMonitor() = default;
    void addEntry(U32 chan, U8 type, F32 lo, F32 hi, U16 persist, U8 modeMask, U8 action);
    void setSafeSequence(const char* path);
    Entry* table() { return m_e; }
  private:
    void run_handler(FwIndexType portNum, U32 context) override;
    void modeIn_handler(FwIndexType portNum, const Sim::Mode& mode) override;
    void seqDone_handler(FwIndexType portNum, FwOpcodeType opCode, U32 cmdSeq, const Fw::CmdResponse& response) override;
    void LIMIT_ENABLE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, U8 idx, bool enable) override;
    void LIMITS_ENABLE_ALL_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, bool enable) override;
    void fdirCtl_handler(FwIndexType portNum, U32 inhibit, U32& trips, U32& violations) override;
    U32 scrub_handler(FwIndexType portNum) override;
    static constexpr U32 INHIBIT_ALLOWED = (1U << 7) | (1U << 9);   // wheel status, gyro validity: nothing else
    Entry m_e[MAX_ENTRIES];
    Entry m_gold[MAX_ENTRIES];
    U32 m_inhibit = 0;
    U32 m_inhibitAge = 0;
    U32 m_mask = 0;
    U8 m_n;
    Sim::Mode m_mode;
    U32 m_trips;
    U8 m_last;
    U32 m_holdoff;   // seconds before another safe trip may fire
    char m_seq[80];
};
}  // namespace Components
#endif
