#ifndef Components_Recorder_HPP
#define Components_Recorder_HPP
#include "Components/Recorder/RecorderComponentAc.hpp"
#include "Components/Ports/DevIdEnumAc.hpp"
namespace Components {
class Recorder final : public RecorderComponentBase {
  public:
    static constexpr U32 HK_BYTES = 16u * 1024u * 1024u;      // 16 MiB HK partition
    static constexpr U32 SCI_CAP_BYTES = 48u * 1024u * 1024u;  // science partition (64 MiB total)
    static constexpr U32 SCI_PKT = 480;                        // science packet payload
    static constexpr U32 HK_DECIM_S = 10;                      // record HK telemetry every 10 s (events: always)
    explicit Recorder(const char* const compName);
    ~Recorder() = default;
  private:
    void tlmIn_handler(FwIndexType portNum, Fw::ComBuffer& data, U32 context) override;
    void evtIn_handler(FwIndexType portNum, Fw::ComBuffer& data, U32 context) override;
    void run_handler(FwIndexType portNum, U32 context) override;
    void AUTO_DUMP_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, bool enable) override;
    void RT_ENABLE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, bool enable) override;
    void CLEAR_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void store(const Fw::ComBuffer& data);
    bool popOldest(Fw::ComBuffer& out);   // pops from the un-downlinked tail
    U8 m_hk[HK_BYTES];
    U32 m_head, m_tail, m_used;          // ring of [U16 len][bytes] records
    U32 m_overwritten;
    U32 m_sci, m_sciLost, m_sciDown, m_sciSeq;
    U32 m_rt, m_pb;
    bool m_link, m_auto, m_rtEnable, m_hkWarned, m_sciWarned;
    U32 m_budget;                         // packets that may still be queued this tick
    U32 m_tick10 = 0;
};
}  // namespace Components
#endif
