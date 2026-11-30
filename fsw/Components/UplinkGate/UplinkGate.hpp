#ifndef Components_UplinkGate_HPP
#define Components_UplinkGate_HPP
#include "Components/UplinkGate/UplinkGateComponentAc.hpp"
namespace Components {
class UplinkGate final : public UplinkGateComponentBase {
  public:
    static constexpr U16 WINDOW = 64;
    explicit UplinkGate(const char* const compName);
    ~UplinkGate() = default;
  private:
    void dataIn_handler(FwIndexType portNum, Fw::Buffer& data, const ComCfg::FrameContext& context) override;
    void dataReturnIn_handler(FwIndexType portNum, Fw::Buffer& data, const ComCfg::FrameContext& context) override;
    static constexpr U16 N_APID = 8;   // command, file, ... (F Prime packet types)
    bool m_learned[N_APID];
    U16 m_expected[N_APID];
    U32 m_acc, m_rej;
};
}  // namespace Components
#endif
