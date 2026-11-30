// SimHub: lockstep simulation interface board (see SimHub.fpp).
#ifndef Components_SimHub_HPP
#define Components_SimHub_HPP
#include <vector>
#include "Components/SimHub/SimHubComponentAc.hpp"

namespace Components {

class SimHub final : public SimHubComponentBase {
  public:
    static constexpr U32 PROTOCOL_VERSION = 1;
    explicit SimHub(const char* const compName);
    ~SimHub();

    //! Connect to the simulator's Unix socket (simulator is the server)
    bool connectSim(const char* socketPath);
    //! Run the lockstep loop until the simulator sends SHUTDOWN or closes the socket.
    //! Returns the number of ticks executed.
    U64 runLoop();

    //! Optional hook for memory regions exposed to SEU injection
    struct SeuRegion {
        const char* name;
        U8* base;
        FwSizeType len;
    };
    static void registerSeuRegion(U16 id, const char* name, void* base, FwSizeType len);

  private:
    // ---- port handlers
    void dataIn_handler(FwIndexType portNum, Fw::Buffer& data, const ComCfg::FrameContext& context) override;
    void dataReturnIn_handler(FwIndexType portNum, Fw::Buffer& data, const ComCfg::FrameContext& context) override;
    Sim::DevFrame devRead_handler(FwIndexType portNum, U8 dev) override;
    void devWrite_handler(FwIndexType portNum, U8 dev, const Sim::DevFrame& frame) override;
    void timeGetPort_handler(FwIndexType portNum, Fw::Time& time) override;
    void wdogStroke_handler(FwIndexType portNum, U32 code) override;
    void CLOCK_ADJUST_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, I64 deltaUs) override;
    void egseIn_handler(FwIndexType portNum, Fw::ComBuffer& data, U32 context) override;

    // ---- lockstep
    bool handleTick(const U8* body, FwSizeType len);
    void sendDone();
    bool recvMsg(std::vector<U8>& out);
    bool sendMsg(const std::vector<U8>& msg);
    void releaseRadioStatus();

    int m_sock;
    U64 m_tick;
    U64 m_obcNs;
    bool m_primed;
    // device frames (sample-and-hold) and pending command frames
    Sim::DevFrame m_dev[256];
    Sim::DevFrame m_out[256];
    bool m_outValid[256];
    // radio modem
    std::vector<std::vector<U8>> m_txFrames;
    std::vector<std::vector<U8>> m_egse;
    U32 m_radioFree;
    U32 m_txThisTick;
    bool m_statusPending;
    U32 m_framesTx;
    U32 m_bytesRx;
    U32 m_wdogStrokes;
    I64 m_clockAdjNs = 0;
};

}  // namespace Components
#endif
