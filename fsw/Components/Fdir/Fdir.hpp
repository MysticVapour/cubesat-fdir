#ifndef Components_Fdir_HPP
#define Components_Fdir_HPP
#include "Components/Fdir/FdirComponentAc.hpp"
namespace Components {
class Fdir final : public FdirComponentBase {
  public:
    explicit Fdir(const char* const compName);
    ~Fdir() = default;
    void configure(bool enabled);

  private:
    static constexpr U8 NF = 12;                 // number of Sim::FdirFault values
    //! Kept in non-volatile storage, so a reboot knows what the vehicle was doing
    struct Record {
        U32 magic = 0;
        U8 commissioned = 0;                     // ground has put the vehicle in NOMINAL at least once
        U8 opsWanted = 0;                        // vehicle should be in operations (cleared by a ground SAFE command)
        U8 wheelExcl = 0;
        U8 resumes = 0;                          // resumes used in the current budget window
        U32 windowStart = 0;                     // s
        U32 crc = 0;
    };
    void run_handler(FwIndexType portNum, U32 context) override;
    void FDIR_ENABLE_cmdHandler(FwOpcodeType opCode, U32 cmdSeq, bool enable) override;
    void FDIR_RESET_cmdHandler(FwOpcodeType opCode, U32 cmdSeq) override;
    void declare(Sim::FdirFault::T f, bool present, U32 detail, F32 value);
    void load();
    void store();
    static U32 crcOf(const Record& r);

    bool m_enabled;
    U32 m_tick;
    Record m_r;
    bool m_loaded;
    bool m_bootChecked;
    U32 m_mask;                                  // declared faults
    U16 m_clearCnt[NF];
    U32 m_jumpsSeen;
    U32 m_trips;
    U8 m_prevMode;
    U8 m_excursion;                              // FdirFault that caused the current excursion
    U32 m_safeSince;                             // s in SAFE with every resume condition met
    U32 m_resumeHold;                            // s required
    bool m_budgetMsg;
    U16 m_heaterCnt, m_txCnt, m_solarCnt, m_socCnt, m_coldCnt;
    U32 m_tripHold;                              // wait after the next limit trip, s
    U32 m_tripPending;                           // s during which a commanded SAFE belongs to a limit trip
    U16 m_badPoint;                              // s of bad pointing while accommodating
    bool m_accFailed;
};
}  // namespace Components
#endif
