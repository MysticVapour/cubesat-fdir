// Simulation-time Os::RawTime. Every "now()" returns the current simulated
// on-board time set by the SimHub at the start of each tick, so framework
// timing telemetry (e.g. ActiveRateGroup cycle time) is deterministic.
// Real CPU cost is measured separately (CLOCK_THREAD_CPUTIME_ID) and sent to
// the host log only, never into telemetry.
#ifndef OS_COOP_RAWTIME_HPP
#define OS_COOP_RAWTIME_HPP
#include "Os/RawTime.hpp"
namespace Os {
namespace Coop {
namespace RawTime {
struct CoopRawTimeHandle : public RawTimeHandle {
    U64 m_ns = 0;
};
class CoopRawTime : public RawTimeInterface {
  public:
    CoopRawTime() = default;
    ~CoopRawTime() override = default;
    RawTimeHandle* getHandle() override;
    Status now() override;
    Status getTimeInterval(const Os::RawTime& other, Fw::TimeInterval& interval) const override;
    Fw::SerializeStatus serializeTo(Fw::SerialBufferBase& buffer,
                                    Fw::Endianness mode = Fw::Endianness::BIG) const override;
    Fw::SerializeStatus deserializeFrom(Fw::SerialBufferBase& buffer,
                                        Fw::Endianness mode = Fw::Endianness::BIG) override;
    static void setSimNs(U64 ns);
    static U64 getSimNs();
  private:
    CoopRawTimeHandle m_handle;
    static U64 s_simNs;
};
}  // namespace RawTime
}  // namespace Coop
}  // namespace Os
#endif
