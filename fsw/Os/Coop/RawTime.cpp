#include "Os/Coop/RawTime.hpp"
#include "Fw/Types/Assert.hpp"
namespace Os {
namespace Coop {
namespace RawTime {
U64 CoopRawTime::s_simNs = 0;
void CoopRawTime::setSimNs(U64 ns) { s_simNs = ns; }
U64 CoopRawTime::getSimNs() { return s_simNs; }
RawTimeHandle* CoopRawTime::getHandle() { return &this->m_handle; }
CoopRawTime::Status CoopRawTime::now() {
    this->m_handle.m_ns = s_simNs;
    return Status::OP_OK;
}
CoopRawTime::Status CoopRawTime::getTimeInterval(const Os::RawTime& other, Fw::TimeInterval& interval) const {
    const CoopRawTimeHandle* o = static_cast<const CoopRawTimeHandle*>(const_cast<Os::RawTime&>(other).getHandle());
    FW_ASSERT(o != nullptr);
    U64 a = this->m_handle.m_ns, b = o->m_ns;
    U64 d = (a > b) ? a - b : b - a;
    interval.set(static_cast<U32>(d / 1000000000ULL), static_cast<U32>((d % 1000000000ULL) / 1000ULL));
    return Status::OP_OK;
}
Fw::SerializeStatus CoopRawTime::serializeTo(Fw::SerialBufferBase& buffer, Fw::Endianness mode) const {
    Fw::SerializeStatus s = buffer.serializeFrom(static_cast<U32>(this->m_handle.m_ns / 1000000000ULL), mode);
    if (s != Fw::SerializeStatus::FW_SERIALIZE_OK) { return s; }
    return buffer.serializeFrom(static_cast<U32>(this->m_handle.m_ns % 1000000000ULL), mode);
}
Fw::SerializeStatus CoopRawTime::deserializeFrom(Fw::SerialBufferBase& buffer, Fw::Endianness mode) {
    U32 sec = 0, nsec = 0;
    Fw::SerializeStatus s = buffer.deserializeTo(sec, mode);
    if (s != Fw::SerializeStatus::FW_SERIALIZE_OK) { return s; }
    s = buffer.deserializeTo(nsec, mode);
    if (s != Fw::SerializeStatus::FW_SERIALIZE_OK) { return s; }
    this->m_handle.m_ns = static_cast<U64>(sec) * 1000000000ULL + nsec;
    return Fw::SerializeStatus::FW_SERIALIZE_OK;
}
}  // namespace RawTime
}  // namespace Coop
}  // namespace Os
