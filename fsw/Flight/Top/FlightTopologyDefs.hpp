#ifndef FLIGHT_FLIGHTTOPOLOGYDEFS_HPP
#define FLIGHT_FLIGHTTOPOLOGYDEFS_HPP

#include "Svc/Subtopologies/CdhCore/PingEntries.hpp"
#include "Svc/Subtopologies/ComCcsds/PingEntries.hpp"
#include "Svc/Subtopologies/FileHandling/PingEntries.hpp"

#include "Svc/Subtopologies/CdhCore/SubtopologyTopologyDefs.hpp"
#include "Svc/Subtopologies/ComCcsds/SubtopologyTopologyDefs.hpp"
#include "Svc/Subtopologies/FileHandling/SubtopologyTopologyDefs.hpp"

#include "Svc/Subtopologies/ComCcsds/Ports_ComPacketQueueEnumAc.hpp"
#include "Svc/Subtopologies/ComCcsds/Ports_ComBufferQueueEnumAc.hpp"

#include "Flight/Top/FppConstantsAc.hpp"

// Missed health pings (in 0.1 Hz health cycles) before WARNING_HI / FATAL
namespace PingEntries {
namespace Flight_rg10Hz { enum { WARN = 3, FATAL = 5 }; }
namespace Flight_rg1Hz { enum { WARN = 3, FATAL = 5 }; }
namespace Flight_rg0_1Hz { enum { WARN = 3, FATAL = 5 }; }
namespace Flight_cmdSeq { enum { WARN = 3, FATAL = 5 }; }
}  // namespace PingEntries

namespace Flight {
struct TopologyState {
    const char* socketPath;
    bool fdirEnabled = false;
    CdhCore::SubtopologyState cdhCore;
    ComCcsds::SubtopologyState comCcsds;
    FileHandling::SubtopologyState fileHandling;
};
namespace PingEntries = ::PingEntries;
}  // namespace Flight
#endif
