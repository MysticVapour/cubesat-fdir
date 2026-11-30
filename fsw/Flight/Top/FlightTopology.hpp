#ifndef FLIGHT_FLIGHTTOPOLOGY_HPP
#define FLIGHT_FLIGHTTOPOLOGY_HPP
#include "Flight/Top/FlightTopologyDefs.hpp"
namespace Flight {
void setupTopology(const TopologyState& state);
//! Run the lockstep loop; returns ticks executed
U64 runLockstep(const TopologyState& state);
void teardownTopology(const TopologyState& state);
}  // namespace Flight
#endif
