// Flight software entry point (lockstep with the simulator).
// Usage: Flight -s <unix socket path>    (run from the per-run working directory)
#include <Flight/Top/FlightTopology.hpp>
#include <Fw/Logger/Logger.hpp>
#include <Os/Coop/Scheduler.hpp>
#include <Os/Os.hpp>
#include <getopt.h>

int main(int argc, char* argv[]) {
    // Scheduler must own task/queue registration before any component exists
    Os::Coop::Scheduler::instance().install();
    Os::init();
    const char* sock = nullptr;
    int opt = 0;
    while ((opt = getopt(argc, argv, "s:h")) != -1) {
        if (opt == 's') {
            sock = optarg;
        } else {
            Fw::Logger::log("Usage: %s -s <socket>\n", argv[0]);
            return 1;
        }
    }
    if (sock == nullptr) {
        Fw::Logger::log("Usage: %s -s <socket>\n", argv[0]);
        return 1;
    }
    Flight::TopologyState state;
    state.socketPath = sock;
    Flight::setupTopology(state);
    const U64 ticks = Flight::runLockstep(state);
    Fw::Logger::log("Flight: lockstep ended after %llu ticks\n", static_cast<unsigned long long>(ticks));
    Flight::teardownTopology(state);
    return 0;
}
