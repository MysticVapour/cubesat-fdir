#include "Os/Coop/RawTime.hpp"
#include "Os/Delegate.hpp"
namespace Os {
RawTimeInterface* RawTimeInterface::getDelegate(RawTimeHandleStorage& aligned_placement_new_memory,
                                                const RawTimeInterface* to_copy,
                                                RawTimeSource source) {
    (void)source;
    return Os::Delegate::makeDelegate<RawTimeInterface, Os::Coop::RawTime::CoopRawTime, RawTimeHandleStorage>(
        aligned_placement_new_memory, to_copy);
}
}  // namespace Os
