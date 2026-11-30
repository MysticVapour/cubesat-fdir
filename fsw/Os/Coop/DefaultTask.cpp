#include "Os/Coop/Task.hpp"
#include "Os/Delegate.hpp"
#include "Os/Task.hpp"
namespace Os {
TaskInterface* TaskInterface::getDelegate(TaskHandleStorage& aligned_new_memory) {
    return Os::Delegate::makeDelegate<TaskInterface, Os::Coop::Task::CoopTask>(aligned_new_memory);
}
}  // namespace Os
