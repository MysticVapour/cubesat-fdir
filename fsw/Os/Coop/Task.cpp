#include "Os/Coop/Task.hpp"
#include "Fw/Types/Assert.hpp"
namespace Os {
namespace Coop {
namespace Task {
void CoopTask::onStart() {}
Os::TaskInterface::Status CoopTask::join() { return Os::TaskInterface::Status::OP_OK; }
void CoopTask::suspend(Os::TaskInterface::SuspensionType) {}
void CoopTask::resume() {}
Os::TaskHandle* CoopTask::getHandle() { return &this->m_handle; }
// Nothing to do: the Os::Task wrapper registers itself with the TaskRegistry
// (our Scheduler), which then invokes the routine cooperatively.
Os::TaskInterface::Status CoopTask::start(const Os::TaskInterface::Arguments&) {
    return Os::TaskInterface::Status::OP_OK;
}
bool CoopTask::isCooperative() { return true; }
Os::TaskInterface::Status CoopTask::_delay(const Fw::TimeInterval&) {
    // A cooperative task must never block; reaching here is a design error.
    FW_ASSERT(false);
    return Os::TaskInterface::Status::UNKNOWN_ERROR;
}
}  // namespace Task
}  // namespace Coop
}  // namespace Os
