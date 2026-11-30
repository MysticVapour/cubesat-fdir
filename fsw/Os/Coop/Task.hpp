// Cooperative (thread-less) Os::Task implementation.
// start() does not create a thread: the routine is run one slice at a time by
// Os::Coop::Scheduler from the main thread. With isCooperative() == true, F Prime's
// ActiveComponentBase uses its non-blocking state machine as the task routine
// (see Fw/Comp/ActiveComponentBase.cpp), so stock active components run unmodified.
#ifndef OS_COOP_TASK_HPP
#define OS_COOP_TASK_HPP
#include "Os/Task.hpp"
namespace Os {
namespace Coop {
namespace Task {
class CoopTaskHandle : public TaskHandle {};
class CoopTask : public TaskInterface {
  public:
    CoopTask() = default;
    ~CoopTask() override = default;
    void onStart() override;
    Status join() override;
    void suspend(SuspensionType suspensionType) override;
    void resume() override;
    Status _delay(const Fw::TimeInterval& interval) override;
    TaskHandle* getHandle() override;
    bool isCooperative() override;
    Status start(const Arguments& arguments) override;
  private:
    CoopTaskHandle m_handle;
};
}  // namespace Task
}  // namespace Coop
}  // namespace Os
#endif
