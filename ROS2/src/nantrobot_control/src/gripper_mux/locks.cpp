#include "gripper_mux.hpp"

namespace nantrobot_control {

bool Lock::engaged(Clock::time_point now) const {
  const bool expired = timeout.count() > 0 && (!received_at || now - *received_at > timeout);
  return expired || value;
}

// Like twist_mux, a lock only blocks sources below its priority.
const Lock *GripperMux::blocking_lock(const Source &source) const {
  const auto now = Clock::now();
  for (const auto &lock : locks)
    if (lock->priority > source.priority && lock->engaged(now))
      return lock.get();
  return nullptr;
}

void GripperMux::receive_lock(Lock &lock, bool value) {
  lock.value = value;
  lock.received_at = Clock::now();
  check_locks();
}

void GripperMux::check_locks() {
  for (const auto &forward : forwards)
    if (const auto *lock = blocking_lock(*forward->source))
      stop(*forward, RotateGripper::Result::LOCKED, "Lock " + lock->name + " engaged");
}

} // namespace nantrobot_control
