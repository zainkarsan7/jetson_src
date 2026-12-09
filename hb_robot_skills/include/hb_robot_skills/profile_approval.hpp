#pragma once
#include <optional>
namespace hb_robot_skills {
// Caller holds the approval mutex. Early/duplicate requests are never queued.
struct ProfileApproval {
  bool pending = false;
  std::optional<bool> decision;
  void present() { decision.reset(); pending = true; }
  bool request(bool approve) {
    if (!pending) return false;
    decision = approve; pending = false; return true;
  }
  void clear() { pending = false; decision.reset(); }
};
}
