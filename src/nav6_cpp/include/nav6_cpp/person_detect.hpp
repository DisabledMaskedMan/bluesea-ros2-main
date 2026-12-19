#pragma once

#include <functional>
#include <string>

namespace nav6_cpp {

// Register transitions notify after verified writes; task-end resets are
// independent of register control. A nonfinite distance means unavailable.
using PersonDetectNotifier = std::function<void(bool, const std::string &, double)>;

}
