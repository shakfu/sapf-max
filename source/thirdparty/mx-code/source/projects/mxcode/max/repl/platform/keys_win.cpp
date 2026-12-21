// SPDX-License-Identifier: MIT
/* keys_win.cpp -- see keys.h. Not implemented on Windows: Ctrl+C cannot stop a run. */

#include "mxcode/max/repl/platform/keys.h"

namespace mxc {
namespace repl {

void InterruptMonitor::start(std::function<void()> on_press) { stop(); }

void InterruptMonitor::stop() {
	mRun = false;
	if (mThread.joinable())
		mThread.join();
}

} // namespace repl
} // namespace mxc
