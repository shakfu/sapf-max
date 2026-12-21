// SPDX-License-Identifier: MIT
/* filedialog.h -- modal file panels. Main thread. Return a path or "".
 * filedialog.mm (macOS), filedialog_win.cpp (Windows). */

#pragma once

#include <string>

namespace mxc {

/* `ext` without the dot restricts the panel; "" = any file. "" when cancelled. */
std::string save_dialog(const std::string &default_name, const std::string &ext);
std::string open_dialog(); /* any file */

} // namespace mxc
