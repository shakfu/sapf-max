// SPDX-License-Identifier: MIT
/* buttons.h -- a row of title bar buttons: placement and hit test. Pixels. */

#pragma once

#include <string>
#include <vector>

namespace mxc {

struct Action {
	int id = 0; /* not 0 */
	std::string label;
	bool enabled = true;
};

struct Button {
	Action action;
	double x = 0, w = 0;
};

/* Left to right from `left`. A button that would pass `right` is left out, with
 * those after it. `cw`: cell width, `pad`: inset of the label, `gap`: between buttons. */
std::vector<Button> place_buttons(const std::vector<Action> &actions, double left, double right, double cw, double pad,
								  double gap);

/* The enabled button at `x`: its action's id, or 0. */
int button_at(const std::vector<Button> &buttons, double x);

} // namespace mxc
