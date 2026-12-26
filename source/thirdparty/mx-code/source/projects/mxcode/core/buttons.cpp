// SPDX-License-Identifier: MIT
#include "mxcode/core/buttons.h"

#include "mxcode/core/editor.h"

namespace mxc {

std::vector<Button> place_buttons(const std::vector<Action> &actions, double left, double right, double cw, double pad,
								  double gap) {
	std::vector<Button> out;
	for (const Action &a : actions) {
		int cells = 0;
		for (int p = 0; p < (int)a.label.size(); p = utf8_next(a.label, p))
			++cells;
		const double w = cells * cw + 2 * pad;
		if (left + w > right)
			break;
		out.push_back(Button{a, left, w});
		left += w + gap;
	}
	return out;
}

int button_at(const std::vector<Button> &buttons, double x) {
	for (const Button &b : buttons)
		if (x >= b.x && x < b.x + b.w)
			return b.action.enabled ? b.action.id : 0;
	return 0;
}

} // namespace mxc
