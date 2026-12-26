// SPDX-License-Identifier: MIT
/* buttons_test.cpp -- place_buttons, button_at. */

#include "test.h"

#include "mxcode/core/buttons.h"

using namespace mxc;

static const std::vector<Action> kActions = {{1, "Save", true}, {2, "Load", false}, {3, "\xc3\xa9", true}};

TEST(buttons_place) {
	const std::vector<Button> b = place_buttons(kActions, 6, 200, 10, 5, 4);
	CHECK_EQ(b.size(), (size_t)3);
	CHECK_EQ(b[0].x, 6.0);
	CHECK_EQ(b[0].w, 50.0);
	CHECK_EQ(b[1].x, 60.0);
	CHECK_EQ(b[2].x, 114.0);
	CHECK_EQ(b[2].w, 20.0); /* two bytes, one cell */
}

TEST(buttons_narrow) {
	CHECK_EQ(place_buttons(kActions, 6, 110, 10, 5, 4).size(), (size_t)2); /* the second ends at 110 */
	CHECK_EQ(place_buttons(kActions, 6, 109, 10, 5, 4).size(), (size_t)1);
	CHECK(place_buttons(kActions, 6, 20, 10, 5, 4).empty());
	CHECK(place_buttons({}, 6, 200, 10, 5, 4).empty());
}

TEST(buttons_hit) {
	const std::vector<Button> b = place_buttons(kActions, 6, 200, 10, 5, 4);
	CHECK_EQ(button_at(b, 5.9), 0);
	CHECK_EQ(button_at(b, 6), 1);
	CHECK_EQ(button_at(b, 55.9), 1);
	CHECK_EQ(button_at(b, 56), 0); /* gap */
	CHECK_EQ(button_at(b, 70), 0); /* disabled */
	CHECK_EQ(button_at(b, 114), 3);
	CHECK_EQ(button_at(b, 500), 0);
}
