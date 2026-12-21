// SPDX-License-Identifier: MIT
/* palette.h -- color themes: 23 roles per theme, RGBA doubles 0..1. The four
 * syntax slots RoleType, RoleMeta, RoleEscape and RoleSpecial mean different
 * things per language; an adapter names their color attributes. */

#pragma once

#include <string>
#include <vector>

namespace mxc {

enum Role {
	RoleBg,
	RoleText,
	RoleSel,
	RoleCaret,
	RoleCurline,
	RoleKeyword,
	RoleBuiltin,
	RoleFunction,
	RoleType,    /* py class, csound variable, joy combinator */
	RoleMeta,    /* py decorator, chuck/csound directive, joy constant */
	RoleString,
	RoleEscape,  /* string escape; joy char */
	RoleNumber,
	RoleSpecial, /* py self, csound pfield, joy special */
	RoleComment,
	RoleBracket,
	RoleOperator,
	RoleMatch,
	RoleBlink,
	RoleBar,
	RoleBarHighlight,
	RoleError,
	RoleWarning,
	RoleCount
};

struct Color {
	double r = 0, g = 0, b = 0, a = 1;
};

struct Theme {
	std::string name;
	std::vector<std::string> aliases;
	Color colors[RoleCount];
	const Color &operator[](int role) const { return colors[role]; }
};

int theme_count();
const Theme &theme_at(int i);                 /* `i` clamped */
const Theme *theme_find(const std::string &name); /* case, ' ', '-', '_' ignored; null if unknown */
int role_count();
const char *role_name(int i); /* "bg", "text", ...; "" out of range */

} // namespace mxc
