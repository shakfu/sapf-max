// SPDX-License-Identifier: MIT
/* chars.h -- which bytes form a name, per language. ASCII only. */

#pragma once

namespace mxc {

struct WordChars {
	bool (*head)(char); /* may start a name */
	bool (*tail)(char); /* may continue a name */
};

inline bool ident_head(char c) { return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_'; }
inline bool ident_tail(char c) { return ident_head(c) || (c >= '0' && c <= '9'); }

/* [A-Za-z_][A-Za-z0-9_]*: Python, ChucK, Csound. */
constexpr WordChars kIdentChars{ident_head, ident_tail};

} // namespace mxc
