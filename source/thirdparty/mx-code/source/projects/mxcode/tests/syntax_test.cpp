// SPDX-License-Identifier: MIT
/* syntax_test.cpp -- Syntax defaults (no grammar), leading_ws, dedent. */

#include "test.h"

#include "mxcode/core/palette.h"
#include "mxcode/syntax/syntax.h"

using namespace mxc;
using std::string;

TEST(syntax_lines) {
	Syntax s;
	CHECK_EQ(s.line_count(), 1);
	s.update("ab\n  cd\n", 1);
	CHECK_EQ(s.line_count(), 3);
	CHECK_EQ(s.line_start(1), 3);
	CHECK_EQ(s.line_end(1), 7);
	CHECK_EQ(s.line_end(2), 8);
	CHECK_EQ(s.line_of(0), 0);
	CHECK_EQ(s.line_of(3), 1);
	CHECK_EQ(s.line_of(8), 2);
	CHECK_EQ(s.line_indent(1), 2);
	s.update("changed", 1); /* same revision: ignored */
	CHECK_EQ(s.text(), string("ab\n  cd\n"));
}

TEST(syntax_default_tokens) {
	Syntax s;
	s.update("abc\n\nde", 1);
	CHECK_EQ((int)s.tokens(0).size(), 1);
	CHECK_EQ(s.tokens(0)[0].length, 3);
	CHECK_EQ(s.tokens(0)[0].role, (int)RoleText);
	CHECK(s.tokens(1).empty());
	CHECK(s.tokens(9).empty());
	CHECK(!s.match_bracket(0).valid());
	CHECK(s.errors().empty());
}

TEST(syntax_default_indent) {
	Syntax s;
	s.update("  ab\n\tx", 1);
	CHECK_EQ(s.indent_at(4, 4), 2);
	CHECK_EQ(s.indent_at(1, 4), 1); /* caret inside the indentation */
	CHECK_EQ(s.indent_at(7, 4), 1);
	CHECK(s.reindent_trigger(')') && s.reindent_trigger('}') && !s.reindent_trigger(':'));
	CHECK_EQ(s.reindent_at(2, 4), -1);
	CHECK_EQ(s.reindent_leaving(0, 4), -1);
}

TEST(syntax_default_eval_span) {
	Syntax s;
	s.update("one\n   \nthree", 1);
	EvalSpan e = s.eval_span(1, 1, 1, EvalModeBlock);
	CHECK_EQ(e.start, 0);
	CHECK_EQ(e.end, 3);
	CHECK(!s.eval_span(5, 5, 5, EvalModeLine).has_value()); /* blank line */
	e = s.eval_span(0, 4, 99, EvalModeDocument); /* selection wins, clamped */
	CHECK_EQ(e.start, 4);
	CHECK_EQ(e.end, 13);
	e = s.eval_span(0, 0, 0, EvalModeDocument);
	CHECK_EQ(e.start, 0);
	CHECK_EQ(e.end, 13);
	Syntax empty;
	empty.update("", 1);
	CHECK(!empty.eval_span(0, 0, 0, EvalModeDocument).has_value());
}

TEST(syntax_leading_ws_dedent) {
	CHECK_EQ(leading_ws("  \tx "), 3);
	CHECK_EQ(leading_ws(""), 0);
	CHECK_EQ(dedent("    a\n      b\n\n    c"), string("a\n  b\n\nc"));
	CHECK_EQ(dedent("a\n  b"), string("a\n  b"));
	CHECK_EQ(dedent("  x\n"), string("x\n"));
	CHECK_EQ(dedent("   \n  y"), string(" \ny")); /* blank lines do not count, are trimmed as far as they go */
}
