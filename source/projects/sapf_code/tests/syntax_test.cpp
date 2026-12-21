// SPDX-License-Identifier: MIT
/* syntax_test.cpp -- SapfSyntax and the vocabulary. */

#include "test.h"

#include "sapf_syntax.h"

#include "mxcode/core/palette.h"

using namespace sapfc;
using namespace mxc;

static int role_at(SapfSyntax &s, int line, int col) {
	for (const Token &t : s.tokens(line))
		if (col >= t.col && col < t.col + t.length)
			return t.role;
	return -1;
}

/* Role of the first occurrence of `needle` on line 0. */
static int role_of(SapfSyntax &s, const std::string &needle) {
	const size_t k = s.text().find(needle);
	return k == std::string::npos ? -2 : role_at(s, 0, (int)k);
}

static SapfSyntax &with(SapfSyntax &s, const std::string &text) {
	static int rev = 0;
	s.update(text, ++rev);
	return s;
}

static std::string span_text(const SapfSyntax &s, EvalSpan sp) {
	return sp.has_value() ? s.text().substr((size_t)sp.start, (size_t)(sp.end - sp.start)) : "<none>";
}

/* --- vocabulary ------------------------------------------------------------ */

TEST(vocabulary_builtins_and_prelude) {
	const Word *w = find_word("sinosc");
	CHECK(w != nullptr);
	CHECK(!w->prelude);
	CHECK_EQ(signature(w->help), std::string("(freq phase --> out)"));
	CHECK(find_word("adc") != nullptr); /* defined by sapf~'s backend */
	const Word *p = find_word("+-");
	CHECK(p != nullptr && p->prelude);
	CHECK(find_word("no-such-word") == nullptr);
	CHECK_EQ(signature("no parens"), std::string(""));
	const std::vector<Word> &v = vocabulary();
	CHECK(v.size() > 1000);
	bool sorted = true;
	for (size_t i = 1; i < v.size(); ++i)
		sorted = sorted && v[i - 1].name < v[i].name;
	CHECK(sorted);
}

TEST(word_chars) {
	CHECK(kSapfChars.head('a') && kSapfChars.head('+') && kSapfChars.head('-'));
	CHECK(!kSapfChars.head('1') && !kSapfChars.head('@') && !kSapfChars.head('\''));
	CHECK(kSapfChars.tail('1') && kSapfChars.tail('?'));
	CHECK(!kSapfChars.tail(' ') && !kSapfChars.tail('.') && !kSapfChars.tail('[') && !kSapfChars.tail(':'));
}

/* --- highlighting ---------------------------------------------------------- */

TEST(highlight_roles) {
	SapfSyntax s;
	with(s, "440 0 sinosc .3 * +- myname 'sym `ref \"str\" @ = \\ [1 2] ; note");
	CHECK_EQ(role_of(s, "440"), RoleNumber);
	CHECK_EQ(role_of(s, "sinosc"), RoleBuiltin);
	CHECK_EQ(role_of(s, "*"), RoleBuiltin);
	CHECK_EQ(role_of(s, "+-"), RoleFunction); /* from the prelude */
	CHECK_EQ(role_of(s, "myname"), RoleText);
	CHECK_EQ(role_of(s, "'sym"), RoleMeta);
	CHECK_EQ(role_of(s, "`ref"), RoleSpecial);
	CHECK_EQ(role_of(s, "\"str\""), RoleString);
	CHECK_EQ(role_of(s, "@"), RoleOperator);
	CHECK_EQ(role_of(s, "="), RoleKeyword);
	CHECK_EQ(role_of(s, "["), RoleBracket);
	CHECK_EQ(role_of(s, "; note"), RoleComment);
	CHECK(s.errors().empty());
}

TEST(word_at) {
	SapfSyntax s;
	with(s, "440 0 sinosc play");
	CHECK_EQ(s.word_at(8), std::string("sinosc"));
	CHECK_EQ(s.word_at(12), std::string("sinosc")); /* just after it */
	CHECK_EQ(s.word_at(1), std::string(""));        /* a number */
}

/* --- brackets and indentation ---------------------------------------------- */

TEST(match_bracket) {
	SapfSyntax s;
	with(s, "[1 [2 3] 4] \"[\"");
	const BracketMatch m = s.match_bracket(0);
	CHECK(m.valid());
	CHECK_EQ(m.second, 10);
	CHECK(!s.match_bracket(13).valid()); /* inside a string */
}

TEST(indent) {
	SapfSyntax s;
	with(s, "[1 2\n");
	CHECK_EQ(s.indent_at(4, 4), 1); /* aligned after the opener */
	with(s, "{\n");
	CHECK_EQ(s.indent_at(1, 4), 4);
	with(s, "#[\n");
	CHECK_EQ(s.indent_at(2, 4), 4);
	with(s, "  [1 2] 3\n");
	CHECK_EQ(s.indent_at(9, 4), 2); /* balanced: keep */
	with(s, "[ ; [ in a comment\n");
	CHECK_EQ(s.indent_at(18, 4), 4);
	with(s, "{\n    1\n    }");
	CHECK_EQ(s.reindent_at((int)s.text().size(), 4), 0);
}

/* --- evaluation ------------------------------------------------------------ */

TEST(eval_block_is_paragraph) {
	SapfSyntax s;
	with(s, "1 2 +\n\n[100 200]\n  0 sinosc\n  play\n\n3");
	const int caret = (int)s.text().find("sinosc");
	CHECK_EQ(span_text(s, s.eval_span(caret, -1, -1, EvalModeBlock)), std::string("[100 200]\n  0 sinosc\n  play"));
	CHECK_EQ(span_text(s, s.eval_span(caret, -1, -1, EvalModeLine)), std::string("  0 sinosc"));
	CHECK_EQ(span_text(s, s.eval_span(0, -1, -1, EvalModeBlock)), std::string("1 2 +"));
	const int sel = (int)s.text().find("200");
	CHECK_EQ(span_text(s, s.eval_span(sel, sel, sel + 3, EvalModeBlock)), std::string("200"));
}

/* --- balance (sapf_repl's Return) ------------------------------------------ */

TEST(balance_table) {
	struct Row {
		const char *code;
		Balance want;
	};
	const Row rows[] = {
		{"", Balance::Complete},
		{"1 2 +", Balance::Complete},
		{"[1 2", Balance::Incomplete},
		{"#[1 2", Balance::Incomplete},
		{"#[1 2]", Balance::Complete},
		{"{ [ ( ) ] }", Balance::Complete},
		{"\\x [x", Balance::Incomplete},
		{"1 ]", Balance::Invalid},
		{"[1 )", Balance::Invalid},
		{"\"[\" 1", Balance::Complete},        /* a bracket in a string */
		{"[1 ; ] in a comment", Balance::Incomplete},
		{"[1 ; ]\n]", Balance::Complete},
		{"\"open", Balance::Incomplete},
		{"\"a \"\" b\" [", Balance::Incomplete}, /* "" inside a string */
		{"\"a\\\\\"\" 1", Balance::Complete},  /* \\" escapes the quote */
		{"\"a\\\\", Balance::Incomplete},
	};
	for (const Row &r : rows)
		CHECK_EQ((int)balance(r.code), (int)r.want);
}
