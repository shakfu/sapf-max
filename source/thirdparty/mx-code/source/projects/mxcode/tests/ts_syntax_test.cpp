// SPDX-License-Identifier: MIT
/* ts_syntax_test.cpp -- TsSyntax over tests/grammar (tree-sitter-mini). */

#include "test.h"

#include "mxcode/core/palette.h"
#include "mxcode/syntax/ts_syntax.h"

#include <tree_sitter/api.h>

#include <cstdlib>
#include <cstring>

extern "C" const struct TSLanguage *tree_sitter_mini(void);

using namespace mxc;
using std::string;

static const char kQuery[] = R"scm(
(identifier) @function
((identifier) @type (#match? @type "^[A-Z]"))
((identifier) @keyword (#any-of? @keyword "if" "let"))
((identifier) @special (#eq? @special "self"))
(number) @number
(string) @string
(escape) @escape
(comment) @comment
["(" ")" "[" "]" "{" "}" "@("] @bracket
)scm";

/* "role:text" per token, '|'-separated. */
static string show_tokens(TsSyntax &s, int line) {
	string o;
	const int ls = s.line_start(line);
	for (const Token &t : s.tokens(line)) {
		if (!o.empty())
			o += '|';
		o += string(role_name(t.role)) + ":" + s.text().substr((size_t)(ls + t.col), (size_t)t.length);
	}
	return o;
}

/* The C API alone, without TsSyntax: tells a library failure from ours. */
TEST(ts_raw_query_matches) {
	const char *src = "(a 7 b)";
	TSParser *parser = ts_parser_new();
	CHECK(ts_parser_set_language(parser, tree_sitter_mini()));
	TSTree *tree = ts_parser_parse_string(parser, nullptr, src, (uint32_t)std::strlen(src));
	const TSNode root = ts_tree_root_node(tree);
	char *sexp = ts_node_string(root);
	CHECK_EQ(string(sexp), string("(source_file (list (identifier) (number) (identifier)))"));
	std::free(sexp);

	const char *q = "(identifier) @x";
	uint32_t err_offset = 0;
	TSQueryError err = TSQueryErrorNone;
	TSQuery *query = ts_query_new(tree_sitter_mini(), q, (uint32_t)std::strlen(q), &err_offset, &err);
	CHECK(query != nullptr);
	CHECK_EQ(ts_query_pattern_count(query), 1u);
	CHECK_EQ(ts_query_capture_count(query), 1u);
	auto count = [&](bool ranged) {
		TSQueryCursor *c = ts_query_cursor_new();
		if (ranged)
			ts_query_cursor_set_byte_range(c, 0, (uint32_t)std::strlen(src));
		ts_query_cursor_exec(c, query, root);
		int n = 0;
		TSQueryMatch m;
		while (ts_query_cursor_next_match(c, &m))
			++n;
		ts_query_cursor_delete(c);
		return n;
	};
	CHECK_EQ(count(false), 2);
	CHECK_EQ(count(true), 2);
	ts_query_delete(query);
	ts_tree_delete(tree);
	ts_parser_delete(parser);
}

TEST(ts_query_compiles) {
	TsSyntax s(tree_sitter_mini(), kQuery);
	CHECK_EQ(s.query_error(), 0);
	TsSyntax bad(tree_sitter_mini(), "(no_such_node) @x");
	CHECK(bad.query_error() > 0);
	bad.update("a", 1);
	CHECK_EQ(show_tokens(bad, 0), string("text:a")); /* unhighlighted, still covered */
	TsSyntax none(tree_sitter_mini(), nullptr);
	none.update("(a)", 1);
	CHECK_EQ(show_tokens(none, 0), string("text:(a)"));
}

TEST(ts_tokens_and_predicates) {
	TsSyntax s(tree_sitter_mini(), kQuery);
	s.update("(let Foo self 42) # c\n\"a\\nb\"", 1);
	CHECK_EQ(show_tokens(s, 0), string("bracket:(|keyword:let|text: |type:Foo|text: |special:self|text: |number:42|"
									   "bracket:)|text: |comment:# c"));
	/* the smaller node wins: escape inside string */
	CHECK_EQ(show_tokens(s, 1), string("string:\"a|escape:\\n|string:b\""));
	CHECK(s.tokens(5).empty());
}

TEST(ts_capture_roles) {
	CaptureRoles roles{{"function", RoleBuiltin}};
	TsSyntax s(tree_sitter_mini(), "(identifier) @function (number) @unknown", roles);
	s.update("x 1", 1);
	CHECK_EQ(show_tokens(s, 0), string("builtin:x|text: 1"));
	CHECK(default_capture_roles().front().first == "default");
}

/* Identifiers in a vocabulary read as builtins, the rest as text. */
class VocabSyntax : public TsSyntax {
  public:
	VocabSyntax() : TsSyntax(tree_sitter_mini(), "(identifier) @name (number) @number", roles()) {}

  protected:
	int classify(int start, int end) override {
		return text().substr((size_t)start, (size_t)(end - start)) == "dup" ? RoleBuiltin : RoleText;
	}

  private:
	static CaptureRoles roles() { return {{"name", kRoleByText}, {"number", RoleNumber}}; }
};

TEST(ts_classify) {
	VocabSyntax s;
	s.update("dup x 1", 1);
	CHECK_EQ(show_tokens(s, 0), string("builtin:dup|text: x |number:1"));
}

TEST(ts_incremental) {
	TsSyntax s(tree_sitter_mini(), kQuery);
	s.update("(a b)", 1);
	CHECK_EQ(s.parses(), 1);
	s.update("(a b)", 1);
	CHECK_EQ(s.parses(), 1); /* same revision */
	s.update("(a b)", 2);
	CHECK_EQ(s.parses(), 1); /* same text */
	s.update("(a 7 b)", 3);
	CHECK_EQ(s.parses(), 2);
	CHECK_EQ(show_tokens(s, 0), string("bracket:(|function:a|text: |number:7|text: |function:b|bracket:)"));
	s.update("x\n(a 7 b)\n", 4);
	CHECK_EQ(s.line_count(), 3);
	CHECK_EQ(show_tokens(s, 1), string("bracket:(|function:a|text: |number:7|text: |function:b|bracket:)"));
	CHECK(!s.has_error());
}

TEST(ts_brackets) {
	TsSyntax s(tree_sitter_mini(), kQuery);
	const string t = "(a [b {c}] \"(\" # )\n)";
	s.update(t, 1);
	BracketMatch m = s.match_bracket(0); /* opener after the caret */
	CHECK(m.valid());
	CHECK_EQ(m.first, 0);
	CHECK_EQ(m.second, (int)t.size() - 1);
	m = s.match_bracket((int)t.size()); /* closer before the caret */
	CHECK_EQ(m.first, 0);
	m = s.match_bracket(3);
	CHECK_EQ(m.first, 3);
	CHECK_EQ(m.second, 9);
	m = s.match_bracket(6);
	CHECK_EQ(m.first, 6);
	CHECK_EQ(m.second, 8);
	CHECK(!s.match_bracket(12).valid()); /* "(" inside a string */
	CHECK(!s.match_bracket(2).valid());  /* no bracket at the caret */
}

/* Multi-byte openers: `@(` stands for '(' by its last byte. */
class CallSyntax : public TsSyntax {
  public:
	CallSyntax() : TsSyntax(tree_sitter_mini(), kQuery) {}

  protected:
	char bracket_char(const char *type) const override {
		return !std::strcmp(type, "@(") ? '(' : TsSyntax::bracket_char(type);
	}
};

TEST(ts_bracket_char_hook) {
	TsSyntax plain(tree_sitter_mini(), kQuery);
	plain.update("@(a)", 1);
	CHECK(!plain.match_bracket(1).valid());
	CallSyntax s;
	s.update("@(a)", 1);
	const BracketMatch m = s.match_bracket(1);
	CHECK(m.valid());
	CHECK_EQ(m.first, 1);
	CHECK_EQ(m.second, 3);
	CHECK_EQ(s.match_bracket(4).first, 1);
}

TEST(ts_eval_block) {
	TsSyntax s(tree_sitter_mini(), kQuery);
	const string t = "# head\n(a\n b) (c)\n\nd e\n";
	s.update(t, 1);
	EvalSpan e = s.eval_span(9, 9, 9, EvalModeBlock); /* inside the two-line list */
	CHECK_EQ(e.start, 7);
	CHECK_EQ(e.end, 17); /* through `(c)`, which shares the row */
	e = s.eval_span(20, 20, 20, EvalModeBlock);
	CHECK_EQ(t.substr((size_t)e.start, (size_t)(e.end - e.start)), string("d e"));
	e = s.eval_span(2, 2, 2, EvalModeBlock); /* comment only: the line */
	CHECK_EQ(t.substr((size_t)e.start, (size_t)(e.end - e.start)), string("# head"));
	CHECK(!s.eval_span(18, 18, 18, EvalModeBlock).has_value()); /* blank line */
	e = s.eval_span(9, 9, 9, EvalModeLine);
	CHECK_EQ(t.substr((size_t)e.start, (size_t)(e.end - e.start)), string("(a"));
	e = s.eval_span(9, 1, 3, EvalModeBlock);
	CHECK_EQ(e.start, 1);
	CHECK_EQ(e.end, 3);
}

TEST(ts_errors) {
	TsSyntax s(tree_sitter_mini(), kQuery);
	s.update("(a b", 1);
	CHECK(s.has_error());
	const std::vector<Mark> m = s.errors();
	CHECK_EQ((int)m.size(), 1);
	CHECK_EQ(m[0].role, (int)RoleError);
	CHECK_EQ(m[0].message, string("missing )"));
	CHECK_EQ(m[0].start, 4);
	s.update("(a b)", 2);
	CHECK(s.errors().empty());
	s.update("a ) b", 3);
	const std::vector<Mark> e = s.errors();
	CHECK_EQ((int)e.size(), 1);
	CHECK_EQ(e[0].message, string("syntax error"));
}

TEST(ts_set_language) {
	TsSyntax s(tree_sitter_mini(), kQuery);
	s.update("(a)", 1);
	CHECK_EQ(s.parses(), 1);
	s.set_language(tree_sitter_mini(), "(number) @number");
	s.update("(a)", 1); /* reparses from scratch, same text and revision */
	CHECK_EQ(s.parses(), 2);
	CHECK_EQ(show_tokens(s, 0), string("text:(a)"));
}
