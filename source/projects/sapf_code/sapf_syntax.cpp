// SPDX-License-Identifier: MIT
/* sapf_syntax.cpp -- see sapf_syntax.h. */

#include "sapf_syntax.h"

#include "mxcode/core/palette.h"

#include <tree_sitter/api.h>

#include <algorithm>
#include <cctype>
#include <cstring>
#include <unordered_map>

extern "C" const TSLanguage *tree_sitter_sapf(void);

using namespace mxc;

namespace sapfc {

/* --- vocabulary ------------------------------------------------------------ */

namespace {

struct Row {
	const char *name;
	const char *help;
	bool prelude;
};

const Row kRows[] = {
#include "vocab/sapf_words.inc"
};

struct Vocab {
	std::vector<Word> words;
	std::unordered_map<std::string, size_t> index;
};

const Vocab &vocab() {
	static const Vocab *v = [] {
		Vocab *n = new Vocab;
		for (const Row &r : kRows)
			n->words.push_back(Word{r.name, r.help, r.prelude});
		std::sort(n->words.begin(), n->words.end(), [](const Word &a, const Word &b) { return a.name < b.name; });
		for (size_t i = 0; i < n->words.size(); ++i)
			n->index[n->words[i].name] = i;
		return n;
	}();
	return *v;
}

/* What ends a word in sapf's lexer (Parser.cpp). */
bool stop(char c) { return std::isspace((unsigned char)c) || (c && std::strchr(";()[]{}.`,:\"", c)); }
bool sapf_tail(char c) { return c && !stop(c); }
bool sapf_head(char c) { return sapf_tail(c) && !std::isdigit((unsigned char)c) && !std::strchr("@'\\#", c); }

/* Highlighting. `@name` goes to SapfSyntax::classify. */
const char kQuery[] = R"scm(
(comment) @comment
(string) @string
(number) @number
(each_op) @operator
(quote_symbol) @meta
(backquote_symbol) @special
[(dot_symbol) (comma_symbol)] @special
(colon_symbol) @type
["=" "\\"] @keyword
["(" ")" "[" "]" "{" "}" "#["] @bracket
(word) @name
)scm";

const CaptureRoles &capture_roles() {
	static const CaptureRoles roles = [] {
		CaptureRoles r = default_capture_roles();
		r.push_back({"name", kRoleByText});
		return r;
	}();
	return roles;
}

bool opener(const char *t) { return !std::strcmp(t, "(") || !std::strcmp(t, "[") || !std::strcmp(t, "{") || !std::strcmp(t, "#["); }
bool closer(const char *t) { return !std::strcmp(t, ")") || !std::strcmp(t, "]") || !std::strcmp(t, "}"); }
char close_of(const char *open) { return open[std::strlen(open) - 1] == '(' ? ')' : open[std::strlen(open) - 1] == '[' ? ']' : '}'; }

} // namespace

const WordChars kSapfChars{sapf_head, sapf_tail};

const std::vector<Word> &vocabulary() { return vocab().words; }

const Word *find_word(const std::string &name) {
	const Vocab &v = vocab();
	auto it = v.index.find(name);
	return it == v.index.end() ? nullptr : &v.words[it->second];
}

std::string signature(const std::string &help) {
	if (help.empty() || help[0] != '(')
		return "";
	const size_t e = help.find(')');
	return e == std::string::npos ? "" : help.substr(0, e + 1);
}

Balance balance(const std::string &code) {
	std::vector<char> want; /* closers expected, innermost last */
	const size_t n = code.size();
	for (size_t i = 0; i < n; ++i) {
		const char c = code[i];
		if (c == ';') {
			while (i < n && code[i] != '\n')
				++i;
		} else if (c == '"') {
			/* "" is a quote; \\ and one character is an escape (Parser.cpp, parseString) */
			for (++i;; ++i) {
				if (i >= n)
					return Balance::Incomplete;
				if (code[i] == '\\' && i + 1 < n && code[i + 1] == '\\') {
					i += 2;
					if (i >= n)
						return Balance::Incomplete;
				} else if (code[i] == '"') {
					if (i + 1 < n && code[i + 1] == '"')
						++i;
					else
						break;
				}
			}
		} else if (c == '(' || c == '[' || c == '{') {
			want.push_back(c == '(' ? ')' : c == '[' ? ']' : '}');
		} else if (c == ')' || c == ']' || c == '}') {
			if (want.empty() || want.back() != c)
				return Balance::Invalid;
			want.pop_back();
		}
	}
	return want.empty() ? Balance::Complete : Balance::Incomplete;
}

/* --- syntax ---------------------------------------------------------------- */

SapfSyntax::SapfSyntax() : TsSyntax(tree_sitter_sapf(), kQuery, capture_roles()) {}

int SapfSyntax::classify(int start, int end) {
	const Word *w = find_word(text().substr((size_t)start, (size_t)(end - start)));
	return !w ? RoleText : w->prelude ? RoleFunction : RoleBuiltin;
}

int SapfSyntax::indent_at(int caret, int tab) const {
	const std::string &t = text();
	caret = std::max(0, std::min(caret, (int)t.size()));
	const int line = line_of(caret);
	const int ls = line_start(line);
	const int own = std::min(line_indent(line), caret - ls);
	if (!tree())
		return own;

	struct Open {
		char close;
		int row;
		int follow; /* column of the first token after it on its row, -1 = none */
	};
	std::vector<Open> stack;
	/* Flat grammar: the root's children are the tokens. */
	const TSNode root = ts_tree_root_node(tree());
	const uint32_t n = ts_node_child_count(root);
	for (uint32_t i = 0; i < n; ++i) {
		const TSNode c = ts_node_child(root, i);
		const int a = (int)ts_node_start_byte(c), b = (int)ts_node_end_byte(c);
		if (a >= caret)
			break;
		const char *type = ts_node_type(c);
		if (b > caret) /* the caret is inside this token: a string or comment keeps its column */
			return own;
		if (!std::strcmp(type, "comment") || b == a)
			continue;
		const TSPoint p = ts_node_start_point(c);
		if (!stack.empty() && stack.back().follow < 0 && stack.back().row == (int)p.row)
			stack.back().follow = (int)p.column;
		if (opener(type))
			stack.push_back(Open{close_of(type), (int)p.row, -1});
		else if (closer(type) && !stack.empty() && stack.back().close == type[0])
			stack.pop_back();
	}
	if (stack.empty())
		return own;
	const Open &o = stack.back();
	return o.follow >= 0 ? o.follow : line_indent(o.row) + tab;
}

int SapfSyntax::reindent_at(int caret, int tab) const {
	(void)tab;
	const std::string &t = text();
	if (caret <= 0 || caret > (int)t.size() || !std::strchr(")]}", t[(size_t)caret - 1]))
		return -1;
	const int line = line_of(caret - 1);
	const int cur = line_indent(line);
	if (line_start(line) + cur != caret - 1)
		return -1; /* the closer is not the first thing on the line */
	const BracketMatch m = match_bracket(caret);
	if (!m.valid())
		return -1;
	const int want = line_indent(line_of(m.first));
	return want != cur ? want : -1;
}

EvalSpan SapfSyntax::eval_span(int caret, int sel_start, int sel_end, EvalMode mode) const {
	if (mode != EvalModeBlock || (sel_start >= 0 && sel_end > sel_start))
		return Syntax::eval_span(caret, sel_start, sel_end, mode);
	caret = std::max(0, std::min(caret, (int)text().size()));
	auto blank = [&](int l) { return line_start(l) + line_indent(l) >= line_end(l); };
	const int line = line_of(caret);
	if (blank(line))
		return Syntax::eval_span(caret, sel_start, sel_end, EvalModeLine);
	int r0 = line, r1 = line;
	while (r0 > 0 && !blank(r0 - 1))
		--r0;
	while (r1 + 1 < line_count() && !blank(r1 + 1))
		++r1;
	EvalSpan s;
	s.start = line_start(r0);
	s.end = line_end(r1);
	return s;
}

std::string SapfSyntax::word_at(int caret) const {
	if (!tree())
		return "";
	const TSNode root = ts_tree_root_node(tree());
	for (int off : {caret, caret - 1}) {
		if (off < 0 || off >= (int)text().size())
			continue;
		const TSNode n = ts_node_named_descendant_for_byte_range(root, (uint32_t)off, (uint32_t)off + 1);
		if (ts_node_is_null(n) || std::strcmp(ts_node_type(n), "word") != 0)
			continue;
		const uint32_t a = ts_node_start_byte(n), b = ts_node_end_byte(n);
		return text().substr(a, b - a);
	}
	return "";
}

} // namespace sapfc
