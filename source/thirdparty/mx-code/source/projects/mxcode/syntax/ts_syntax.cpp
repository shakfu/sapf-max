// SPDX-License-Identifier: MIT
/* ts_syntax.cpp -- see ts_syntax.h. */

#include "mxcode/syntax/ts_syntax.h"

#include "mxcode/core/palette.h"

#include <tree_sitter/api.h>

#include <algorithm>
#include <cstring>
#include <regex>

namespace mxc {

const CaptureRoles &default_capture_roles() {
	static const CaptureRoles roles = [] {
		CaptureRoles r{{"default", RoleText}};
		for (int i = 0; i < RoleCount; ++i)
			r.emplace_back(role_name(i), i);
		return r;
	}();
	return roles;
}

/* --- query and predicates (#match?, #eq?, #any-of?): the C library leaves them to us -- */

struct TsSyntax::Predicate {
	enum Op { Eq, Match, AnyOf } op;
	uint32_t capture;
	std::string value;
	std::regex re;
	std::vector<std::string> set;
};

void TsSyntax::free_query() {
	if (mQuery)
		ts_query_delete(mQuery);
	mQuery = nullptr;
	mQueryError = 0;
	mCaptureRole.clear();
	mPredicates.clear();
}

void TsSyntax::build_query(const char *query, const CaptureRoles &roles) {
	free_query();
	if (!query || !mLanguage)
		return;
	uint32_t err_offset = 0;
	TSQueryError err = TSQueryErrorNone;
	mQuery = ts_query_new(mLanguage, query, (uint32_t)std::strlen(query), &err_offset, &err);
	if (!mQuery) {
		mQueryError = (int)err_offset + 1;
		return;
	}

	const uint32_t ncap = ts_query_capture_count(mQuery);
	mCaptureRole.assign(ncap, -1);
	for (uint32_t i = 0; i < ncap; ++i) {
		/* Two statements: argument evaluation order is unspecified, and MSVC
		 * read `len` before the call set it. */
		uint32_t len = 0;
		const char *name = ts_query_capture_name_for_id(mQuery, i, &len);
		const std::string cap(name, len);
		for (const auto &r : roles)
			if (r.first == cap)
				mCaptureRole[i] = r.second;
	}

	const uint32_t npat = ts_query_pattern_count(mQuery);
	mPredicates.resize(npat);
	for (uint32_t p = 0; p < npat; ++p) {
		uint32_t nsteps = 0;
		const TSQueryPredicateStep *steps = ts_query_predicates_for_pattern(mQuery, p, &nsteps);
		uint32_t i = 0;
		while (i < nsteps) {
			uint32_t j = i;
			while (j < nsteps && steps[j].type != TSQueryPredicateStepTypeDone)
				++j;
			/* steps[i] = operator, steps[i+1] = capture, then string arguments */
			if (j - i >= 3 && steps[i].type == TSQueryPredicateStepTypeString &&
				steps[i + 1].type == TSQueryPredicateStepTypeCapture) {
				uint32_t len = 0;
				const char *op_name = ts_query_string_value_for_id(mQuery, steps[i].value_id, &len);
				const std::string op(op_name, len);
				Predicate pr;
				pr.capture = steps[i + 1].value_id;
				for (uint32_t k = i + 2; k < j; ++k) {
					const char *s = ts_query_string_value_for_id(mQuery, steps[k].value_id, &len);
					pr.set.emplace_back(s, len);
				}
				if (op == "eq?") {
					pr.op = Predicate::Eq;
					pr.value = pr.set[0];
				} else if (op == "match?") {
					pr.op = Predicate::Match;
					pr.re = std::regex(pr.set[0]);
				} else {
					pr.op = Predicate::AnyOf;
				}
				mPredicates[p].push_back(std::move(pr));
			}
			i = j + 1;
		}
	}
}

bool TsSyntax::predicates_hold(unsigned pattern, const void *m) const {
	const TSQueryMatch *match = (const TSQueryMatch *)m;
	for (const Predicate &pr : mPredicates[pattern]) {
		const TSQueryCapture *cap = nullptr;
		for (uint16_t k = 0; k < match->capture_count; ++k)
			if (match->captures[k].index == pr.capture)
				cap = &match->captures[k];
		if (!cap)
			return false;
		const uint32_t a = ts_node_start_byte(cap->node), b = ts_node_end_byte(cap->node);
		const std::string s = mText.substr(a, b - a);
		bool ok = false;
		switch (pr.op) {
		case Predicate::Eq:
			ok = s == pr.value;
			break;
		case Predicate::Match:
			ok = std::regex_search(s, pr.re);
			break;
		case Predicate::AnyOf:
			ok = std::find(pr.set.begin(), pr.set.end(), s) != pr.set.end();
			break;
		}
		if (!ok)
			return false;
	}
	return true;
}

/* --- lifecycle and parsing ----------------------------------------------- */

TsSyntax::TsSyntax(const TSLanguage *lang, const char *query, const CaptureRoles &roles) {
	mParser = ts_parser_new();
	mCursor = ts_query_cursor_new();
	set_language(lang, query, roles);
}

TsSyntax::~TsSyntax() {
	if (mTree)
		ts_tree_delete(mTree);
	free_query();
	ts_query_cursor_delete(mCursor);
	ts_parser_delete(mParser);
}

void TsSyntax::set_language(const TSLanguage *lang, const char *query, const CaptureRoles &roles) {
	mLanguage = lang;
	ts_parser_set_language(mParser, lang);
	build_query(query, roles);
	if (mTree)
		ts_tree_delete(mTree);
	mTree = nullptr;
	mRevision = -1;
	mLineTokens.clear();
	mLineValid.clear();
}

static TSPoint point_of(const std::vector<int> &starts, int offset) {
	auto it = std::upper_bound(starts.begin(), starts.end(), offset);
	const int row = (int)(it - starts.begin()) - 1;
	return TSPoint{(uint32_t)row, (uint32_t)(offset - starts[(size_t)row])};
}

void TsSyntax::update(const std::string &text, int revision) {
	if (mTree && revision == mRevision)
		return;
	if (mTree && text == mText) {
		mRevision = revision;
		return;
	}
	if (mTree) {
		/* The edit is the span where old and new differ. */
		const size_t n0 = mText.size(), n1 = text.size(), lim = std::min(n0, n1);
		size_t p = 0;
		while (p < lim && mText[p] == text[p])
			++p;
		size_t s = 0;
		while (s < lim - p && mText[n0 - 1 - s] == text[n1 - 1 - s])
			++s;
		TSInputEdit e;
		e.start_byte = (uint32_t)p;
		e.old_end_byte = (uint32_t)(n0 - s);
		e.new_end_byte = (uint32_t)(n1 - s);
		e.start_point = point_of(mLineStarts, (int)p);
		e.old_end_point = point_of(mLineStarts, (int)(n0 - s));
		set_text(text, revision);
		e.new_end_point = point_of(mLineStarts, (int)(n1 - s));
		ts_tree_edit(mTree, &e);
	} else {
		set_text(text, revision);
	}
	TSTree *t = ts_parser_parse_string(mParser, mTree, mText.data(), (uint32_t)mText.size());
	if (mTree)
		ts_tree_delete(mTree);
	mTree = t;
	++mParses;
	mLineTokens.assign(mLineStarts.size(), std::vector<Token>());
	mLineValid.assign(mLineStarts.size(), false);
}

bool TsSyntax::has_error() const { return mTree && ts_node_has_error(ts_tree_root_node(mTree)); }

/* --- highlight ------------------------------------------------------------ */

const std::vector<Token> &TsSyntax::tokens(int line) {
	static const std::vector<Token> kEmpty;
	if (line < 0 || line >= line_count() || !mTree || line >= (int)mLineValid.size())
		return kEmpty;
	if (mLineValid[(size_t)line])
		return mLineTokens[(size_t)line];

	const int ls = line_start(line), le = line_end(line);
	std::vector<Token> &out = mLineTokens[(size_t)line];
	out.clear();
	mLineValid[(size_t)line] = true;
	if (le <= ls)
		return out;

	struct Span {
		int a, b;
		uint32_t size, pattern;
		int role;
	};
	std::vector<Span> spans;
	if (mQuery) {
		ts_query_cursor_set_byte_range(mCursor, (uint32_t)ls, (uint32_t)le);
		ts_query_cursor_exec(mCursor, mQuery, ts_tree_root_node(mTree));
		TSQueryMatch m;
		while (ts_query_cursor_next_match(mCursor, &m)) {
			if (!predicates_hold(m.pattern_index, &m))
				continue;
			for (uint16_t k = 0; k < m.capture_count; ++k) {
				int role = mCaptureRole[m.captures[k].index];
				if (role < 0 && role != kRoleByText)
					continue;
				const int a = (int)ts_node_start_byte(m.captures[k].node);
				const int b = (int)ts_node_end_byte(m.captures[k].node);
				if (b <= ls || a >= le)
					continue;
				if (role == kRoleByText)
					role = classify(a, b);
				spans.push_back(Span{std::max(a, ls), std::min(b, le), (uint32_t)(b - a), m.pattern_index, role});
			}
		}
	}
	std::sort(spans.begin(), spans.end(), [](const Span &x, const Span &y) {
		return x.size != y.size ? x.size > y.size : x.pattern < y.pattern;
	});
	std::vector<unsigned char> role((size_t)(le - ls), (unsigned char)RoleText);
	for (const Span &s : spans)
		std::fill(role.begin() + (s.a - ls), role.begin() + (s.b - ls), (unsigned char)s.role);

	int i = 0;
	const int n = le - ls;
	while (i < n) {
		int j = i + 1;
		while (j < n && role[(size_t)j] == role[(size_t)i])
			++j;
		out.push_back(Token{i, j - i, (int)role[(size_t)i]});
		i = j;
	}
	return out;
}

/* --- brackets ------------------------------------------------------------- */

static char partner_of(char c) {
	switch (c) {
	case '(': return ')';
	case '[': return ']';
	case '{': return '}';
	case ')': return '(';
	case ']': return '[';
	case '}': return '{';
	}
	return 0;
}

static bool is_open(char c) { return c == '(' || c == '[' || c == '{'; }

char TsSyntax::bracket_char(const char *type) const {
	return type && std::strlen(type) == 1 && partner_of(type[0]) ? type[0] : 0;
}

/* The bracket leaf whose bracket character (its last byte) is at `off`, or a null node. */
TSNode TsSyntax::bracket_leaf(int off, char *c) const {
	const TSNode n = ts_node_descendant_for_byte_range(ts_tree_root_node(mTree), (uint32_t)off, (uint32_t)off + 1);
	if (ts_node_is_null(n) || ts_node_child_count(n) != 0 || ts_node_is_named(n) || ts_node_is_missing(n) ||
		ts_node_end_byte(n) != (uint32_t)off + 1)
		return TSNode{};
	const char b = bracket_char(ts_node_type(n));
	if (!b)
		return TSNode{};
	*c = b;
	return n;
}

BracketMatch TsSyntax::match_bracket(int caret) const {
	BracketMatch r;
	if (!mTree)
		return r;
	char c = 0;
	TSNode n{};
	const int len = (int)mText.size();
	if (caret < len && is_open(mText[(size_t)caret]))
		n = bracket_leaf(caret, &c);
	if (ts_node_is_null(n) && caret > 0 && caret <= len && partner_of(mText[(size_t)caret - 1]) &&
		!is_open(mText[(size_t)caret - 1]))
		n = bracket_leaf(caret - 1, &c);
	if (ts_node_is_null(n))
		return r;

	/* Brackets pair up among siblings: nested pairs live inside child nodes, and
	 * an ERROR parent keeps flat tokens, so count depth over the siblings. */
	const TSNode parent = ts_node_parent(n);
	if (ts_node_is_null(parent))
		return r;
	const bool open = is_open(c);
	const char want = partner_of(c);
	const uint32_t count = ts_node_child_count(parent);
	int self = -1;
	for (uint32_t i = 0; i < count; ++i)
		if (ts_node_eq(ts_node_child(parent, i), n))
			self = (int)i;
	if (self < 0)
		return r;
	int depth = 0;
	for (int i = self + (open ? 1 : -1); i >= 0 && i < (int)count; i += open ? 1 : -1) {
		const TSNode s = ts_node_child(parent, (uint32_t)i);
		if (ts_node_is_named(s) || ts_node_is_missing(s))
			continue;
		const char t = bracket_char(ts_node_type(s));
		if (t == c)
			++depth;
		else if (t == want && depth-- == 0) {
			const int a = (int)ts_node_end_byte(n) - 1, b = (int)ts_node_end_byte(s) - 1;
			r.first = std::min(a, b);
			r.second = std::max(a, b);
			return r;
		}
	}
	return r;
}

/* --- evaluation span ------------------------------------------------------ */

bool TsSyntax::is_comment(const char *type) const { return type && std::strstr(type, "comment"); }

int TsSyntax::classify(int, int) { return RoleText; }

EvalSpan TsSyntax::eval_span(int caret, int sel_start, int sel_end, EvalMode mode) const {
	if (mode != EvalModeBlock || (sel_start >= 0 && sel_end > sel_start) || !mTree)
		return Syntax::eval_span(caret, sel_start, sel_end, mode);
	const int len = (int)mText.size();
	const int line = line_of(std::max(0, std::min(caret, len)));

	/* Every top-level item on the rows spanned so far, so `a; b;` on one line
	 * goes together and a multi-line item pulls in its neighbours' rows. */
	const TSNode root = ts_tree_root_node(mTree);
	const uint32_t count = ts_node_child_count(root);
	int lo = line, hi = line, end = -1;
	for (uint32_t i = 0; i < count; ++i) {
		const TSNode c = ts_node_child(root, i);
		if (is_comment(ts_node_type(c)) || ts_node_end_byte(c) <= ts_node_start_byte(c))
			continue;
		const int r0 = (int)ts_node_start_point(c).row, r1 = (int)ts_node_end_point(c).row;
		if (r1 < lo || r0 > hi)
			continue;
		lo = std::min(lo, r0);
		hi = std::max(hi, r1);
		end = std::max(end, (int)ts_node_end_byte(c));
	}
	if (end < 0)
		return Syntax::eval_span(caret, sel_start, sel_end, mode);
	EvalSpan s;
	s.start = line_start(lo);
	s.end = end;
	return s;
}

/* --- errors ----------------------------------------------------------------- */

std::vector<Mark> TsSyntax::errors() const {
	std::vector<Mark> out;
	if (!has_error())
		return out;
	TSTreeCursor cur = ts_tree_cursor_new(ts_tree_root_node(mTree));
	bool done = false;
	while (!done) {
		const TSNode n = ts_tree_cursor_current_node(&cur);
		bool descend = ts_node_has_error(n);
		if (ts_node_is_missing(n)) {
			const int a = (int)ts_node_start_byte(n);
			out.push_back(Mark{a, a, RoleError, std::string("missing ") + ts_node_type(n)});
			descend = false;
		} else if (ts_node_is_error(n)) {
			out.push_back(Mark{(int)ts_node_start_byte(n), (int)ts_node_end_byte(n), RoleError, "syntax error"});
			descend = false;
		}
		if (descend && ts_tree_cursor_goto_first_child(&cur))
			continue;
		while (!ts_tree_cursor_goto_next_sibling(&cur)) {
			if (!ts_tree_cursor_goto_parent(&cur)) {
				done = true;
				break;
			}
		}
	}
	ts_tree_cursor_delete(&cur);
	return out;
}

} // namespace mxc
