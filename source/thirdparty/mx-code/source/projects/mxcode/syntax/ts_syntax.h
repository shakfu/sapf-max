// SPDX-License-Identifier: MIT
/* ts_syntax.h -- `Syntax` over a tree-sitter grammar.
 *
 * Keeps a copy of the document and its parse tree. `update()` reparses
 * incrementally: the edit is recovered as the span where the old and new
 * text differ (common prefix and suffix), so `Editor` needs no edit log.
 * From that tree it answers:
 *
 *   - highlight tokens from a query, cached per line per revision. Capture
 *     names map to palette roles, or to `classify()`; `#match?`, `#eq?` and
 *     `#any-of?` hold.
 *     Overlaps: the smaller node wins, then the later pattern;
 *   - bracket pairs among real bracket leaves (those in strings or comments
 *     are not leaves of type "(" etc., so they never match);
 *   - Block evaluation: every top-level item on the caret's rows;
 *   - ERROR and MISSING nodes as `Mark`s.
 *
 * A language subclass passes its grammar and query, and overrides what its
 * grammar needs: `indent_at`, `reindent_at`, `bracket_char`, `is_comment`. */

#pragma once

#include "mxcode/syntax/syntax.h"

#include <string>
#include <utility>
#include <vector>

struct TSLanguage;
struct TSParser;
struct TSTree;
struct TSQuery;
struct TSQueryCursor;
struct TSNode;

namespace mxc {

/* Query capture name -> palette Role. Unlisted captures are ignored.
 * kRoleByText defers the role to TsSyntax::classify. */
using CaptureRoles = std::vector<std::pair<std::string, int>>;
constexpr int kRoleByText = -2;

/* "default" -> RoleText, then every palette role by its name ("keyword", ...). */
const CaptureRoles &default_capture_roles();

class TsSyntax : public Syntax {
  public:
	/* `query` may be null: no highlighting. A query that fails to compile is
	 * reported by query_error() and leaves the text unhighlighted. */
	TsSyntax(const TSLanguage *lang, const char *query, const CaptureRoles &roles = default_capture_roles());
	~TsSyntax() override;
	TsSyntax(const TsSyntax &) = delete;
	TsSyntax &operator=(const TsSyntax &) = delete;

	/* Switches grammar and query; the next update() parses from scratch. */
	void set_language(const TSLanguage *lang, const char *query, const CaptureRoles &roles = default_capture_roles());

	void update(const std::string &text, int revision) override;
	const std::vector<Token> &tokens(int line) override;
	BracketMatch match_bracket(int caret) const override;
	EvalSpan eval_span(int caret, int sel_start, int sel_end, EvalMode mode) const override;
	std::vector<Mark> errors() const override;

	bool has_error() const;
	int query_error() const { return mQueryError; } /* byte offset + 1 in the query, 0 = none */
	int parses() const { return mParses; }          /* test instrumentation */

  protected:
	TSTree *tree() const { return mTree; }
	TSParser *parser() const { return mParser; }

	/* The bracket a leaf type stands for, 0 = none. Default: "(" ")" "[" "]"
	 * "{" "}". The bracket character is the leaf's last byte, so `@(` may
	 * stand for '('. */
	virtual char bracket_char(const char *type) const;

	/* Comment nodes are skipped by Block evaluation. Default: type contains "comment". */
	virtual bool is_comment(const char *type) const;

	/* Role of a capture mapped to kRoleByText, from its bytes [start, end) of
	 * text(). Joy classifies names by vocabulary. Default RoleText. */
	virtual int classify(int start, int end);

  private:
	struct Predicate;
	void build_query(const char *query, const CaptureRoles &roles);
	void free_query();
	bool predicates_hold(unsigned pattern, const void *match) const;
	TSNode bracket_leaf(int off, char *c) const;

	TSParser *mParser = nullptr;
	TSTree *mTree = nullptr;
	const TSLanguage *mLanguage = nullptr;
	TSQuery *mQuery = nullptr;
	TSQueryCursor *mCursor = nullptr;
	int mQueryError = 0;
	std::vector<int> mCaptureRole;                   /* capture index -> role, -1 = ignored */
	std::vector<std::vector<Predicate>> mPredicates; /* per pattern */

	int mParses = 0;
	std::vector<std::vector<Token>> mLineTokens;
	std::vector<bool> mLineValid;
};

} // namespace mxc
