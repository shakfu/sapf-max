// SPDX-License-Identifier: MIT
/* syntax.h -- what the editor asks of a language: highlight tokens, bracket
 * pairs, indentation and the span to evaluate. Offsets are UTF-8 bytes, the
 * unit of `Editor`. No Max dependency.
 *
 * The defaults suit a language with no grammar: no highlighting or bracket
 * matching, new lines keep the indentation, and Block evaluates the line.
 * `TsSyntax` (ts_syntax.h) implements the interface over a tree-sitter grammar. */

#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace mxc {

/* Line-relative token. The tokens of a line cover it with no gaps. */
struct Token {
	int col;    /* byte offset inside the line */
	int length; /* bytes */
	int role;   /* palette Role */
};

struct BracketMatch {
	int first = -1;
	int second = -1;
	bool valid() const { return first >= 0 && second >= 0; }
};

enum EvalMode {
	EvalModeBlock = 0,   /* Cmd-Return: selection, else the unit under the caret, else line */
	EvalModeLine = 1,    /* Shift-Return: selection, else line */
	EvalModeDocument = 2 /* Cmd-Shift-Return: selection, else everything */
};

struct EvalSpan {
	int start = -1; /* byte, inclusive */
	int end = -1;   /* byte, exclusive */
	int kind = 0;   /* language-defined, e.g. csound orc / score */
	bool has_value() const { return start >= 0 && end > start; }
};

/* A diagnostic: underlined, and shown in the status bar on its line. */
struct Mark {
	int start = 0, end = 0; /* bytes; equal for a zero-width mark */
	int role = 0;           /* palette Role, usually RoleError or RoleWarning */
	std::string message;
};

class Syntax {
  public:
	virtual ~Syntax() = default;

	/* Brings the analysis up to date. Cheap when `revision` is unchanged. */
	virtual void update(const std::string &text, int revision);

	const std::string &text() const { return mText; }
	int line_count() const { return (int)mLineStarts.size(); }
	int line_start(int line) const { return mLineStarts[(size_t)line]; }
	int line_end(int line) const; /* offset of the '\n' or of the end of text */
	int line_of(int offset) const;
	int line_indent(int line) const; /* leading spaces and tabs, in bytes */

	/* Tokens of `line`; the reference lives until the next update(). */
	virtual const std::vector<Token> &tokens(int line);

	/* Partner of the bracket after the caret (an opener) or before it (a closer). */
	virtual BracketMatch match_bracket(int caret) const { return {}; }

	/* Spaces for a new line inserted at `caret`. */
	virtual int indent_at(int caret, int tabwidth) const;

	/* True when typing `cp` may change the line's indentation (a closer, `:`). */
	virtual bool reindent_trigger(uint32_t cp) const { return cp == ')' || cp == ']' || cp == '}'; }

	/* New indentation for the line of `caret` after `reindent_trigger` text was
	 * typed at `caret - 1`; -1 = leave it. */
	virtual int reindent_at(int caret, int tabwidth) const { return -1; }

	/* New indentation for `line` as Return leaves it; -1 = leave it. */
	virtual int reindent_leaving(int line, int tabwidth) const { return -1; }

	/* What to evaluate. `sel_start == sel_end` means no selection. */
	virtual EvalSpan eval_span(int caret, int sel_start, int sel_end, EvalMode mode) const;

	/* Parse errors, in document order. */
	virtual std::vector<Mark> errors() const { return {}; }

  protected:
	/* Copies `text` and rebuilds the line index; true when the text changed. */
	bool set_text(const std::string &text, int revision);

	std::string mText;
	int mRevision = -1;
	std::vector<int> mLineStarts{0};
};

/* Spaces and tabs at the start of `line`. */
int leading_ws(const std::string &line);

/* Removes the leading whitespace common to every non-blank line, so an
 * indented line or selection can be evaluated on its own. */
std::string dedent(const std::string &code);

} // namespace mxc
