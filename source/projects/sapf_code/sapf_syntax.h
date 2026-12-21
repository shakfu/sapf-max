// SPDX-License-Identifier: MIT
/* sapf_syntax.h -- `TsSyntax` for sapf_code, over tree-sitter-sapf.
 *
 * The grammar is a flat token stream, as sapf's lexer splits it, so brackets
 * do not nest in the tree. Over TsSyntax this adds: words classified from the
 * vocabulary, indentation from unclosed brackets, the paragraph as the Block
 * evaluation unit, and the word under the caret.
 *
 * The vocabulary comes from vocab/sapf_words.inc (tools/dump_sapf_words.cpp
 * regenerates it). No Max dependency. */

#pragma once

#include "mxcode/core/chars.h"
#include "mxcode/syntax/ts_syntax.h"

#include <string>
#include <vector>

namespace sapfc {

/* A built-in word, or one the prelude defines. */
struct Word {
	std::string name;
	std::string help;  /* "(a b --> c) description.", "" when none */
	bool prelude;
};

/* Sorted by name, unique. */
const std::vector<Word> &vocabulary();
const Word *find_word(const std::string &name); /* null when absent */
/* The leading "(... --> ...)" of `help`, "" when it has none. */
std::string signature(const std::string &help);

/* Whether `code` closes every bracket and string it opens, as sapf's lexer
 * reads them: comments and strings hide brackets, a closer must match. */
enum class Balance { Complete, Incomplete, Invalid };
Balance balance(const std::string &code);

/* Word characters as sapf's lexer reads them. */
extern const mxc::WordChars kSapfChars;

class SapfSyntax : public mxc::TsSyntax {
  public:
	SapfSyntax();

	/* The word touching `caret`, "" when none. */
	std::string word_at(int caret) const;

	int indent_at(int caret, int tabwidth) const override;
	int reindent_at(int caret, int tabwidth) const override;
	/* Block: the paragraph (run of non-blank lines) around the caret. */
	mxc::EvalSpan eval_span(int caret, int sel_start, int sel_end, mxc::EvalMode mode) const override;

  protected:
	int classify(int start, int end) override;
};

} // namespace sapfc
