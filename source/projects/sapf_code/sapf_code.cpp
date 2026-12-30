// SPDX-License-Identifier: MIT
/* sapf_code.cpp -- the editor for [sapf~] on mxcode: highlighting, built-in and
 * prelude words from sapf's own table, their help in the status bar. Emits
 * `code <text>`, which sapf~ compiles verbatim. */

#include "mxcode/max/mxcode.h"

#include "sapf_syntax.h"

using namespace mxc;
using namespace sapfc;

/* bang: the whole document, as Cmd-Shift-Return sends it with no selection. */
static void sapf_code_bang(t_mxcode *x) {
	const std::string &text = x->st->ed.text();
	if (text.empty())
		return;
	t_atom a;
	atom_setsym(&a, gensym(text.c_str()));
	outlet_anything((t_outlet *)x->outlet, gensym("code"), 1, &a);
}

namespace {

class Sapf : public Language {
  public:
	explicit Sapf(t_mxcode *x) : Language(x) {
		std::vector<CompletionItem> items;
		for (const Word &w : vocabulary()) {
			CompletionItem it;
			it.label = it.insert = w.name;
			it.detail = signature(w.help);
			it.kind = Words::KindFunction;
			items.push_back(it);
		}
		set_vocabulary(x, std::move(items));
	}

	Syntax &syntax() override { return mSyn; }

	/* The word under the caret and its help. */
	std::vector<StatusPart> status() override {
		State &st = *x->st;
		mSyn.update(st.ed.text(), st.ed.revision());
		const std::string w = mSyn.word_at(st.ed.caret());
		const Word *word = w.empty() ? nullptr : find_word(w);
		if (!word || word->help.empty())
			return {};
		return {{word->name, RoleBarHighlight, 1}, {"  " + word->help, RoleText, 0.55}};
	}

  private:
	SapfSyntax mSyn;
};

} // namespace

static void init(t_class *c) { class_addmethod(c, (method)sapf_code_bang, "bang", 0); }

void ext_main(void *r) {
	Spec s;
	s.name = "sapf_code";
	s.create = [](t_mxcode *x) -> Language * { return new Sapf(x); };
	s.init = init;
	s.label = "sapf";
	s.ext = "sapf";
	s.outlet_assist = "code messages for [sapf~]";
	s.chars = kSapfChars;
	s.statusbar = true;
	s.snippets = true;
	s.color_attrs[RoleMeta] = "symbolcolor";
	s.color_labels[RoleMeta] = "Symbol Color";
	register_class(s);
}
