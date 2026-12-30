// SPDX-License-Identifier: MIT
/* sapf_repl.cpp -- the sapf console: mx-code's console box (mxrepl.h) linked
 * to a [sapf~] object, found by its @name, through the A_CANT methods of
 * sapf_repl_abi.h. */

#include "mxcode/max/repl/mxrepl.h"

#include "sapf_repl_abi.h"
#include "sapf_syntax.h"

#include <cstdint>

using namespace mxc;
using namespace mxc::repl;
using namespace sapfc;

namespace {

using AbiFn = void *(*)(t_object *);
using RunFn = void *(*)(t_object *, const char *, sapf_repl_sink *);
using InterruptFn = void *(*)(t_object *);

template <class F> F sapf_method(t_object *o, const char *name) { return (F)object_getmethod(o, gensym(name)); }

void run_emit(void *ctx, long kind, const char *text, long len) {
	const Kind k = kind == SAPF_REPL_ERR ? Kind::Err : kind == SAPF_REPL_RESULT ? Kind::Result : Kind::Out;
	static_cast<Transcript *>(ctx)->append(k, std::string(text, (size_t)len));
}

class Sapf : public Language {
  public:
	explicit Sapf(t_mxrepl *x) : Language(x) {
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

	std::unique_ptr<Syntax> make_syntax() override { return std::make_unique<SapfSyntax>(); }

	Link link() override {
		target(&mLink);
		return mLink;
	}

	std::string title_right() override {
		const Link l = link();
		std::string s = "sapf~: " + sym_str(x->target);
		if (l == Link::NotFound)
			s += " | not found";
		else if (l == Link::Mismatch)
			s += " | abi mismatch";
		return s;
	}

	std::string unlinked(Link l) override {
		return l == Link::Mismatch ? "sapf~ '" + sym_str(x->target) + "': repl interface mismatch"
								   : "sapf~ '" + sym_str(x->target) + "' not found";
	}

	Completeness completeness(const std::string &code) override {
		switch (balance(code)) {
		case Balance::Complete: return Completeness::Complete;
		case Balance::Incomplete: return Completeness::Incomplete;
		default: return Completeness::Invalid;
		}
	}

	RunStatus run(const std::string &code, Transcript &out) override {
		t_object *o = target(nullptr);
		RunFn fn = o ? sapf_method<RunFn>(o, "repl_run") : nullptr;
		if (!fn)
			return RunStatus::Refused;
		sapf_repl_sink sink = {(long)sizeof(sapf_repl_sink), &out, run_emit};
		switch ((long)(intptr_t)fn(o, code.c_str(), &sink)) {
		case SAPF_REPL_OK: return RunStatus::Ok;
		case SAPF_REPL_INTERRUPTED: return RunStatus::Interrupted;
		case SAPF_REPL_BUSY: return RunStatus::Busy;
		case SAPF_REPL_REFUSED: return RunStatus::Refused;
		default: return RunStatus::Error;
		}
	}

	std::function<void()> interrupter() override {
		t_object *o = target(nullptr);
		InterruptFn fn = o ? sapf_method<InterruptFn>(o, "repl_interrupt") : nullptr;
		if (!fn)
			return {};
		return [o, fn] { fn(o); }; /* o lives: frees happen on the busy main thread */
	}

	void on_target_changed() override { mAbiFor = nullptr; }

  private:
	/* Looked up on every use, never stored: a sapf~ object can be freed at any time. */
	t_object *target(Link *link) {
		t_object *o = (t_object *)object_findregistered(CLASS_BOX, x->target);
		if (!o || object_classname(o) != gensym("sapf~")) {
			if (link)
				*link = Link::NotFound;
			return nullptr;
		}
		if (mAbiFor != x->target) {
			mAbiFor = x->target;
			AbiFn abi = sapf_method<AbiFn>(o, "repl_abi");
			const long v = abi ? (long)(intptr_t)abi(o) : 0;
			mAbiOk = v == SAPF_REPL_ABI;
			if (!mAbiOk)
				object_error((t_object *)x, "sapf~ '%s': repl abi %ld, expected %d (rebuild sapf~)",
							 sym_str(x->target).c_str(), v, SAPF_REPL_ABI);
		}
		if (!mAbiOk) {
			if (link)
				*link = Link::Mismatch;
			return nullptr;
		}
		if (link)
			*link = Link::Ok;
		return o;
	}

	t_symbol *mAbiFor = nullptr; /* the repl_abi check is repeated when @sapf changes */
	bool mAbiOk = false;
	Link mLink = Link::NotFound;
};

} // namespace

void ext_main(void *r) {
	Spec s;
	s.name = "sapf_repl";
	s.create = [](t_mxrepl *x) -> Language * { return new Sapf(x); };
	s.target_attr = "sapf";
	s.target_default = "sapf";
	s.prompt = ">";
	s.continuation = ".";
	s.interrupt_text = "interrupted";
	s.chars = kSapfChars;
	s.color_attrs[RoleMeta] = "symbolcolor"; /* as sapf_code */
	s.color_labels[RoleMeta] = "Symbol Color";
	register_class(s);
}
