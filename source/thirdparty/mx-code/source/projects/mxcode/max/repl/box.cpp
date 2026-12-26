// SPDX-License-Identifier: MIT
/* box.cpp -- the console class: attributes, lifecycle, runs, completion,
 * history and persistence. Painting and input live in paint.cpp and input.cpp.
 * Behaviour: py's docs/dev/py_repl-spec.md, section 3. */

#include "mxcode/max/repl/mxrepl.h"

#include "ext_systime.h"
#include "jpatcher_syms.h"
#include "mxcode/max/platform/clipboard.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

using namespace mxc;
using namespace mxc::repl;

static Spec s_spec;
static t_class *s_class = nullptr;
static long s_next_id = 1;
static t_symbol *s_key_input, *s_key_history; /* jsave keys: <prefix>_input, <prefix>_history */

const Spec &repl::spec() { return s_spec; }

static std::unordered_map<long, t_mxrepl *> &boxes() {
	static auto *m = new std::unordered_map<long, t_mxrepl *>;
	return *m;
}

t_mxrepl *repl::find_box(long id) {
	auto it = boxes().find(id);
	return it == boxes().end() ? nullptr : it->second;
}

/* ---- Language defaults ---- */

int Language::name_start(const std::string &text, int caret) {
	int s = caret;
	while (s > 0 && spec().chars.tail(text[(size_t)s - 1]))
		--s;
	return s;
}

/* ---- small helpers ---- */

std::string repl::sym_str(t_symbol *s) { return s && s->s_name ? s->s_name : ""; }

std::string repl::code_text(long argc, t_atom *argv) {
	if (argc == 1 && atom_gettype(argv) == A_SYM)
		return sym_str(atom_getsym(argv));
	long size = 0;
	char *text = nullptr;
	const long flags = OBEX_UTIL_ATOM_GETTEXT_SYM_NO_QUOTE | OBEX_UTIL_ATOM_GETTEXT_NOESCAPE |
					   OBEX_UTIL_ATOM_GETTEXT_NUM_HI_RES;
	std::string out;
	if (atom_gettext(argc, argv, &size, &text, flags) == MAX_ERR_NONE && text)
		out = text;
	if (text)
		sysmem_freeptr(text);
	return out;
}

static std::string normalize_newlines(const std::string &s) {
	std::string o;
	o.reserve(s.size());
	for (size_t i = 0; i < s.size(); ++i) {
		if (s[i] == '\r') {
			o += '\n';
			if (i + 1 < s.size() && s[i + 1] == '\n')
				++i;
		} else
			o += s[i];
	}
	return o;
}

static std::string rtrim(const std::string &s) {
	const size_t k = s.find_last_not_of(" \t\r\n");
	return k == std::string::npos ? "" : s.substr(0, k + 1);
}

int repl::cells_between(const std::string &s, int a, int b) {
	int n = 0;
	for (int p = a; p < b && p < (int)s.size(); p = utf8_next(s, p))
		++n;
	return n;
}

void repl::redraw(t_mxrepl *x) { jbox_redraw((t_jbox *)x); }

t_jrgba repl::color(t_mxrepl *x, int role, double alpha_mul) {
	t_jrgba c = x->colors[role];
	c.alpha *= alpha_mul;
	return c;
}

Editor &repl::part_editor(t_mxrepl *x, int part) { return part == PartInput ? x->st->in_ed : x->st->tr_ed; }
Layout &repl::part_layout(t_mxrepl *x, int part) { return part == PartInput ? x->st->in_layout : x->st->tr_layout; }

void repl::set_vocabulary(t_mxrepl *x, std::vector<CompletionItem> items) {
	x->st->words.set_vocabulary(std::move(items));
}

/* ---- metrics and geometry ---- */

void repl::ensure_metrics(t_mxrepl *x) {
	Metrics &m = x->st->m;
	const double size = std::max(6.0, std::min(48.0, x->fontsize));
	if (m.font && m.size == size)
		return;
	if (m.font)
		jfont_destroy(m.font);
	m.font = jfont_create("Menlo", JGRAPHICS_FONT_SLANT_NORMAL, JGRAPHICS_FONT_WEIGHT_NORMAL, size);
	m.size = size;
	double ascent = size * 0.8, descent = size * 0.2;
	m.cw = size * 0.6;
	if (m.font) {
		t_jgraphics_font_extents e;
		jfont_extents(m.font, &e);
		double w = 0, h = 0;
		jfont_text_measure(m.font, "0000000000", &w, &h);
		if (w > 0)
			m.cw = w / 10;
		if (e.ascent > 0 && e.descent >= 0) {
			ascent = e.ascent;
			descent = e.descent;
		}
	}
	m.lh = std::ceil(ascent + descent) + 3;
	m.base = (m.lh - ascent - descent) / 2 + ascent;
}

Geom repl::geometry(t_mxrepl *x, double w, double h) {
	ensure_metrics(x);
	const Metrics &m = x->st->m;
	Geom g;
	g.w = w;
	g.h = h;
	g.title_h = x->titlebar ? m.lh : 0;
	g.prompt_x = kPadX;
	g.text_x = kPadX + kPromptCells * m.cw;
	g.sb_x = w - kScrollW;
	g.text_r = g.sb_x - 2; /* always reserves the scroll bar */
	g.view_y = g.title_h;
	g.view_h = std::max(0.0, h - g.title_h);
	g.cols = x->wrap ? std::max(1, (int)std::floor((g.text_r - g.text_x) / m.cw)) : 0;
	return g;
}

Geom repl::sync_layout(t_mxrepl *x) {
	State &st = *x->st;
	const Geom g = geometry(x, st.box_w, st.box_h);
	if (st.tr_rev != st.tr.revision()) {
		st.tr_ed.reset(st.tr.text());
		st.tr_rev = st.tr.revision();
	}
	st.tr_layout.update(st.tr_ed, g.cols);
	st.in_layout.update(st.in_ed, g.cols);
	st.stack.scroll().set_view(g.view_h, st.m.lh, kPadY);
	st.stack.update(content_rows(st.tr_ed, st.tr_layout), st.in_layout.row_count());
	return g;
}

void repl::view_size(t_mxrepl *x, t_object *patcherview) {
	t_rect r;
	if (patcherview && jbox_get_rect_for_view((t_object *)x, patcherview, &r) == MAX_ERR_NONE) {
		x->st->box_w = r.width;
		x->st->box_h = r.height;
	}
}

void repl::reveal_caret(t_mxrepl *x) {
	State &st = *x->st;
	sync_layout(x);
	const int part = st.focus;
	const Editor &ed = part_editor(x, part);
	const Layout &L = part_layout(x, part);
	st.stack.scroll().ensure_row_visible(st.stack.row_of(part, L.row_of(ed.caret())));
}

const std::vector<std::vector<Token>> &repl::span_tokens(t_mxrepl *x, const std::string &code) {
	State &st = *x->st;
	auto it = st.tokens.find(code);
	if (it != st.tokens.end())
		return it->second;
	if (st.tokens.size() > 4096)
		st.tokens.clear(); /* bound the cache: entries are rebuilt on demand */
	st.scratch->update(code, ++st.scratch_rev);
	std::vector<std::vector<Token>> lines;
	for (int l = 0; l < st.scratch->line_count(); ++l)
		lines.push_back(st.scratch->tokens(l));
	return st.tokens.emplace(code, std::move(lines)).first->second;
}

static void set_dirty(t_mxrepl *x) {
	if (t_object *p = jbox_get_patcher((t_object *)x))
		jpatcher_set_dirty(p, 1);
}

/* ---- runs ---- */

Completeness repl::completeness(t_mxrepl *x, const std::string &code) {
	return x->lang->link() == Link::Ok ? x->lang->completeness(code) : Completeness::Unknown;
}

void repl::show_end(t_mxrepl *x) {
	State &st = *x->st;
	st.tr.end_run();
	sync_layout(x);
	st.stack.scroll().set_scroll(st.stack.scroll().max_scroll());
	redraw(x);
}

void repl::submit_code(t_mxrepl *x, const std::string &raw) {
	State &st = *x->st;
	const std::string code = rtrim(normalize_newlines(raw));
	if (code.empty())
		return;
	if (st.running) {
		st.tr.info("busy: a run is already active");
		redraw(x);
		return;
	}
	const Link link = x->lang->link();
	if (link != Link::Ok) {
		st.tr.info(x->lang->unlinked(link));
		redraw(x);
		return;
	}
	st.tr.append_input(code);
	st.hist.add(code);
	if (x->savehistory)
		set_dirty(x); /* the saved history changed */

	if (std::function<void()> interrupt = x->lang->interrupter())
		st.monitor.start(std::move(interrupt));
	st.running = true;
	const RunStatus status = x->lang->run(code, st.tr);
	st.running = false;
	st.monitor.stop();
	st.run_end = systime_ms();

	if (status == RunStatus::Busy)
		st.tr.info("busy: a run is already active");
	st.focus = PartInput;
	show_end(x);
}

void repl::submit_input(t_mxrepl *x) {
	State &st = *x->st;
	const std::string code = st.in_ed.text();
	st.comp.close();
	st.hist.reset();
	if (rtrim(code).empty())
		return;
	if (x->lang->link() != Link::Ok) { /* keep the input: the user can fix the target and retry */
		submit_code(x, code);
		return;
	}
	st.in_ed.reset("");
	submit_code(x, code);
}

void repl::interrupt_input(t_mxrepl *x) {
	State &st = *x->st;
	if (systime_ms() - st.run_end < 300)
		return; /* the Ctrl+C that stopped a run, delivered after it */
	const std::string code = rtrim(st.in_ed.text());
	if (!code.empty())
		st.tr.append_input(code);
	st.tr.info(s_spec.interrupt_text);
	st.in_ed.reset("");
	st.hist.reset();
	st.comp.close();
	redraw(x);
}

void repl::clear_transcript(t_mxrepl *x) {
	x->st->tr.clear();
	x->st->tokens.clear();
	redraw(x);
}

/* ---- history ---- */

void repl::history_step(t_mxrepl *x, bool up) {
	State &st = *x->st;
	std::string s;
	const bool moved = up ? st.hist.prev(st.in_ed.text(), &s) : st.hist.next(&s);
	if (!moved)
		return;
	st.in_ed.reset(s);
	st.in_ed.set_caret(st.in_ed.length());
	st.comp.close();
}

/* ---- completion ---- */

bool repl::continues_name(t_mxrepl *x, char c) { return s_spec.chars.tail(c) || x->lang->trigger_char(c); }

bool repl::complete_open(t_mxrepl *x) {
	State &st = *x->st;
	st.comp.close();
	const std::string &t = st.in_ed.text();
	const int caret = st.in_ed.caret();
	const int ds = std::max(0, std::min(x->lang->name_start(t, caret), caret));
	if (ds == caret)
		return false;
	const std::string prefix = t.substr((size_t)ds, (size_t)(caret - ds));

	std::vector<CompletionItem> items;
	if (x->lang->link() == Link::Ok)
		for (CompletionItem &it : x->lang->names(prefix)) {
			it.replace_start = ds; /* the whole prefix is replaced */
			it.replace_end = caret;
			items.push_back(std::move(it));
		}
	if (x->lang->local_words(prefix)) { /* names typed before, which may not exist yet */
		st.words.sync(st.in_ed.text() + "\n" + st.tr.text(), ++st.words_rev);
		for (CompletionItem &w : st.words.query(prefix, 200)) {
			const bool dup = std::any_of(items.begin(), items.end(),
										 [&](const CompletionItem &i) { return i.label == w.label; });
			if (!dup)
				items.push_back(std::move(w));
		}
	}
	return st.comp.open(t, caret, std::move(items));
}

void repl::complete_accept(t_mxrepl *x) {
	State &st = *x->st;
	const CompletionEdit e = st.comp.accept();
	if (e.start < 0)
		return;
	st.in_ed.select(e.start, e.end);
	st.in_ed.insert(e.text);
}

/* ---- clipboard ---- */

void repl::paste(t_mxrepl *x) {
	const std::string s = normalize_newlines(clipboard_text());
	if (!s.empty())
		x->st->in_ed.insert(s);
}

void repl::copy(t_mxrepl *x, bool cut) {
	State &st = *x->st;
	Editor &ed = part_editor(x, st.focus);
	if (!ed.has_selection())
		return;
	set_clipboard_text(ed.selected_text());
	if (cut && st.focus == PartInput)
		ed.insert("");
}

/* ---- attribute setters ---- */

static void apply_theme(t_mxrepl *x, const Theme &t, t_dictionary *keep) {
	for (int i = 0; i < RoleCount; ++i) {
		if (keep && dictionary_hasentry(keep, gensym(s_spec.color_attrs[i])))
			continue;
		x->colors[i].red = t[i].r;
		x->colors[i].green = t[i].g;
		x->colors[i].blue = t[i].b;
		x->colors[i].alpha = t[i].a;
	}
	if (!(keep && dictionary_hasentry(keep, gensym("promptcolor")))) {
		const Color &k = t[RoleComment];
		x->promptcolor = t_jrgba{k.r, k.g, k.b, k.a};
	}
}

static std::string theme_names() {
	std::string s;
	for (int i = 0; i < theme_count(); ++i)
		s += (i ? " " : "") + theme_at(i).name;
	return s;
}

static t_max_err theme_set(t_mxrepl *x, void *attr, long argc, t_atom *argv) {
	const std::string name = code_text(argc, argv);
	const Theme *t = theme_find(name);
	if (!t) {
		object_error((t_object *)x, "unknown theme '%s'; available: %s", name.c_str(), theme_names().c_str());
		return MAX_ERR_GENERIC;
	}
	x->theme = gensym(t->name.c_str());
	if (x->st && x->st->ready) {
		apply_theme(x, *t, nullptr);
		for (int i = 0; i < RoleCount; ++i)
			object_attr_touch((t_object *)x, gensym(s_spec.color_attrs[i]));
		object_attr_touch((t_object *)x, gensym("promptcolor"));
		redraw(x);
	}
	return MAX_ERR_NONE;
}

static t_max_err target_set(t_mxrepl *x, void *attr, long argc, t_atom *argv) {
	x->target = gensym(code_text(argc, argv).c_str());
	if (x->lang) {
		x->lang->on_target_changed();
		redraw(x);
	}
	return MAX_ERR_NONE;
}

static t_max_err maxlines_set(t_mxrepl *x, void *attr, long argc, t_atom *argv) {
	x->maxlines = std::max(100L, std::min(1000000L, argc ? (long)atom_getlong(argv) : 10000L));
	if (x->st) {
		x->st->tr.set_max_lines((int)x->maxlines);
		redraw(x);
	}
	return MAX_ERR_NONE;
}

/* ---- messages ---- */

static void repl_run(t_mxrepl *x, t_symbol *s, long argc, t_atom *argv) { submit_code(x, code_text(argc, argv)); }

static void repl_clear(t_mxrepl *x) { clear_transcript(x); }

static void repl_history(t_mxrepl *x, t_symbol *s, long argc, t_atom *argv) {
	if (argc == 1 && atom_getsym(argv) == gensym("clear")) {
		x->st->hist.clear();
		set_dirty(x);
		redraw(x);
	} else
		object_post((t_object *)x, "history: %d entries ('history clear' clears them)", x->st->hist.size());
}

static void repl_themes(t_mxrepl *x) {
	object_post((t_object *)x, "themes: %s (in use: %s)", theme_names().c_str(), sym_str(x->theme).c_str());
}

static void repl_assist(t_mxrepl *x, void *b, long m, long a, char *s) { snprintf(s, 256, "%s", s_spec.assist); }

static t_max_err repl_notify(t_mxrepl *x, t_symbol *s, t_symbol *msg, void *sender, void *data) {
	return jbox_notify((t_jbox *)x, s, msg, sender, data);
}

static void repl_focusgained(t_mxrepl *x, t_object *patcherview) {
	x->st->focused = true;
	redraw(x);
}

static void repl_focuslost(t_mxrepl *x, t_object *patcherview) {
	x->st->focused = false;
	x->st->comp.close();
	redraw(x);
}

/* ---- persistence ---- */

static void repl_jsave(t_mxrepl *x, t_dictionary *d) {
	State &st = *x->st;
	dictionary_appendstring(d, s_key_input, st.in_ed.text().c_str());
	if (!x->savehistory)
		return;
	const std::vector<std::string> &e = st.hist.entries();
	const size_t from = e.size() > (size_t)kSavedHistory ? e.size() - kSavedHistory : 0;
	std::vector<t_atom> atoms(e.size() - from);
	for (size_t i = from; i < e.size(); ++i)
		atom_setsym(&atoms[i - from], gensym(e[i].c_str()));
	if (!atoms.empty())
		dictionary_appendatoms(d, s_key_history, (long)atoms.size(), atoms.data());
}

static void jload(t_mxrepl *x, t_dictionary *d) {
	State &st = *x->st;
	const char *s = nullptr;
	if (dictionary_getstring(d, s_key_input, &s) == MAX_ERR_NONE && s) {
		st.in_ed.reset(normalize_newlines(s));
		st.in_ed.set_caret(st.in_ed.length());
	}
	long argc = 0;
	t_atom *argv = nullptr;
	if (x->savehistory && dictionary_getatoms(d, s_key_history, &argc, &argv) == MAX_ERR_NONE) {
		std::vector<std::string> entries;
		for (long i = 0; i < argc; ++i)
			if (atom_gettype(argv + i) == A_SYM)
				entries.push_back(sym_str(atom_getsym(argv + i)));
		st.hist.load(entries);
	}
}

/* ---- new / free ---- */

static void set_defaults(t_mxrepl *x) {
	x->target = gensym(s_spec.target_default);
	x->theme = gensym(theme_at(0).name.c_str());
	x->fontsize = 12;
	x->tabwidth = 4;
	x->autoclose = x->completion = x->wrap = x->titlebar = x->savehistory = 1;
	x->maxlines = 10000;
	x->scrollspeed = 3;
	apply_theme(x, theme_at(0), nullptr);
}

static void *repl_new(t_symbol *s, long argc, t_atom *argv) {
	t_dictionary *d = object_dictionaryarg(argc, argv);
	if (!d)
		return nullptr;
	t_mxrepl *x = (t_mxrepl *)object_alloc(s_class);
	if (!x)
		return nullptr;
	/* State and language before jbox_new: setters may run from there on. */
	x->st = new State(s_spec.chars);
	x->lang = s_spec.create(x);
	x->st->in_syntax = x->lang->make_syntax();
	x->st->scratch = x->lang->make_syntax();
	set_defaults(x);
	const long flags = JBOX_DRAWFIRSTIN | JBOX_TRANSPARENT | JBOX_DRAWINLAST | JBOX_HILITE | JBOX_GROWBOTH;
	jbox_new(&x->box, flags, argc, argv);
	x->box.b_firstin = (t_object *)x;

	State &st = *x->st;
	st.id = s_next_id++;
	boxes()[st.id] = x;
	st.scroll_clock = (t_clock *)clock_new(x, (method)scroll_tick);

	attr_dictionary_process(x, d);
	if (const Theme *t = theme_find(sym_str(x->theme)))
		apply_theme(x, *t, d); /* colors in the dictionary keep their values */
	st.tr.set_max_lines((int)x->maxlines);
	jload(x, d);
	st.ready = true;
	jbox_ready(&x->box);
	return x;
}

static void repl_free(t_mxrepl *x) {
	State *st = x->st;
	if (st) {
		boxes().erase(st->id);
		st->monitor.stop();
		if (st->scroll_clock) {
			clock_unset(st->scroll_clock);
			object_free(st->scroll_clock);
		}
		if (st->m.font)
			jfont_destroy(st->m.font);
		st->m.font = nullptr;
	}
	jbox_free(&x->box);
	delete x->lang; /* before the state: an adapter may read it */
	x->lang = nullptr;
	delete st;
	x->st = nullptr;
}

/* ---- class ---- */

#define MXR_FLAG(name, member, def)                                                                                    \
	CLASS_ATTR_LONG(c, name, 0, t_mxrepl, member);                                                                     \
	CLASS_ATTR_STYLE(c, name, 0, "onoff");                                                                             \
	CLASS_ATTR_DEFAULT_SAVE_PAINT(c, name, 0, def)

t_class *repl::register_class(const Spec &spec_in) {
	s_spec = spec_in;
	const std::string prefix = s_spec.save_prefix ? s_spec.save_prefix : s_spec.name;
	s_key_input = gensym((prefix + "_input").c_str());
	s_key_history = gensym((prefix + "_history").c_str());
	jpatcher_syms_init();

	const long size = s_spec.size ? s_spec.size : (long)sizeof(t_mxrepl);
	t_class *c = class_new(s_spec.name, (method)repl_new, (method)repl_free, size, 0L, A_GIMME, 0);
	c->c_flags |= CLASS_FLAG_NEWDICTIONARY;
	jbox_initclass(c, 0);

	class_addmethod(c, (method)repl::paint, "paint", A_CANT, 0);
	class_addmethod(c, (method)repl::getdrawparams, "getdrawparams", A_CANT, 0);
	class_addmethod(c, (method)repl::key, "key", A_CANT, 0);
	class_addmethod(c, (method)repl::mousedown, "mousedown", A_CANT, 0);
	class_addmethod(c, (method)repl::mousedrag, "mousedrag", A_CANT, 0);
	class_addmethod(c, (method)repl::mouseup, "mouseup", A_CANT, 0);
	class_addmethod(c, (method)repl::mouseenter, "mouseenter", A_CANT, 0);
	class_addmethod(c, (method)repl::mousemove, "mousemove", A_CANT, 0);
	class_addmethod(c, (method)repl::mouseleave, "mouseleave", A_CANT, 0);
	class_addmethod(c, (method)repl::mousewheel, "mousewheel", A_CANT, 0);
	class_addmethod(c, (method)repl_focusgained, "focusgained", A_CANT, 0);
	class_addmethod(c, (method)repl_focuslost, "focuslost", A_CANT, 0);
	class_addmethod(c, (method)repl_jsave, "jsave", A_CANT, 0);
	class_addmethod(c, (method)repl_notify, "notify", A_CANT, 0);
	class_addmethod(c, (method)repl_assist, "assist", A_CANT, 0);
	class_addmethod(c, (method)repl_run, "run", A_GIMME, 0);
	class_addmethod(c, (method)repl_clear, "clear", 0);
	class_addmethod(c, (method)repl_history, "history", A_GIMME, 0);
	class_addmethod(c, (method)repl_themes, "themes", 0);

	const char *ta = s_spec.target_attr;
	CLASS_ATTR_SYM(c, ta, 0, t_mxrepl, target);
	CLASS_ATTR_ACCESSORS(c, ta, NULL, target_set);
	if (s_spec.target_label)
		CLASS_ATTR_LABEL(c, ta, 0, s_spec.target_label);
	CLASS_ATTR_DEFAULT_SAVE(c, ta, 0, s_spec.target_default);
	CLASS_ATTR_BASIC(c, ta, 0);

	CLASS_ATTR_SYM(c, "theme", 0, t_mxrepl, theme);
	CLASS_ATTR_ACCESSORS(c, "theme", NULL, theme_set);
	CLASS_ATTR_ENUM(c, "theme", 0, theme_names().c_str());
	CLASS_ATTR_DEFAULT_SAVE_PAINT(c, "theme", 0, theme_at(0).name.c_str());

	CLASS_ATTR_DOUBLE(c, "fontsize", 0, t_mxrepl, fontsize);
	CLASS_ATTR_FILTER_CLIP(c, "fontsize", 6, 48);
	CLASS_ATTR_DEFAULT_SAVE_PAINT(c, "fontsize", 0, "12");

	CLASS_ATTR_LONG(c, "tabwidth", 0, t_mxrepl, tabwidth);
	CLASS_ATTR_FILTER_CLIP(c, "tabwidth", 1, 16);
	CLASS_ATTR_DEFAULT_SAVE_PAINT(c, "tabwidth", 0, "4");

	MXR_FLAG("autoclose", autoclose, "1");
	MXR_FLAG("completion", completion, "1");
	MXR_FLAG("wrap", wrap, "1");
	MXR_FLAG("titlebar", titlebar, "1");
	MXR_FLAG("savehistory", savehistory, "1");

	CLASS_ATTR_LONG(c, "maxlines", 0, t_mxrepl, maxlines);
	CLASS_ATTR_ACCESSORS(c, "maxlines", NULL, maxlines_set);
	CLASS_ATTR_DEFAULT_SAVE(c, "maxlines", 0, "10000");

	CLASS_ATTR_DOUBLE(c, "scrollspeed", 0, t_mxrepl, scrollspeed);
	CLASS_ATTR_FILTER_CLIP(c, "scrollspeed", 0.05, 50);
	CLASS_ATTR_DEFAULT_SAVE_PAINT(c, "scrollspeed", 0, "3");

	for (int i = 0; i < RoleCount; ++i) {
		const char *n = s_spec.color_attrs[i];
		class_addattr(c, attr_offset_array_new(n, gensym("float64"), 4, 0, (method)0L, (method)0L, 0,
											   (long)(calcoffset(t_mxrepl, colors) + i * sizeof(t_jrgba))));
		CLASS_ATTR_ACCESSORS(c, n, NULL, jgraphics_attr_setrgba);
		CLASS_ATTR_STYLE(c, n, 0, "rgba");
		const Color &k = theme_at(0)[i];
		char def[128];
		snprintf(def, sizeof def, "%.4f %.4f %.4f %.4f", k.r, k.g, k.b, k.a);
		CLASS_ATTR_DEFAULT_SAVE_PAINT(c, n, 0, def);
	}

	CLASS_ATTR_RGBA(c, "promptcolor", 0, t_mxrepl, promptcolor);
	CLASS_ATTR_STYLE_LABEL(c, "promptcolor", 0, "rgba", "Prompt Color");
	{
		const Color &k = theme_at(0)[RoleComment];
		char def[128];
		snprintf(def, sizeof def, "%.4f %.4f %.4f %.4f", k.r, k.g, k.b, k.a);
		CLASS_ATTR_DEFAULT_SAVE_PAINT(c, "promptcolor", 0, def);
	}

	CLASS_ATTR_DEFAULT(c, "patching_rect", 0, "0. 0. 420. 220.");

	if (s_spec.init)
		s_spec.init(c);
	class_register(CLASS_BOX, c);
	s_class = c;
	return c;
}
