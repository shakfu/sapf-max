// SPDX-License-Identifier: MIT
/* box.cpp -- the Max class: attributes, lifecycle, files, snippets and
 * evaluation. Painting and input live in paint.cpp and input.cpp. */

#include "mxcode/max/mxcode.h"

#include "ext_systime.h"
#include "jpatcher_syms.h"
#include "mxcode/core/paths.h"
#include "mxcode/max/platform/clipboard.h"
#include "mxcode/max/platform/filedialog.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <system_error>
#include <unordered_map>

using namespace mxc;

static Spec s_spec;
static t_class *s_class = nullptr;
static long s_next_id = 1;
static t_symbol *s_key_text, *s_key_caret, *s_key_scroll; /* jsave keys: <name>_text, ... */

const Spec &mxc::spec() { return s_spec; }

std::array<const char *, RoleCount> mxc::default_color_attrs() {
	return {"bgcolor",	   "textcolor",	   "selcolor",	   "caretcolor",   "curlinecolor",	"keywordcolor",
			"builtincolor", "functioncolor", "typecolor",	   "metacolor",	   "stringcolor",	"escapecolor",
			"numbercolor",  "specialcolor",  "commentcolor", "bracketcolor", "operatorcolor", "matchcolor",
			"blinkcolor",   "barcolor",	   "barhighlight", "errorcolor",   "warningcolor"};
}

/* Live boxes by id: deferred callbacks look boxes up here, never by raw pointer. */
static std::unordered_map<long, t_mxcode *> &boxes() {
	static auto *m = new std::unordered_map<long, t_mxcode *>;
	return *m;
}

t_mxcode *mxc::find_box(long id) {
	auto it = boxes().find(id);
	return it == boxes().end() ? nullptr : it->second;
}

/* ---- small helpers ---- */

std::string mxc::sym_str(t_symbol *s) { return s && s->s_name ? s->s_name : ""; }

/* HOME, else USERPROFILE (Windows sets only that), with '/' separators. */
std::string mxc::home_dir() {
	const char *h = getenv("HOME");
	if (!h || !*h)
		h = getenv("USERPROFILE");
	std::string s = h ? h : "";
	std::replace(s.begin(), s.end(), '\\', '/');
	return s;
}

std::string mxc::resolve(t_symbol *s) {
	const std::string p = expand_home(home_dir(), posix_path(unquote(sym_str(s))));
	if (p.empty() || is_absolute_path(p))
		return p;
	/* A relative name: Max's search path, which includes the folder of a patcher
	 * while it loads. Copied: locatefile_extended rewrites its argument. */
	char name[MAX_PATH_CHARS], full[MAX_PATH_CHARS];
	strncpy_zero(name, p.c_str(), MAX_PATH_CHARS);
	short vol = 0;
	t_fourcc type = 0;
	if (locatefile_extended(name, &vol, &type, nullptr, 0) == 0 &&
		path_toabsolutesystempath(vol, name, full) == MAX_ERR_NONE)
		return full;
	return p;
}

std::string mxc::basename_of(const std::string &path) {
	const size_t k = path.find_last_of("/\\");
	return k == std::string::npos ? path : path.substr(k + 1);
}

std::string mxc::join_atoms(long argc, t_atom *argv) {
	std::string out;
	for (long i = 0; i < argc; ++i) {
		if (i)
			out += ' ';
		char buf[64];
		switch (atom_gettype(argv + i)) {
		case A_SYM:
			out += sym_str(atom_getsym(argv + i));
			break;
		case A_LONG:
			snprintf(buf, sizeof buf, "%lld", (long long)atom_getlong(argv + i));
			out += buf;
			break;
		case A_FLOAT:
			snprintf(buf, sizeof buf, "%g", atom_getfloat(argv + i));
			out += buf;
			break;
		default:
			break;
		}
	}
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

bool mxc::read_file(const std::string &path, std::string *out) {
	std::ifstream f(fs_path(path), std::ios::binary);
	if (!f)
		return false;
	std::ostringstream ss;
	ss << f.rdbuf();
	if (f.bad())
		return false;
	*out = ss.str();
	return true;
}

bool mxc::write_file(const std::string &path, const std::string &text) {
	std::ofstream f(fs_path(path), std::ios::binary | std::ios::trunc);
	if (!f)
		return false;
	f.write(text.data(), (std::streamsize)text.size());
	f.close();
	return !f.fail();
}

static bool stat_file(const std::string &path, long long *mtime, long long *size) {
	std::error_code ec;
	const auto p = fs_path(path);
	const auto t = std::filesystem::last_write_time(p, ec);
	if (ec)
		return false;
	const auto n = std::filesystem::file_size(p, ec);
	if (ec)
		return false;
	*mtime = (long long)t.time_since_epoch().count();
	*size = (long long)n;
	return true;
}

void mxc::post_lines(t_mxcode *x, const std::string &head, const std::string &body) {
	std::istringstream ss(body);
	std::string line;
	bool first = true;
	while (std::getline(ss, line)) {
		if (first)
			object_error((t_object *)x, "%s%s", head.c_str(), line.c_str());
		else
			object_error((t_object *)x, "  %s", line.c_str());
		first = false;
	}
	if (first)
		object_error((t_object *)x, "%s", head.c_str());
}

int mxc::cells_between(const std::string &s, int a, int b) {
	int n = 0;
	for (int p = a; p < b && p < (int)s.size(); p = utf8_next(s, p))
		++n;
	return n;
}

void mxc::redraw(t_mxcode *x) { jbox_redraw((t_jbox *)x); }

t_jrgba mxc::color(t_mxcode *x, int role, double alpha_mul) {
	t_jrgba c = x->colors[role];
	c.alpha *= alpha_mul;
	return c;
}

/* ---- Language defaults ---- */

bool Language::key(long keycode, bool cmd, bool shift, bool alt) {
	if (keycode != JKEY_RETURN || !(cmd || shift))
		return false;
	evaluate(x, cmd && shift ? EvalModeDocument : cmd ? EvalModeBlock : EvalModeLine);
	return true;
}

void Language::emit(const std::string &code, const EvalSpan &span, EvalMode mode, int action) {
	t_atom a;
	atom_setsym(&a, gensym(code.c_str()));
	outlet_anything((t_outlet *)x->outlet, gensym(s_spec.eval_selector), 1, &a);
}

std::vector<Mark> Language::marks() {
	State &st = *x->st;
	if (mErrorsRev != st.ed.revision()) {
		syntax().update(st.ed.text(), st.ed.revision());
		mErrors = syntax().errors();
		mErrorsRev = st.ed.revision();
	}
	return mErrors;
}

std::string Language::title_right() { return s_spec.label; }
std::string Language::title_name() { return basename_of(sym_str(x->file)); }
std::string Language::hint() { return s_spec.hint; }
bool Language::complete(bool trigger_only) { return !trigger_only && complete_local(x); }
std::string Language::drop_text(const std::vector<std::string> &names) { return mxc::drop_text(home_dir(), names); }
std::string Language::save_ext() { return s_spec.ext; }

/* ---- metrics and geometry ---- */

void mxc::ensure_metrics(t_mxcode *x) {
	Metrics &m = x->st->m;
	const double size = std::max(6.0, std::min(48.0, x->fontsize));
	if (m.font && m.size == size)
		return;
	if (m.font)
		jfont_destroy(m.font);
	m.font = jfont_create(kMonoFont, JGRAPHICS_FONT_SLANT_NORMAL, JGRAPHICS_FONT_WEIGHT_NORMAL, size);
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

Geom mxc::geometry(t_mxcode *x, double w, double h) {
	ensure_metrics(x);
	const Metrics &m = x->st->m;
	Geom g;
	g.w = w;
	g.h = h;
	g.title_h = !x->titlebar ? 0 : x->lang->actions().empty() ? m.lh : m.lh + 8;
	g.status_h = x->statusbar ? m.lh + 4 : 0;
	if (x->linenumbers) {
		int n = x->st->ed.line_count(), d = 1;
		while (n >= 10) {
			n /= 10;
			++d;
		}
		g.gutter_w = std::max(d, 2) * m.cw + 2 * kPadX;
	}
	g.text_x = g.gutter_w + kPadX;
	g.sb_x = w - kScrollW;
	g.text_r = g.sb_x - 2; /* always reserves the scroll bar */
	g.view_y = g.title_h;
	g.view_h = std::max(0.0, h - g.title_h - g.status_h);
	g.cols = x->wrap ? std::max(1, (int)std::floor((g.text_r - g.text_x) / m.cw)) : 0;
	return g;
}

std::vector<Button> mxc::title_buttons(t_mxcode *x, const Geom &g) {
	if (g.title_h <= 0)
		return {};
	return place_buttons(x->lang->actions(), kPadX, g.w - kPadX, x->st->m.cw, 7, 5);
}

Geom mxc::sync_layout(t_mxcode *x) {
	State &st = *x->st;
	const Geom g = geometry(x, st.box_w, st.box_h);
	st.layout.update(st.ed, g.cols);
	st.layout.set_view(g.view_h, st.m.lh, kPadY);
	if (x->wrap)
		st.hscroll = 0;
	return g;
}

void mxc::view_size(t_mxcode *x, t_object *patcherview) {
	t_rect r;
	if (patcherview && jbox_get_rect_for_view((t_object *)x, patcherview, &r) == MAX_ERR_NONE) {
		x->st->box_w = r.width;
		x->st->box_h = r.height;
	}
}

void mxc::reveal_caret(t_mxcode *x) {
	State &st = *x->st;
	const Geom g = sync_layout(x);
	st.layout.ensure_row_visible(st.layout.row_of(st.ed.caret()));
	if (!x->wrap) {
		const double cx = st.ed.cells_before(st.ed.caret()) * st.m.cw;
		const double area = std::max(st.m.cw, g.text_r - g.text_x);
		if (cx - st.hscroll > area - st.m.cw)
			st.hscroll = cx - area + st.m.cw;
		if (cx < st.hscroll)
			st.hscroll = std::max(0.0, cx - area / 3);
	}
}

/* ---- change notifications ---- */

static void set_dirty(t_mxcode *x) {
	if (t_object *p = jbox_get_patcher((t_object *)x))
		jpatcher_set_dirty(p, 1);
}

void mxc::after_move(t_mxcode *x) { x->lang->on_move(); }

void mxc::after_edit(t_mxcode *x) {
	State &st = *x->st;
	st.goal = -1;
	set_dirty(x);
	if (x->autowrite && !unquote(sym_str(x->file)).empty()) { /* no file search per keystroke */
		st.write_pending = true;
		clock_fdelay(st.write_clock, 400);
	}
	x->lang->on_edit();
}

/* ---- actions ---- */

/* Class level: an action may free the box that asked for it. */
static t_qelem *s_action_qelem = nullptr;
static std::vector<std::pair<long, int>> s_actions; /* box id, action id; main thread */

static void run_actions(void *) {
	const auto pending = std::move(s_actions);
	s_actions.clear();
	for (const auto &p : pending)
		if (t_mxcode *x = find_box(p.first))
			x->lang->action(p.second);
}

void mxc::queue_action(t_mxcode *x, int id) {
	s_actions.emplace_back(x->st->id, id);
	qelem_set(s_action_qelem);
}

/* ---- clocks ---- */

static void write_now(t_mxcode *x) {
	State &st = *x->st;
	st.write_pending = false;
	const std::string path = resolve(x->file);
	if (path.empty())
		return;
	if (!write_file(path, st.ed.text()))
		object_error((t_object *)x, "cannot write %s", path.c_str());
}

static void write_tick(t_mxcode *x) {
	if (x->st->write_pending)
		write_now(x);
}

static void blink_tick(t_mxcode *x) {
	State &st = *x->st;
	if (!st.blinking)
		return;
	if ((double)(systime_ms() - st.blink_t0) < (double)x->blinkduration)
		clock_fdelay(st.blink_clock, 25);
	else
		st.blinking = false;
	redraw(x);
}

/* Editing helpers below leave notifications to the caller (finish() in input.cpp). */

/* ---- completion ---- */

bool mxc::complete_local(t_mxcode *x) {
	State &st = *x->st;
	const std::string &t = st.ed.text();
	const int caret = st.ed.caret();
	int ws = caret;
	while (ws > 0 && s_spec.chars.tail(t[(size_t)ws - 1]))
		--ws;
	if (ws == caret)
		return false;
	st.words.sync(t, st.ed.revision());
	return st.comp.open(t, caret, st.words.query(t.substr((size_t)ws, (size_t)(caret - ws)), 200));
}

bool mxc::open_completion(t_mxcode *x, std::vector<CompletionItem> items) {
	State &st = *x->st;
	return !items.empty() && st.comp.open(st.ed.text(), st.ed.caret(), std::move(items));
}

void mxc::set_vocabulary(t_mxcode *x, std::vector<CompletionItem> items) {
	x->st->words.set_vocabulary(std::move(items));
	x->st->comp.close();
}

void mxc::complete_accept(t_mxcode *x) {
	State &st = *x->st;
	const CompletionEdit e = st.comp.accept();
	if (e.start < 0 || x->readonly)
		return;
	st.ed.select(e.start, e.end);
	st.ed.insert(e.text);
}

/* ---- clipboard ---- */

void mxc::paste(t_mxcode *x) {
	State &st = *x->st;
	const std::string s = normalize_newlines(clipboard_text());
	if (!s.empty() && !x->readonly)
		st.ed.insert(s);
}

void mxc::copy(t_mxcode *x, bool cut) {
	State &st = *x->st;
	if (!st.ed.has_selection())
		return;
	set_clipboard_text(st.ed.selected_text());
	if (cut && !x->readonly)
		st.ed.insert("");
}

/* ---- snippets ---- */

static void snippets_load(t_mxcode *x) {
	State &st = *x->st;
	st.snips = Snippets();
	st.snip_path = resolve(x->snippets);
	st.snip_mtime = 0;
	st.snip_size = -1;
	if (st.snip_path.empty())
		return;
	std::string text;
	if (!read_file(st.snip_path, &text)) {
		object_error((t_object *)x, "snippets: cannot read %s", st.snip_path.c_str());
		return;
	}
	stat_file(st.snip_path, &st.snip_mtime, &st.snip_size);
	st.snips = snippets::parse(text);
	object_post((t_object *)x, "snippets: %ld entries from %s", (long)st.snips.size(), st.snip_path.c_str());
	auto list = [](const std::vector<std::string> &v) {
		std::string s;
		for (const auto &k : v)
			s += " " + k;
		return s;
	};
	if (!st.snips.duplicates.empty())
		object_warn((t_object *)x, "snippets: duplicate keys (first wins):%s", list(st.snips.duplicates).c_str());
	if (!st.snips.empty.empty())
		object_warn((t_object *)x, "snippets: empty keys ignored:%s", list(st.snips.empty).c_str());
}

static void snippets_refresh(t_mxcode *x) {
	State &st = *x->st;
	long long mtime = 0, size = -1;
	if (st.snip_path != resolve(x->snippets) || !stat_file(st.snip_path, &mtime, &size) || mtime != st.snip_mtime ||
		size != st.snip_size)
		snippets_load(x);
}

static void expand_snippet(t_mxcode *x, EvalSpan sp, const std::string &key) {
	State &st = *x->st;
	snippets_refresh(x);
	const std::string *body = st.snips.find(key);
	if (!body) {
		std::string keys;
		for (const auto &k : st.snips.keys())
			keys += " " + k;
		object_error((t_object *)x, "snippets: no '%s'; available:%s", key.c_str(), keys.empty() ? " (none)" : keys.c_str());
		return;
	}
	if (x->readonly) {
		object_error((t_object *)x, "readonly: snippet not expanded");
		return;
	}
	/* Keep the line's indentation and give it to every following body line. */
	const std::string &t = st.ed.text();
	const int line = st.ed.line_of(sp.start);
	const int ls = st.ed.line_start(line);
	const std::string lt = st.ed.line_text(line);
	const int lw = leading_ws(lt);
	int start = sp.start, end = sp.end;
	if (start <= ls + lw)
		start = ls + lw;
	while (end > start && (t[(size_t)end - 1] == '\n' || t[(size_t)end - 1] == ' ' || t[(size_t)end - 1] == '\t'))
		--end;
	const std::string prefix = lt.substr(0, (size_t)lw);
	std::string out;
	for (size_t i = 0; i < body->size(); ++i) {
		out += (*body)[i];
		if ((*body)[i] == '\n' && i + 1 < body->size() && (*body)[i + 1] != '\n')
			out += prefix;
	}
	st.ed.select(start, end);
	st.ed.insert(out);
	post("-> %s", key.c_str());
}

/* ---- evaluation ---- */

void mxc::flash(t_mxcode *x, const EvalSpan &sp) {
	State &st = *x->st;
	if (!x->blink)
		return;
	st.blinking = true;
	st.blink_start = sp.start;
	st.blink_end = sp.end;
	st.blink_t0 = systime_ms();
	clock_fdelay(st.blink_clock, 25);
}

void mxc::evaluate(t_mxcode *x, EvalMode mode, int action) {
	State &st = *x->st;
	Syntax &syn = x->lang->syntax();
	st.comp.close();
	syn.update(st.ed.text(), st.ed.revision());
	const EvalSpan sp = syn.eval_span(st.ed.caret(), st.ed.sel_start(), st.ed.sel_end(), mode);
	std::string code;
	if (sp.has_value())
		code = st.ed.text().substr((size_t)sp.start, (size_t)(sp.end - sp.start));
	if (code.find_first_not_of(" \t\n") == std::string::npos) {
		object_post((t_object *)x, "nothing to evaluate");
		return;
	}
	std::string key;
	if (s_spec.snippets && !sym_str(x->snippets).empty() && snippets::match(code, &key)) {
		expand_snippet(x, sp, key);
		return;
	}
	flash(x, sp);
	x->lang->emit(code, sp, mode, action);
}

/* ---- files ---- */

static void reset_text(t_mxcode *x, const std::string &text, const std::string &path) {
	State &st = *x->st;
	st.ed.reset(normalize_newlines(text));
	st.comp.close();
	st.layout.set_scroll(0);
	st.hscroll = 0;
	st.goal = -1;
	st.blinking = false;
	x->lang->on_text_reset(path);
}

void mxc::replace_text(t_mxcode *x, const std::string &text, bool undo) {
	State &st = *x->st;
	const std::string t = normalize_newlines(text);
	if (!undo)
		reset_text(x, t, "");
	else if (t != st.ed.text()) {
		/* Only the part that differs: undo selects what it restores. */
		const std::string &old = st.ed.text();
		const int caret = st.ed.caret(), n = (int)std::min(old.size(), t.size());
		int head = 0, tail = 0;
		while (head < n && old[(size_t)head] == t[(size_t)head])
			++head;
		head = utf8_snap(old, head);
		while (tail < n - head && old[old.size() - 1 - (size_t)tail] == t[t.size() - 1 - (size_t)tail])
			++tail;
		while (tail > 0 && utf8_snap(old, (int)old.size() - tail) != (int)old.size() - tail)
			--tail;
		st.comp.close();
		st.ed.select(head, (int)old.size() - tail);
		st.ed.insert(t.substr((size_t)head, t.size() - (size_t)head - (size_t)tail));
		st.ed.set_caret(caret);
		after_edit(x);
		reveal_caret(x);
	}
	redraw(x);
}

/* Reads @file into the editor; on failure the document is unchanged. */
static bool load_file(t_mxcode *x) {
	const std::string path = resolve(x->file);
	std::string text;
	if (!read_file(path, &text)) {
		object_error((t_object *)x, "cannot read %s", path.c_str());
		return false;
	}
	reset_text(x, text, path);
	return true;
}

static void set_file_quiet(t_mxcode *x, const std::string &path) {
	x->st->no_reload = true;
	object_attr_setsym(x, gensym("file"), gensym(path.c_str()));
	x->st->no_reload = false;
}

void mxc::menu_save(t_mxcode *x) {
	State &st = *x->st;
	std::string path = resolve(x->file);
	const bool ask = path.empty();
	if (ask) {
		const std::string ext = x->lang->save_ext();
		path = save_dialog(ext.empty() ? "untitled" : "untitled." + ext, ext);
		if (path.empty())
			return;
	}
	if (!write_file(path, st.ed.text())) {
		object_error((t_object *)x, "cannot write %s", path.c_str());
		return;
	}
	if (!ask)
		st.write_pending = false;
	object_post((t_object *)x, "wrote %s", path.c_str());
	if (ask)
		set_file_quiet(x, path);
	redraw(x);
}

void mxc::menu_load(t_mxcode *x) {
	if (x->readonly)
		return;
	const std::string path = open_dialog();
	if (path.empty())
		return;
	std::string text;
	if (!read_file(path, &text)) {
		object_error((t_object *)x, "cannot read %s", path.c_str());
		return;
	}
	reset_text(x, text, path);
	x->st->write_pending = false;
	set_dirty(x);
	set_file_quiet(x, path);
	redraw(x);
}

/* ---- attribute setters ---- */

static void apply_theme(t_mxcode *x, const Theme &t, t_dictionary *keep) {
	for (int i = 0; i < RoleCount; ++i) {
		if (keep && dictionary_hasentry(keep, gensym(s_spec.color_attrs[(size_t)i])))
			continue;
		x->colors[i].red = t[i].r;
		x->colors[i].green = t[i].g;
		x->colors[i].blue = t[i].b;
		x->colors[i].alpha = t[i].a;
	}
}

static std::string theme_names() {
	std::string s;
	for (int i = 0; i < theme_count(); ++i)
		s += (i ? " " : "") + theme_at(i).name;
	return s;
}

static t_max_err theme_set(t_mxcode *x, void *attr, long argc, t_atom *argv) {
	const std::string name = join_atoms(argc, argv);
	const Theme *t = theme_find(name);
	if (!t) {
		object_error((t_object *)x, "unknown theme '%s'; available: %s", name.c_str(), theme_names().c_str());
		return MAX_ERR_GENERIC;
	}
	x->theme = gensym(t->name.c_str());
	if (x->st && x->st->ready) {
		apply_theme(x, *t, nullptr);
		for (int i = 0; i < RoleCount; ++i)
			object_attr_touch((t_object *)x, gensym(s_spec.color_attrs[(size_t)i]));
		redraw(x);
	}
	return MAX_ERR_NONE;
}

static t_max_err file_set(t_mxcode *x, void *attr, long argc, t_atom *argv) {
	x->file = gensym(join_atoms(argc, argv).c_str());
	if (!x->st || !x->st->ready)
		return MAX_ERR_NONE; /* new() loads after the saved text is known */
	if (!x->st->no_reload && x->autoload && !resolve(x->file).empty())
		load_file(x);
	x->lang->on_file_changed();
	redraw(x);
	return MAX_ERR_NONE;
}

static t_max_err snippets_set(t_mxcode *x, void *attr, long argc, t_atom *argv) {
	x->snippets = gensym(join_atoms(argc, argv).c_str());
	if (x->st)
		snippets_load(x);
	return MAX_ERR_NONE;
}

/* ---- messages ---- */

static void mxcode_themes(t_mxcode *x) {
	object_post((t_object *)x, "themes: %s (in use: %s)", theme_names().c_str(), sym_str(x->theme).c_str());
}

static void mxcode_assist(t_mxcode *x, void *b, long m, long a, char *s) {
	snprintf(s, 256, "%s", m == ASSIST_INLET ? s_spec.inlet_assist : s_spec.outlet_assist);
}

static t_max_err mxcode_notify(t_mxcode *x, t_symbol *s, t_symbol *msg, void *sender, void *data) {
	return jbox_notify((t_jbox *)x, s, msg, sender, data);
}

static void mxcode_focusgained(t_mxcode *x, t_object *patcherview) {
	x->st->focused = true;
	redraw(x);
}

static void mxcode_focuslost(t_mxcode *x, t_object *patcherview) {
	x->st->focused = false;
	x->st->comp.close();
	redraw(x);
}

/* ---- persistence ---- */

static void mxcode_jsave(t_mxcode *x, t_dictionary *d) {
	State &st = *x->st;
	dictionary_appendstring(d, s_key_text, st.ed.text().c_str());
	dictionary_appendlong(d, s_key_caret, st.ed.caret());
	dictionary_appendfloat(d, s_key_scroll, st.layout.scroll_y());
}

/* The text saved in the patcher, or null. */
static const char *saved_text(t_dictionary *d) {
	const char *s = nullptr;
	if (dictionary_getstring(d, s_key_text, &s) == MAX_ERR_NONE && s)
		return s;
	t_atom a;
	if (dictionary_getatom(d, s_key_text, &a) == MAX_ERR_NONE && atom_gettype(&a) == A_SYM)
		return atom_getsym(&a)->s_name;
	return nullptr;
}

/* Restores the saved caret and scroll. */
static void restore_view(t_mxcode *x, t_dictionary *d) {
	t_atom a;
	if (dictionary_getatom(d, s_key_caret, &a) == MAX_ERR_NONE)
		x->st->ed.set_caret((int)atom_getlong(&a));
	if (dictionary_getatom(d, s_key_scroll, &a) == MAX_ERR_NONE)
		x->st->layout.set_scroll(std::max(0.0, (double)atom_getfloat(&a)));
}

/* ---- new / free ---- */

static void set_defaults(t_mxcode *x) {
	x->theme = gensym(theme_at(0).name.c_str());
	x->fontsize = 12;
	x->tabwidth = 4;
	x->linenumbers = x->titlebar = x->matchbrackets = x->wrap = x->blink = 1;
	x->completion = x->autoclose = x->autoload = 1;
	x->statusbar = s_spec.statusbar ? 1 : 0;
	x->readonly = x->autowrite = 0;
	x->blinkduration = 500;
	x->scrollspeed = 3;
	x->file = gensym("");
	x->snippets = gensym("");
	apply_theme(x, theme_at(0), nullptr);
}

static void *mxcode_new(t_symbol *s, long argc, t_atom *argv) {
	t_dictionary *d = object_dictionaryarg(argc, argv);
	if (!d)
		return nullptr;
	t_mxcode *x = (t_mxcode *)object_alloc(s_class);
	if (!x)
		return nullptr;
	x->st = new State(s_spec.chars); /* before jbox_new: setters may run from there on */
	State &st = *x->st;
	st.id = s_next_id++;
	boxes()[st.id] = x;
	set_defaults(x);
	x->lang = s_spec.create(x); /* sets the adapter's attribute defaults */
	const long flags = JBOX_DRAWFIRSTIN | JBOX_TRANSPARENT | JBOX_DRAWINLAST | JBOX_HILITE | JBOX_GROWBOTH;
	jbox_new(&x->box, flags, argc, argv);
	x->box.b_firstin = (t_object *)x;
	x->outlet = outlet_new(x, nullptr);

	st.write_clock = (t_clock *)clock_new(x, (method)write_tick);
	st.blink_clock = (t_clock *)clock_new(x, (method)blink_tick);
	st.scroll_clock = (t_clock *)clock_new(x, (method)scroll_tick);

	attr_dictionary_process(x, d);
	if (const Theme *t = theme_find(sym_str(x->theme)))
		apply_theme(x, *t, d); /* colors in the dictionary keep their values */
	/* A found @file wins over the saved text, which stays as the fallback. The
	 * caret and scroll are restored only for the text they were saved with. */
	const char *saved = saved_text(d);
	const bool from_file = x->autoload && !resolve(x->file).empty() && load_file(x);
	if (!from_file && saved && *saved)
		st.ed.reset(normalize_newlines(saved));
	if (saved && st.ed.text() == normalize_newlines(saved))
		restore_view(x, d);
	st.ready = true;
	x->lang->on_ready();
	jbox_ready(&x->box);
	return x;
}

static void mxcode_free(t_mxcode *x) {
	State *st = x->st;
	if (st) {
		boxes().erase(st->id);
		for (t_clock *c : {st->write_clock, st->blink_clock, st->scroll_clock})
			if (c) {
				clock_unset(c);
				object_free(c);
			}
		if (st->write_pending)
			write_now(x);
	}
	delete x->lang; /* may still read the state */
	x->lang = nullptr;
	if (st && st->m.font)
		jfont_destroy(st->m.font);
	jbox_free(&x->box);
	delete st;
	x->st = nullptr;
}

/* ---- class ---- */

#define MXC_FLAG(name, member, def)                                                                                    \
	CLASS_ATTR_LONG(c, name, 0, t_mxcode, member);                                                                     \
	CLASS_ATTR_STYLE(c, name, 0, "onoff");                                                                             \
	CLASS_ATTR_DEFAULT_SAVE_PAINT(c, name, 0, def)

t_class *mxc::register_class(const Spec &spec) {
	s_spec = spec;
	const std::string n = spec.name;
	s_key_text = gensym((n + "_text").c_str());
	s_key_caret = gensym((n + "_caret").c_str());
	s_key_scroll = gensym((n + "_scroll").c_str());
	jpatcher_syms_init();
	s_action_qelem = (t_qelem *)qelem_new(nullptr, (method)run_actions);

	const long size = spec.size > 0 ? spec.size : (long)sizeof(t_mxcode);
	t_class *c = class_new(spec.name, (method)mxcode_new, (method)mxcode_free, size, 0L, A_GIMME, 0);
	c->c_flags |= CLASS_FLAG_NEWDICTIONARY;
	jbox_initclass(c, 0);

	class_addmethod(c, (method)mxc::paint, "paint", A_CANT, 0);
	class_addmethod(c, (method)mxc::getdrawparams, "getdrawparams", A_CANT, 0);
	class_addmethod(c, (method)mxc::key, "key", A_CANT, 0);
	class_addmethod(c, (method)mxc::mousedown, "mousedown", A_CANT, 0);
	class_addmethod(c, (method)mxc::mousedrag, "mousedrag", A_CANT, 0);
	class_addmethod(c, (method)mxc::mouseup, "mouseup", A_CANT, 0);
	class_addmethod(c, (method)mxc::mouseenter, "mouseenter", A_CANT, 0);
	class_addmethod(c, (method)mxc::mousemove, "mousemove", A_CANT, 0);
	class_addmethod(c, (method)mxc::mouseleave, "mouseleave", A_CANT, 0);
	class_addmethod(c, (method)mxc::mousewheel, "mousewheel", A_CANT, 0);
	class_addmethod(c, (method)mxc::acceptsdrag, "acceptsdrag_locked", A_CANT, 0);
	class_addmethod(c, (method)mxc::acceptsdrag, "acceptsdrag_unlocked", A_CANT, 0);
	class_addmethod(c, (method)mxc::dropfile, "dropfile", A_CANT, 0);
	class_addmethod(c, (method)mxcode_focusgained, "focusgained", A_CANT, 0);
	class_addmethod(c, (method)mxcode_focuslost, "focuslost", A_CANT, 0);
	class_addmethod(c, (method)mxcode_jsave, "jsave", A_CANT, 0);
	class_addmethod(c, (method)mxcode_notify, "notify", A_CANT, 0);
	class_addmethod(c, (method)mxcode_assist, "assist", A_CANT, 0);
	class_addmethod(c, (method)mxcode_themes, "themes", 0);

	CLASS_ATTR_SYM(c, "theme", 0, t_mxcode, theme);
	CLASS_ATTR_ACCESSORS(c, "theme", NULL, theme_set);
	CLASS_ATTR_ENUM(c, "theme", 0, theme_names().c_str());
	CLASS_ATTR_DEFAULT_SAVE_PAINT(c, "theme", 0, theme_at(0).name.c_str());

	CLASS_ATTR_DOUBLE(c, "fontsize", 0, t_mxcode, fontsize);
	CLASS_ATTR_FILTER_CLIP(c, "fontsize", 6, 48);
	CLASS_ATTR_DEFAULT_SAVE_PAINT(c, "fontsize", 0, "12");

	CLASS_ATTR_LONG(c, "tabwidth", 0, t_mxcode, tabwidth);
	CLASS_ATTR_FILTER_CLIP(c, "tabwidth", 1, 16);
	CLASS_ATTR_DEFAULT_SAVE_PAINT(c, "tabwidth", 0, "4");

	MXC_FLAG("linenumbers", linenumbers, "1");
	MXC_FLAG("titlebar", titlebar, "1");
	MXC_FLAG("matchbrackets", matchbrackets, "1");
	MXC_FLAG("wrap", wrap, "1");
	MXC_FLAG("blink", blink, "1");
	MXC_FLAG("completion", completion, "1");
	if (spec.statusbar) {
		MXC_FLAG("statusbar", statusbar, "1");
	}
	MXC_FLAG("autoclose", autoclose, "1");
	MXC_FLAG("autoload", autoload, "1");
	MXC_FLAG("readonly", readonly, "0");
	MXC_FLAG("autowrite", autowrite, "0");

	CLASS_ATTR_LONG(c, "blinkduration", 0, t_mxcode, blinkduration);
	CLASS_ATTR_FILTER_CLIP(c, "blinkduration", 50, 5000);
	CLASS_ATTR_DEFAULT_SAVE_PAINT(c, "blinkduration", 0, "500");

	CLASS_ATTR_DOUBLE(c, "scrollspeed", 0, t_mxcode, scrollspeed);
	CLASS_ATTR_FILTER_CLIP(c, "scrollspeed", 0.05, 50);
	CLASS_ATTR_DEFAULT_SAVE_PAINT(c, "scrollspeed", 0, "3");

	CLASS_ATTR_SYM(c, "file", 0, t_mxcode, file);
	CLASS_ATTR_ACCESSORS(c, "file", NULL, file_set);
	CLASS_ATTR_SAVE(c, "file", 0);

	if (spec.snippets) {
		CLASS_ATTR_SYM(c, "snippets", 0, t_mxcode, snippets);
		CLASS_ATTR_ACCESSORS(c, "snippets", NULL, snippets_set);
		CLASS_ATTR_SAVE(c, "snippets", 0);
	}

	for (int i = 0; i < RoleCount; ++i) {
		const char *an = spec.color_attrs[(size_t)i];
		class_addattr(c, attr_offset_array_new(an, gensym("float64"), 4, 0, (method)0L, (method)0L, 0,
											   (long)(calcoffset(t_mxcode, colors) + i * sizeof(t_jrgba))));
		CLASS_ATTR_ACCESSORS(c, an, NULL, jgraphics_attr_setrgba);
		CLASS_ATTR_STYLE(c, an, 0, "rgba");
		const Color &k = theme_at(0)[i];
		char def[128];
		snprintf(def, sizeof def, "%.4f %.4f %.4f %.4f", k.r, k.g, k.b, k.a);
		CLASS_ATTR_DEFAULT_SAVE_PAINT(c, an, 0, def);
	}

	char rect[64];
	snprintf(rect, sizeof rect, "0. 0. %g %g", spec.width, spec.height);
	CLASS_ATTR_DEFAULT(c, "patching_rect", 0, rect);

	if (spec.init)
		spec.init(c);
	class_register(CLASS_BOX, c);
	s_class = c;
	return c;
}
