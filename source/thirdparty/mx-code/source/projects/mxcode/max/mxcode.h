// SPDX-License-Identifier: MIT
/* mxcode.h -- the jbox code editor, specialised per language by an adapter.
 *
 * An adapter external does three things in ext_main:
 *
 *   1. subclasses `mxc::Language` for its grammar and its engine's messages;
 *   2. optionally extends `t_mxcode` (first member) for its own attributes;
 *   3. fills a `mxc::Spec` and calls `mxc::register_class`.
 *
 * Everything else (text, selection, undo, wrap, scroll, themes, completion
 * popup, snippets, @file, persistence, context menu, drops) lives here.
 * One class per external: the Spec is stored once. */

#pragma once

#include "ext.h"
#include "ext_obex.h"
#include "jgraphics.h"
#include "jpatcher_api.h"

#include "mxcode/core/buttons.h"
#include "mxcode/core/chars.h"
#include "mxcode/core/completion.h"
#include "mxcode/core/editor.h"
#include "mxcode/core/layout.h"
#include "mxcode/core/palette.h"
#include "mxcode/core/snippets.h"
#include "mxcode/core/words.h"
#include "mxcode/syntax/syntax.h"

#include <array>
#include <string>
#include <vector>

struct t_mxcode;

namespace mxc {

class Language;

/* Font metrics, measured once per font size. */
struct Metrics {
	double size = -1;
	double cw = 7, lh = 15, base = 12; /* cell width, line height, baseline from row top */
	t_jfont *font = nullptr;
};

/* Box-local geometry derived from the box size, metrics and attributes. */
struct Geom {
	double w = 0, h = 0;
	double title_h = 0, status_h = 0;
	double gutter_w = 0;
	double text_x = 0, text_r = 0; /* text area left edge (row cell 0) and right edge */
	double view_y = 0, view_h = 0; /* rows area */
	double sb_x = 0;               /* scroll bar left edge */
	int cols = 0;                  /* wrap width in cells, 0 = no wrap */
};

/* C++ state of one box; heap allocated, owned by t_mxcode. */
struct State {
	explicit State(WordChars chars) : words(chars), comp(chars) {}

	long id = 0; /* key in the box registry */

	Editor ed; /* declared before `layout`: Layout points to it */
	Layout layout;
	Words words;
	CompletionSession comp;
	Metrics m;
	double box_w = 420, box_h = 140; /* last known size (clocks have no view) */
	double hscroll = 0;              /* pixels, only when wrap is off */
	int goal = -1;                   /* goal cell for visual Up/Down */

	bool ready = false; /* new() finished */
	bool focused = false;
	bool no_reload = false; /* set @file without reading it */

	/* Snippets. */
	Snippets snips;
	std::string snip_path; /* resolved path of the loaded file */
	long long snip_mtime = 0, snip_size = -1;

	/* Clocks (owned, freed in free). */
	t_clock *write_clock = nullptr;  /* autowrite 400 ms after the last edit */
	t_clock *blink_clock = nullptr;  /* evaluation flash, every 25 ms */
	t_clock *scroll_clock = nullptr; /* autoscroll while drag-selecting */
	bool write_pending = false;

	/* Evaluation flash. */
	bool blinking = false;
	int blink_start = 0, blink_end = 0;
	unsigned blink_t0 = 0;

	/* Mouse. */
	bool selecting = false, thumb_drag = false;
	double thumb_grab = 0;
	double mouse_x = 0, mouse_y = 0;
	int clicks = 0;
	unsigned click_t = 0;
	double click_x = 0, click_y = 0;
	int hover_action = 0, pressed_action = 0; /* title bar buttons */
	bool autoscroll = false; /* scroll_clock armed */
};

/* One run of status bar text. */
struct StatusPart {
	std::string text;
	int role = RoleText;
	double alpha = 1;
};

/* Per-box language behaviour. Created after the box's defaults are set and
 * before its saved attributes are applied; deleted in free. */
class Language {
  public:
	explicit Language(t_mxcode *x) : x(x) {}
	virtual ~Language() = default;

	virtual Syntax &syntax() = 0;

	/* Runs before the editor's own keys; true = handled. Default:
	 * Cmd-Shift-Return document, Cmd-Return block, Shift-Return line, all
	 * with action 0. An override adds keys and returns Language::key() for
	 * the rest, so the common bindings stay the same in every adapter. */
	virtual bool key(long keycode, bool cmd, bool shift, bool alt);

	/* Sends evaluated code. `action` is the value given to evaluate().
	 * Default: `<Spec::eval_selector> <code>` as one symbol. */
	virtual void emit(const std::string &code, const EvalSpan &span, EvalMode mode, int action);

	/* Title bar: right-aligned label (default Spec::label), left name (default
	 * the @file base name). Empty-document hint (default Spec::hint), one
	 * row per '\n'. */
	virtual std::string title_right();
	virtual std::string title_name();
	virtual std::string hint();

	/* Title bar buttons, also listed in the context menu in place of Save and
	 * Load. Default: none. `action` runs on the main thread, after the event
	 * that chose it. */
	virtual std::vector<Action> actions() { return {}; }
	virtual void action(int id) {}

	/* Status bar text (needs Spec::statusbar). Empty: the message of the first
	 * mark on the caret line. */
	virtual std::vector<StatusPart> status() { return {}; }

	/* Diagnostics, underlined. Default: syntax().errors(), cached per revision. */
	virtual std::vector<Mark> marks();

	/* Completion. `trigger_char`: a non-word byte that opens completion when
	 * typed (Python's '.'). `complete(true)` is that case; `complete(false)` is
	 * Tab. Returns true when a popup opened or a request is pending. Default:
	 * local words on Tab. */
	virtual bool trigger_char(char c) { return false; }
	virtual bool complete(bool trigger_only);

	/* Finder drops. Default: accepted, inserted as string literals. */
	virtual bool accepts_drop() { return true; }
	virtual std::string drop_text(const std::vector<std::string> &names);

	/* Extension for the save panel, without the dot. Default Spec::ext. */
	virtual std::string save_ext();

	/* Notifications. */
	virtual void on_ready() {}        /* end of new(), saved text and @file loaded */
	virtual void on_edit() {}         /* text changed */
	virtual void on_move() {}         /* caret or selection moved, text unchanged */
	virtual void on_text_reset(const std::string &path) {} /* document replaced by the file at `path` */
	virtual void on_file_changed() {} /* @file set after new() */

  protected:
	t_mxcode *x;
	void invalidate_marks() { mErrorsRev = -1; } /* after a grammar change */

  private:
	std::vector<Mark> mErrors;
	int mErrorsRev = -1;
};

std::array<const char *, RoleCount> default_color_attrs(); /* "bgcolor", ..., "warningcolor" */

struct Spec {
	const char *name = nullptr;              /* class name, e.g. "py_code" */
	long size = 0;                           /* sizeof the adapter struct; 0 = sizeof(t_mxcode) */
	Language *(*create)(t_mxcode *x) = nullptr;
	void (*init)(t_class *c) = nullptr;      /* adds the adapter's methods and attributes */

	const char *label = "";                  /* title bar, right */
	const char *ext = "";                    /* save panel */
	const char *hint = "shift-ret line | cmd-ret block | cmd-shift-ret all";
	const char *eval_selector = "code";
	const char *inlet_assist = "messages and attributes";
	const char *outlet_assist = "code messages";
	const char *save_label = "Save";
	const char *save_as_label = "Save As...";
	const char *load_label = "Open...";
	double width = 420, height = 140;        /* default patching_rect size */
	WordChars chars = kIdentChars;
	bool statusbar = false;                  /* has @statusbar */
	bool snippets = false;                   /* has @snippets */
	std::array<const char *, RoleCount> color_attrs = default_color_attrs();
};

const Spec &spec();
t_class *register_class(const Spec &s); /* from ext_main */

/* ---- for adapters ---- */

t_mxcode *find_box(long id); /* null once freed */
void redraw(t_mxcode *x);
void queue_action(t_mxcode *x, int id); /* calls Language::action later */
/* undo: the change can be undone, and the caret keeps its offset. Else as if just loaded. */
void replace_text(t_mxcode *x, const std::string &text, bool undo = true);

/* Picks the span for `mode`, flashes it, expands a snippet or calls
 * Language::emit. */
void evaluate(t_mxcode *x, EvalMode mode, int action = 0);
void flash(t_mxcode *x, const EvalSpan &sp);

bool complete_local(t_mxcode *x);                                 /* popup from document words */
bool open_completion(t_mxcode *x, std::vector<CompletionItem> items); /* popup from given items */
void set_vocabulary(t_mxcode *x, std::vector<CompletionItem> items);

std::string sym_str(t_symbol *s);
std::string home_dir();
std::string resolve(t_symbol *s); /* attribute value -> filesystem path, via the search path */
std::string basename_of(const std::string &path);
std::string join_atoms(long argc, t_atom *argv);
bool read_file(const std::string &path, std::string *out);
bool write_file(const std::string &path, const std::string &text);
void post_lines(t_mxcode *x, const std::string &head, const std::string &body); /* object_error per line */

/* ---- internal, shared by the glue's files ---- */

void ensure_metrics(t_mxcode *x);
Geom geometry(t_mxcode *x, double w, double h);
Geom sync_layout(t_mxcode *x); /* layout updated to the last known size */
void view_size(t_mxcode *x, t_object *patcherview);
std::vector<Button> title_buttons(t_mxcode *x, const Geom &g);
t_jrgba color(t_mxcode *x, int role, double alpha_mul = 1);
void after_edit(t_mxcode *x);
void after_move(t_mxcode *x);
void reveal_caret(t_mxcode *x);
void complete_accept(t_mxcode *x);
void paste(t_mxcode *x);
void copy(t_mxcode *x, bool cut);
void menu_save(t_mxcode *x);
void menu_load(t_mxcode *x);
int cells_between(const std::string &s, int a, int b);

constexpr double kPadY = 4;    /* Layout pad above the first and below the last row */
constexpr double kPadX = 6;    /* text inset from the gutter */
constexpr double kScrollW = 7; /* scroll bar width */
constexpr int kPopupRows = 8;
#ifdef WIN_VERSION
constexpr const char *kMonoFont = "Consolas";
#else
constexpr const char *kMonoFont = "Menlo";
#endif

/* paint.cpp */
void paint(t_mxcode *x, t_object *patcherview);
void getdrawparams(t_mxcode *x, t_object *patcherview, t_jboxdrawparams *params);

/* input.cpp */
long key(t_mxcode *x, t_object *patcherview, long keycode, long modifiers, long textcharacter);
void mousedown(t_mxcode *x, t_object *patcherview, t_pt pt, long modifiers);
void mousedrag(t_mxcode *x, t_object *patcherview, t_pt pt, long modifiers);
void mouseup(t_mxcode *x, t_object *patcherview, t_pt pt, long modifiers);
void mouseenter(t_mxcode *x, t_object *patcherview, t_pt pt, long modifiers);
void mousemove(t_mxcode *x, t_object *patcherview, t_pt pt, long modifiers);
void mouseleave(t_mxcode *x, t_object *patcherview, t_pt pt, long modifiers);
void mousewheel(t_mxcode *x, t_object *patcherview, t_pt pt, long modifiers, double dx, double dy);
void scroll_tick(t_mxcode *x);
long acceptsdrag(t_mxcode *x, t_object *drag, t_object *view);
void dropfile(t_mxcode *x, t_object *drag, void *arg);

} // namespace mxc

struct t_mxcode {
	t_jbox box;
	void *outlet;
	mxc::State *st;
	mxc::Language *lang;

	/* Attributes. */
	t_symbol *theme;
	double fontsize;
	long tabwidth;
	long linenumbers, titlebar, matchbrackets, wrap, blink, completion, statusbar, autoclose, autoload;
	long readonly, autowrite;
	long blinkduration;
	double scrollspeed;
	t_symbol *file;
	t_symbol *snippets;
	t_jrgba colors[mxc::RoleCount];
};
