// SPDX-License-Identifier: MIT
/* mxrepl.h -- the jbox console: a transcript above an input, run by a language
 * adapter. Behaviour: py's docs/dev/py_repl-spec.md, section 3, with the
 * Python parts moved behind `mxc::repl::Language`.
 *
 * An adapter external, in ext_main:
 *
 *   1. subclasses `mxc::repl::Language`: its input grammar, the link to its
 *      engine object, runs, completeness, completion and interrupt;
 *   2. optionally extends `t_mxrepl` (first member) for its own attributes;
 *   3. fills a `mxc::repl::Spec` and calls `mxc::repl::register_class`.
 *
 * The box owns the rest: transcript, history, keys, mouse, painting, themes,
 * persistence. Its types live in mxc::repl, apart from the editor's mxc::State. */

#pragma once

#include "ext.h"
#include "ext_obex.h"
#include "jgraphics.h"
#include "jpatcher_api.h"

#include "mxcode/core/chars.h"
#include "mxcode/core/completion.h"
#include "mxcode/core/editor.h"
#include "mxcode/core/layout.h"
#include "mxcode/core/palette.h"
#include "mxcode/core/words.h"
#include "mxcode/max/repl/platform/keys.h"
#include "mxcode/repl/history.h"
#include "mxcode/repl/stack.h"
#include "mxcode/repl/submit.h"
#include "mxcode/repl/transcript.h"
#include "mxcode/syntax/syntax.h"

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

struct t_mxrepl;

namespace mxc {

std::array<const char *, RoleCount> default_color_attrs(); /* mxcode.h: "bgcolor", ..., "warningcolor" */

namespace repl {

enum class Link { Ok, NotFound, Mismatch };
enum class RunStatus { Ok, Error, Interrupted, Busy, Refused };

/* Per-box language behaviour. Created after the box's state and before its
 * attributes are applied; deleted in free. Every call is on the main thread,
 * except the function interrupter() returns. */
class Language {
  public:
	explicit Language(t_mxrepl *x) : x(x) {}
	virtual ~Language() = default;

	/* A new highlighter; the box keeps two, for the input and for input spans of the transcript. */
	virtual std::unique_ptr<Syntax> make_syntax() = 0;

	/* State of the link to the engine. Called on every use, so it must not
	 * keep a pointer to an object that can be freed. */
	virtual Link link() = 0;
	/* Title bar, right: the target, and the link state when it is not Ok. */
	virtual std::string title_right() = 0;
	/* Transcript line when a submit finds no link. */
	virtual std::string unlinked(Link link) = 0;

	/* Whether `code` is a complete unit. Unknown: Return submits. */
	virtual Completeness completeness(const std::string &code) { return Completeness::Unknown; }
	/* Runs `code` (non-empty, trimmed, '\n' line ends), appending output to
	 * `out`. Called only when link() is Ok. Nothing repaints during the call. */
	virtual RunStatus run(const std::string &code, Transcript &out) = 0;
	/* Called once before each run: a function the Ctrl+C monitor thread
	 * calls per press during the run. Empty: Ctrl+C cannot stop a run. */
	virtual std::function<void()> interrupter() { return {}; }

	/* Completion on Tab. name_start: where the name ending at `caret` begins
	 * (default: back over Spec::chars tail characters). names: candidates for
	 * that prefix; each replaces the whole prefix. local_words: also offer
	 * words from the transcript and input. trigger_char: a non-word byte that
	 * continues a name (Python's '.'), for Tab and popup refiltering. */
	virtual int name_start(const std::string &text, int caret);
	virtual std::vector<CompletionItem> names(const std::string &prefix) { return {}; }
	virtual bool local_words(const std::string &prefix) { return true; }
	virtual bool trigger_char(char c) { return false; }

	/* The target attribute changed. */
	virtual void on_target_changed() {}

  protected:
	t_mxrepl *x;
};

struct Spec {
	const char *name = nullptr;              /* class name, e.g. "py_repl"; also the title bar, left */
	long size = 0;                           /* sizeof the adapter struct; 0 = sizeof(t_mxrepl) */
	Language *(*create)(t_mxrepl *x) = nullptr;
	void (*init)(t_class *c) = nullptr;      /* adds the adapter's methods and attributes */

	const char *target_attr = "target";      /* symbol attribute naming the engine object */
	const char *target_label = nullptr;     /* inspector label; null = the attribute name */
	const char *target_default = "";
	const char *save_prefix = nullptr;       /* jsave keys <prefix>_input, <prefix>_history; null = name */
	const char *prompt = ">>>";              /* first input line; at most 3 cells */
	const char *continuation = "...";        /* later input lines */
	const char *interrupt_text = "interrupted"; /* Ctrl+C while idle */
	const char *assist = "run <code>, clear, history clear, attributes";
	WordChars chars = kIdentChars;
	std::array<const char *, RoleCount> color_attrs = default_color_attrs();
};

const Spec &spec();
t_class *register_class(const Spec &s); /* from ext_main */

/* ---- for adapters ---- */

void set_vocabulary(t_mxrepl *x, std::vector<CompletionItem> items); /* Tab words that need no link */
/* After output that arrives once run() has returned: ends its line, scrolls to it, repaints. */
void show_end(t_mxrepl *x);
std::string sym_str(t_symbol *s);
/* Message arguments as code: one symbol verbatim, else atoms joined with spaces. */
std::string code_text(long argc, t_atom *argv);

/* ---- internal, shared by the box's files ---- */

/* Font metrics, measured once per font size. */
struct Metrics {
	double size = -1;
	double cw = 7, lh = 15, base = 12; /* cell width, line height, baseline from row top */
	t_jfont *font = nullptr;
};

/* Box-local geometry. */
struct Geom {
	double w = 0, h = 0;
	double title_h = 0;
	double prompt_x = 0;
	double text_x = 0, text_r = 0; /* row cell 0 and the right edge */
	double view_y = 0, view_h = 0; /* rows area */
	double sb_x = 0;               /* scroll bar left edge */
	int cols = 0;                  /* wrap width in cells, 0 = no wrap */
};

enum Part { PartTranscript = 0, PartInput = 1 };

/* C++ state of one box; owned by t_mxrepl. */
struct State {
	explicit State(WordChars chars) : words(chars), comp(chars) {}

	long id = 0;

	/* Transcript: the model, and an Editor mirror for layout and selection. */
	Transcript tr;
	Editor tr_ed; /* before tr_layout: Layout points to it */
	Layout tr_layout;
	int tr_rev = -1; /* tr revision mirrored into tr_ed */

	Editor in_ed; /* before in_layout */
	Layout in_layout;
	std::unique_ptr<Syntax> in_syntax;

	/* Input spans of the transcript, tokenized once, keyed by their text. */
	std::unique_ptr<Syntax> scratch;
	int scratch_rev = 0;
	std::unordered_map<std::string, std::vector<std::vector<Token>>> tokens;

	Stack stack;
	History hist;
	Words words;
	int words_rev = 0;
	CompletionSession comp;
	Metrics m;
	double box_w = 420, box_h = 220;
	int goal = -1;
	int focus = PartInput;

	bool ready = false;
	bool focused = false;
	bool running = false;
	unsigned run_end = 0; /* systime_ms: a queued Ctrl+C after a run is dropped */

	InterruptMonitor monitor;

	/* Mouse. */
	bool selecting = false, thumb_drag = false;
	int sel_part = PartInput;
	double thumb_grab = 0;
	double mouse_x = 0, mouse_y = 0;
	int clicks = 0;
	unsigned click_t = 0;
	double click_x = 0, click_y = 0;
	bool autoscroll = false;
	t_clock *scroll_clock = nullptr;
};

constexpr double kPadY = 4;    /* scroll pad above the first and below the last row */
constexpr double kPadX = 6;    /* inset of the prompt from the box edge */
constexpr double kScrollW = 7; /* scroll bar width */
constexpr int kPromptCells = 4;
constexpr int kPopupRows = 8;
constexpr int kSavedHistory = 200;

/* box.cpp */
t_mxrepl *find_box(long id); /* null once freed */
void ensure_metrics(t_mxrepl *x);
Geom geometry(t_mxrepl *x, double w, double h);
Geom sync_layout(t_mxrepl *x); /* mirror, layouts and stack brought up to date */
void view_size(t_mxrepl *x, t_object *patcherview);
t_jrgba color(t_mxrepl *x, int role, double alpha_mul = 1);
void redraw(t_mxrepl *x);
void reveal_caret(t_mxrepl *x);
Editor &part_editor(t_mxrepl *x, int part);
Layout &part_layout(t_mxrepl *x, int part);
Completeness completeness(t_mxrepl *x, const std::string &code);
void submit_input(t_mxrepl *x); /* Return: the input becomes a run */
void submit_code(t_mxrepl *x, const std::string &code);
void interrupt_input(t_mxrepl *x); /* Ctrl+C while idle */
bool continues_name(t_mxrepl *x, char c); /* a name character, or the language's trigger */
bool complete_open(t_mxrepl *x);
void complete_accept(t_mxrepl *x);
void history_step(t_mxrepl *x, bool up); /* replaces the input */
void clear_transcript(t_mxrepl *x);
void paste(t_mxrepl *x);
void copy(t_mxrepl *x, bool cut);
int cells_between(const std::string &s, int a, int b);
const std::vector<std::vector<Token>> &span_tokens(t_mxrepl *x, const std::string &code);

/* paint.cpp */
void paint(t_mxrepl *x, t_object *patcherview);
void getdrawparams(t_mxrepl *x, t_object *patcherview, t_jboxdrawparams *params);

/* input.cpp */
long key(t_mxrepl *x, t_object *patcherview, long keycode, long modifiers, long textcharacter);
void mousedown(t_mxrepl *x, t_object *patcherview, t_pt pt, long modifiers);
void mousedrag(t_mxrepl *x, t_object *patcherview, t_pt pt, long modifiers);
void mouseup(t_mxrepl *x, t_object *patcherview, t_pt pt, long modifiers);
void mouseenter(t_mxrepl *x, t_object *patcherview, t_pt pt, long modifiers);
void mousemove(t_mxrepl *x, t_object *patcherview, t_pt pt, long modifiers);
void mouseleave(t_mxrepl *x, t_object *patcherview, t_pt pt, long modifiers);
void mousewheel(t_mxrepl *x, t_object *patcherview, t_pt pt, long modifiers, double dx, double dy);
void scroll_tick(t_mxrepl *x);

} // namespace repl
} // namespace mxc

struct t_mxrepl {
	t_jbox box;
	mxc::repl::State *st;
	mxc::repl::Language *lang;

	/* Attributes. */
	t_symbol *target; /* named by Spec::target_attr */
	t_symbol *theme;
	double fontsize;
	long tabwidth;
	long autoclose, completion, wrap, titlebar, savehistory;
	long maxlines;
	double scrollspeed;
	t_jrgba colors[mxc::RoleCount];
	t_jrgba promptcolor; /* not a palette role: follows the theme's comment color */
};
