// SPDX-License-Identifier: MIT
/* words_test.cpp -- local completion source: scan, ranking, kinds. */

#include "test.h"

#include "mxcode/core/words.h"

using namespace mxc;
using std::string;

static string labels(const std::vector<CompletionItem> &v) {
	string o;
	for (const CompletionItem &it : v)
		o += (o.empty() ? "" : ",") + it.label;
	return o;
}

TEST(words_scan) {
	Words w;
	w.sync("foo = foo + bar_1\n_x = 1abc + 0x1f + a.b  # foo\n", 1);
	CHECK_EQ(w.count("foo"), 3); /* comments count: plain text scan */
	CHECK_EQ(w.count("bar_1"), 1);
	CHECK_EQ(w.count("_x"), 1);
	CHECK_EQ(w.count("abc"), 0); /* part of a number */
	CHECK_EQ(w.count("x1f"), 0);
	CHECK_EQ(w.count("a"), 1);
	CHECK_EQ(w.count("b"), 1);
	CHECK_EQ(w.count("1abc"), 0);
	Words u;
	u.sync("caf\xC3\xA9 x\xC3\xA9y", 1);
	CHECK_EQ(u.count("caf"), 1); /* identifiers are ASCII */
	CHECK_EQ(u.count("y"), 1);
}

TEST(words_sync_by_revision) {
	Words w;
	w.sync("alpha", 1);
	w.sync("alpha beta", 1); /* same revision: ignored */
	CHECK_EQ(w.scans(), 1);
	CHECK_EQ(w.count("beta"), 0);
	w.sync("beta", 2);
	CHECK_EQ(w.scans(), 2);
	CHECK_EQ(w.count("beta"), 1);
	CHECK_EQ(w.count("alpha"), 0); /* vanished words go */
	Words z;
	z.sync("q", 0); /* first sync always scans, even at revision 0 */
	CHECK_EQ(z.count("q"), 1);
}

static std::vector<CompletionItem> vocab() {
	std::vector<CompletionItem> v;
	auto add = [&](const char *name, const char *detail, int kind) {
		CompletionItem it;
		it.label = it.insert = name;
		it.detail = detail;
		it.kind = kind;
		v.push_back(it);
	};
	add("all", "A [B]  ->  X", Words::KindFunction);
	add("map", "A [P]  ->  B", Words::KindFunction);
	add("DEFINE", "", Words::KindKeyword);
	return v;
}

TEST(words_ranking) {
	Words w;
	w.set_vocabulary(vocab());
	w.sync("alpha alpha alphabet al alp alq", 1);
	/* freq desc, length asc, name; `al` itself excluded; builtin `all` has freq 0 */
	CHECK_EQ(labels(w.query("al", 0)), string("alpha,alp,alq,alphabet,all"));
	CHECK_EQ(labels(w.query("al", 2)), string("alpha,alp"));
	CHECK_EQ(labels(w.query("Al", 0)), string("")); /* case-sensitive */
	CHECK_EQ(labels(w.query("alphabet", 0)), string(""));
	CHECK_EQ(labels(w.query("zz", 0)), string(""));
}

TEST(words_vocabulary) {
	Words w;
	w.sync("", 1);
	CHECK_EQ(labels(w.query("ma", 0)), string(""));
	w.set_vocabulary(vocab()); /* forces a rescan at the same revision */
	w.sync("", 1);
	CHECK_EQ(w.scans(), 2);
	const auto m = w.query("ma", 0);
	CHECK_EQ(labels(m), string("map"));
	CHECK_EQ(m[0].kind, (int)Words::KindFunction);
	CHECK_EQ(m[0].detail, string("A [P]  ->  B"));
	CHECK_EQ(w.query("DEF", 0)[0].kind, (int)Words::KindKeyword);
	CHECK_EQ(w.count("map"), 0);
	CHECK_EQ((int)w.query("", 0).size(), 3);
}

TEST(words_items) {
	Words w;
	w.set_vocabulary(vocab());
	w.sync("mapper == [map] ;\nmap_ mapper", 1);
	const auto items = w.query("ma", 0);
	CHECK_EQ(labels(items), string("mapper,map,map_"));
	CHECK_EQ(items[0].kind, 1); /* document word */
	CHECK_EQ(items[1].kind, 3); /* builtin, counted in the document */
	CHECK_EQ(items[1].detail, string("A [P]  ->  B"));
	for (const CompletionItem &it : items) {
		CHECK_EQ(it.insert, it.label);
		CHECK_EQ(it.replace_start, -1);
		CHECK_EQ(it.replace_end, -1);
	}
}

/* Joy-style names: `-?!` may follow the first byte. */
static bool joy_tail(char c) { return ident_tail(c) || c == '-' || c == '?' || c == '!'; }

TEST(words_custom_chars) {
	Words w(WordChars{ident_head, joy_tail});
	w.sync("null? small? x-y set! -a 3-b in1", 1);
	CHECK_EQ(w.count("null?"), 1);
	CHECK_EQ(w.count("small?"), 1);
	CHECK_EQ(w.count("x-y"), 1);
	CHECK_EQ(w.count("set!"), 1);
	CHECK_EQ(w.count("a"), 0); /* `-a` is not a name, nor is its tail */
	CHECK_EQ(w.count("b"), 0); /* `b` follows the name byte `-` */
	CHECK_EQ(w.count("in1"), 1);
	Words d; /* default identifier chars split them */
	d.sync("null? x-y", 1);
	CHECK_EQ(d.count("null"), 1);
	CHECK_EQ(d.count("x"), 1);
	CHECK_EQ(d.count("y"), 1);
}
