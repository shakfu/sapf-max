// SPDX-License-Identifier: MIT
/* words.cpp -- see words.h. */

#include "mxcode/core/words.h"

#include <algorithm>

namespace mxc {

void Words::set_vocabulary(std::vector<CompletionItem> vocab) {
	mVocab = std::move(vocab);
	mSynced = false;
}

void Words::sync(const std::string &text, int revision) {
	if (mSynced && revision == mRevision)
		return;
	mSynced = true;
	mRevision = revision;
	++mScans;
	mNames.clear();
	for (const CompletionItem &v : mVocab) {
		Entry &e = mNames[v.label];
		e.kind = v.kind;
		e.detail = v.detail;
	}
	const size_t n = text.size();
	for (size_t i = 0; i < n;) {
		/* An identifier cannot start right after a digit or another identifier byte. */
		if (mChars.head(text[i]) && (i == 0 || !mChars.tail(text[i - 1]))) {
			size_t j = i + 1;
			while (j < n && mChars.tail(text[j]))
				++j;
			++mNames[text.substr(i, j - i)].freq;
			i = j;
		} else {
			++i;
		}
	}
}

int Words::count(const std::string &name) const {
	auto it = mNames.find(name);
	return it == mNames.end() ? 0 : it->second.freq;
}

std::vector<CompletionItem> Words::query(const std::string &prefix, int limit) const {
	std::vector<std::pair<const std::string *, const Entry *>> hits;
	for (const auto &kv : mNames)
		if (kv.first != prefix && kv.first.compare(0, prefix.size(), prefix) == 0)
			hits.emplace_back(&kv.first, &kv.second);
	std::sort(hits.begin(), hits.end(), [](const auto &a, const auto &b) {
		if (a.second->freq != b.second->freq)
			return a.second->freq > b.second->freq;
		if (a.first->size() != b.first->size())
			return a.first->size() < b.first->size();
		return *a.first < *b.first;
	});
	if (limit > 0 && (int)hits.size() > limit)
		hits.resize((size_t)limit);
	std::vector<CompletionItem> out;
	for (const auto &h : hits) {
		CompletionItem it;
		it.label = it.insert = *h.first;
		it.kind = h.second->kind;
		it.detail = h.second->detail;
		out.push_back(it);
	}
	return out;
}

} // namespace mxc
