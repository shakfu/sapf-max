// SPDX-License-Identifier: MIT
/* syntax.cpp -- see syntax.h. */

#include "mxcode/syntax/syntax.h"

#include "mxcode/core/palette.h"

#include <algorithm>

namespace mxc {

bool Syntax::set_text(const std::string &text, int revision) {
	mRevision = revision;
	if (text == mText)
		return false;
	mText = text;
	mLineStarts.assign(1, 0);
	for (size_t i = 0; i < mText.size(); ++i)
		if (mText[i] == '\n')
			mLineStarts.push_back((int)i + 1);
	return true;
}

void Syntax::update(const std::string &text, int revision) {
	if (revision != mRevision)
		set_text(text, revision);
}

int Syntax::line_end(int line) const {
	return line + 1 < line_count() ? mLineStarts[(size_t)line + 1] - 1 : (int)mText.size();
}

int Syntax::line_of(int offset) const {
	auto it = std::upper_bound(mLineStarts.begin(), mLineStarts.end(), offset);
	return std::max(0, (int)(it - mLineStarts.begin()) - 1);
}

int Syntax::line_indent(int line) const {
	const int a = mLineStarts[(size_t)line];
	int i = a;
	while (i < (int)mText.size() && (mText[(size_t)i] == ' ' || mText[(size_t)i] == '\t'))
		++i;
	return i - a;
}

const std::vector<Token> &Syntax::tokens(int line) {
	static std::vector<Token> one;
	one.clear();
	if (line >= 0 && line < line_count() && line_end(line) > line_start(line))
		one.push_back(Token{0, line_end(line) - line_start(line), RoleText});
	return one;
}

int Syntax::indent_at(int caret, int tabwidth) const {
	caret = std::max(0, std::min(caret, (int)mText.size()));
	const int line = line_of(caret);
	return std::min(line_indent(line), caret - mLineStarts[(size_t)line]);
}

EvalSpan Syntax::eval_span(int caret, int sel_start, int sel_end, EvalMode mode) const {
	EvalSpan s;
	const int len = (int)mText.size();
	if (sel_start >= 0 && sel_end > sel_start) {
		s.start = std::min(sel_start, len);
		s.end = std::min(sel_end, len);
		return s;
	}
	if (mode == EvalModeDocument) {
		if (len > 0) {
			s.start = 0;
			s.end = len;
		}
		return s;
	}
	const int line = line_of(std::max(0, std::min(caret, len)));
	const int a = mLineStarts[(size_t)line], b = line_end(line);
	if (a + line_indent(line) < b) {
		s.start = a;
		s.end = b;
	}
	return s;
}

int leading_ws(const std::string &line) {
	int i = 0;
	while (i < (int)line.size() && (line[(size_t)i] == ' ' || line[(size_t)i] == '\t'))
		++i;
	return i;
}

std::string dedent(const std::string &code) {
	int common = -1;
	size_t i = 0;
	while (i <= code.size()) {
		size_t e = code.find('\n', i);
		if (e == std::string::npos)
			e = code.size();
		const std::string line = code.substr(i, e - i);
		const int ws = leading_ws(line);
		if (ws < (int)line.size() && line[(size_t)ws] != '\r')
			common = common < 0 ? ws : std::min(common, ws);
		i = e + 1;
	}
	if (common <= 0)
		return code;
	std::string out;
	out.reserve(code.size());
	i = 0;
	while (i <= code.size()) {
		size_t e = code.find('\n', i);
		const bool last = e == std::string::npos;
		if (last)
			e = code.size();
		const std::string line = code.substr(i, e - i);
		out += line.substr(std::min((size_t)common, (size_t)leading_ws(line)));
		if (!last)
			out += '\n';
		i = e + 1;
	}
	return out;
}

} // namespace mxc
