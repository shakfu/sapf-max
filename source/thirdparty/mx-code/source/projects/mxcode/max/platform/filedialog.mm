// SPDX-License-Identifier: MIT
/* filedialog.mm -- see filedialog.h. Manual reference counting (no ARC). */

#include "mxcode/max/platform/filedialog.h"

#import <AppKit/AppKit.h>
#import <UniformTypeIdentifiers/UniformTypeIdentifiers.h>

static std::string url_path(NSURL *url) {
	if (!url || ![url isFileURL])
		return "";
	const char *p = [[url path] fileSystemRepresentation];
	return p ? p : "";
}

std::string mxc::save_dialog(const std::string &default_name, const std::string &ext) {
	std::string out;
	@autoreleasepool {
		NSSavePanel *panel = [NSSavePanel savePanel];
		NSString *e = ext.empty() ? nil : [NSString stringWithUTF8String:ext.c_str()];
		if (@available(macOS 11.0, *)) {
			UTType *t = e ? [UTType typeWithFilenameExtension:e] : nil;
			if (t)
				[panel setAllowedContentTypes:@[ t ]];
		} else {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations" /* the macOS 10.11-10.15 path */
			if (e)
				[panel setAllowedFileTypes:@[ e ]];
#pragma clang diagnostic pop
		}
		NSString *name = [NSString stringWithUTF8String:default_name.c_str()];
		if (name)
			[panel setNameFieldStringValue:name];
		if ([panel runModal] == NSModalResponseOK)
			out = url_path([panel URL]);
	}
	return out;
}

std::string mxc::open_dialog() {
	std::string out;
	@autoreleasepool {
		NSOpenPanel *panel = [NSOpenPanel openPanel];
		[panel setCanChooseFiles:YES];
		[panel setCanChooseDirectories:NO];
		[panel setAllowsMultipleSelection:NO];
		if ([panel runModal] == NSModalResponseOK)
			out = url_path([[panel URLs] firstObject]);
	}
	return out;
}
