{
    "patcher": {
        "fileversion": 1,
        "appversion": {
            "major": 9,
            "minor": 2,
            "revision": 2,
            "architecture": "x64",
            "modernui": 1
        },
        "classnamespace": "box",
        "rect": [ 100.0, 100.0, 880.0, 460.0 ],
        "boxes": [
            {
                "box": {
                    "fontface": 1,
                    "fontsize": 16.0,
                    "id": "obj-title",
                    "maxclass": "comment",
                    "numinlets": 1,
                    "numoutlets": 0,
                    "patching_rect": [ 24.0, 8.0, 520.0, 24.0 ],
                    "text": "mx.code: a plain text code editor"
                }
            },
            {
                "box": {
                    "id": "obj-sub",
                    "linecount": 2,
                    "maxclass": "comment",
                    "numinlets": 1,
                    "numoutlets": 0,
                    "patching_rect": [ 24.0, 34.0, 816.0, 33.0 ],
                    "text": "The reference editor of the mx-code package. Each evaluation sends `code <text>` from the outlet; the language editors built on it add highlighting and their own messages."
                }
            },
            {
                "box": {
                    "file": "",
                    "id": "obj-ed",
                    "maxclass": "mx.code",
                    "mx.code_caret": 167,
                    "mx.code_scroll": 0.0,
                    "mx.code_text": "Click to focus, then type.\nShift-Return sends this line.\nCmd-Return sends the line, or the selection.\nCmd-Shift-Return sends everything.\n\nTab completes from words in the document:\ntry typing  sel  then Tab.\nselection selected select\n",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 24.0, 134.0, 420.0, 220.0 ]
                }
            },
            {
                "box": {
                    "attr": "theme",
                    "id": "obj-attr-theme",
                    "maxclass": "attrui",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "parameter_enable": 0,
                    "patching_rect": [ 24.0, 76.0, 206.0, 22.0 ]
                }
            },
            {
                "box": {
                    "attr": "fontsize",
                    "id": "obj-attr-fontsize",
                    "maxclass": "attrui",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "parameter_enable": 0,
                    "patching_rect": [ 238.0, 76.0, 206.0, 22.0 ]
                }
            },
            {
                "box": {
                    "attr": "wrap",
                    "id": "obj-attr-wrap",
                    "maxclass": "attrui",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "parameter_enable": 0,
                    "patching_rect": [ 24.0, 102.0, 206.0, 22.0 ]
                }
            },
            {
                "box": {
                    "attr": "linenumbers",
                    "id": "obj-attr-linenumbers",
                    "maxclass": "attrui",
                    "numinlets": 1,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "parameter_enable": 0,
                    "patching_rect": [ 238.0, 102.0, 206.0, 22.0 ]
                }
            },
            {
                "box": {
                    "id": "obj-themes",
                    "maxclass": "message",
                    "numinlets": 2,
                    "numoutlets": 1,
                    "outlettype": [ "" ],
                    "patching_rect": [ 460.0, 134.0, 52.0, 22.0 ],
                    "text": "themes"
                }
            },
            {
                "box": {
                    "id": "obj-themes-c",
                    "maxclass": "comment",
                    "numinlets": 1,
                    "numoutlets": 0,
                    "patching_rect": [ 516.0, 134.0, 260.0, 20.0 ],
                    "text": "lists the themes in the Max console"
                }
            },
            {
                "box": {
                    "id": "obj-route",
                    "maxclass": "newobj",
                    "numinlets": 2,
                    "numoutlets": 2,
                    "outlettype": [ "", "" ],
                    "patching_rect": [ 24.0, 366.0, 70.0, 22.0 ],
                    "text": "route code"
                }
            },
            {
                "box": {
                    "id": "obj-print",
                    "maxclass": "newobj",
                    "numinlets": 1,
                    "numoutlets": 0,
                    "patching_rect": [ 24.0, 398.0, 90.0, 22.0 ],
                    "text": "print mx.code"
                }
            },
            {
                "box": {
                    "id": "obj-route-c",
                    "maxclass": "comment",
                    "numinlets": 1,
                    "numoutlets": 0,
                    "patching_rect": [ 120.0, 398.0, 330.0, 20.0 ],
                    "text": "the evaluated text, one symbol per evaluation"
                }
            },
            {
                "box": {
                    "id": "obj-keys",
                    "linecount": 10,
                    "maxclass": "comment",
                    "numinlets": 1,
                    "numoutlets": 0,
                    "patching_rect": [ 460.0, 170.0, 380.0, 141.0 ],
                    "text": "Keys\nShift-Return  line or selection\nCmd-Return  block or selection (a line here)\nCmd-Shift-Return  everything, or the selection\nTab / Shift-Tab  complete, indent / outdent\nUp, Down, Return  move in and accept the popup; Esc closes it\nCmd-A C X V Z, Shift-Cmd-Z  select all, clipboard, undo, redo\nAlt-arrows  by word; Cmd-arrows  line or document ends\nRight-click  edit menu, Save / Open a file\nDrop a file  inserts its path as a string literal"
                }
            },
            {
                "box": {
                    "id": "obj-attrs",
                    "linecount": 7,
                    "maxclass": "comment",
                    "numinlets": 1,
                    "numoutlets": 0,
                    "patching_rect": [ 460.0, 348.0, 400.0, 100.0 ],
                    "text": "Attributes\n@file  a text file, absolute or in the Max search path:\n  loaded with @autoload, written with @autowrite\n@theme, @fontsize, @tabwidth, and a color attribute per role\n@wrap, @linenumbers, @titlebar, @matchbrackets, @autoclose\n@blink, @blinkduration  flash what was sent\n@completion, @readonly, @scrollspeed\nThe text is also saved in the patcher; a found @file wins on load."
                }
            }
        ],
        "lines": [
            {
                "patchline": {
                    "destination": [ "obj-ed", 0 ],
                    "source": [ "obj-attr-fontsize", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-ed", 0 ],
                    "source": [ "obj-attr-linenumbers", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-ed", 0 ],
                    "source": [ "obj-attr-theme", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-ed", 0 ],
                    "source": [ "obj-attr-wrap", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-route", 0 ],
                    "source": [ "obj-ed", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-print", 0 ],
                    "source": [ "obj-route", 0 ]
                }
            },
            {
                "patchline": {
                    "destination": [ "obj-ed", 0 ],
                    "source": [ "obj-themes", 0 ]
                }
            }
        ],
        "autosave": 0
    }
}