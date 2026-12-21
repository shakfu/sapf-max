{
 "patcher": {
  "fileversion": 1,
  "appversion": {
   "major": 9,
   "minor": 1,
   "revision": 2,
   "architecture": "x64",
   "modernui": 1
  },
  "classnamespace": "box",
  "rect": [
   100.0,
   100.0,
   900.0,
   500.0
  ],
  "autosave": 0,
  "boxes": [
   {
    "box": {
     "id": "obj-title",
     "maxclass": "comment",
     "patching_rect": [
      24.0,
      8.0,
      520.0,
      24.0
     ],
     "text": "sapf_code: a sapf editor for [sapf~]",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0,
     "fontsize": 14.0
    }
   },
   {
    "box": {
     "id": "obj-sub",
     "maxclass": "comment",
     "patching_rect": [
      24.0,
      34.0,
      816.0,
      33.0
     ],
     "text": "Each evaluation sends `code <text>` to [sapf~], which compiles the text unchanged.\nThe status bar shows the help of the word under the caret.",
     "linecount": 2,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-attr-theme",
     "maxclass": "attrui",
     "patching_rect": [
      24.0,
      76.0,
      206.0,
      22.0
     ],
     "attr": "theme",
     "numinlets": 1,
     "numoutlets": 1,
     "outlettype": [
      ""
     ],
     "parameter_enable": 0
    }
   },
   {
    "box": {
     "id": "obj-attr-fontsize",
     "maxclass": "attrui",
     "patching_rect": [
      238.0,
      76.0,
      206.0,
      22.0
     ],
     "attr": "fontsize",
     "numinlets": 1,
     "numoutlets": 1,
     "outlettype": [
      ""
     ],
     "parameter_enable": 0
    }
   },
   {
    "box": {
     "id": "obj-ed",
     "maxclass": "sapf_code",
     "patching_rect": [
      24.0,
      106.0,
      420.0,
      250.0
     ],
     "numinlets": 1,
     "numoutlets": 1,
     "outlettype": [
      ""
     ],
     "sapf_code_text": "; Cmd-Return sends the paragraph at the caret.\n; Shift-Return sends the line, Cmd-Shift-Return everything.\n\n440 0 sinosc .1 * play\n\n; a paragraph can span lines\n(([.4 [8 7.23]] 0 lfsaw) [24 3] * +/ 81 + nnhz) 0 sinosc\n  .03 * .2 0 4 combn play\n\nstop\n",
     "sapf_code_caret": 0,
     "sapf_code_scroll": 0.0
    }
   },
   {
    "box": {
     "id": "obj-bang",
     "maxclass": "button",
     "patching_rect": [
      460.0,
      106.0,
      24.0,
      24.0
     ],
     "numinlets": 1,
     "numoutlets": 1,
     "outlettype": [
      "bang"
     ],
     "parameter_enable": 0
    }
   },
   {
    "box": {
     "id": "obj-bang-c",
     "maxclass": "comment",
     "patching_rect": [
      490.0,
      108.0,
      300.0,
      20.0
     ],
     "text": "bang: send the whole document",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-sapf",
     "maxclass": "newobj",
     "patching_rect": [
      24.0,
      380.0,
      130.0,
      22.0
     ],
     "text": "sapf~ @name code_help",
     "numinlets": 2,
     "numoutlets": 3,
     "outlettype": [
      "signal",
      "signal",
      ""
     ]
    }
   },
   {
    "box": {
     "id": "obj-stop",
     "maxclass": "message",
     "patching_rect": [
      170.0,
      346.0,
      35.0,
      22.0
     ],
     "text": "stop",
     "numinlets": 2,
     "numoutlets": 1,
     "outlettype": [
      ""
     ]
    }
   },
   {
    "box": {
     "id": "obj-stop-c",
     "maxclass": "comment",
     "patching_rect": [
      210.0,
      346.0,
      230.0,
      20.0
     ],
     "text": "silence every player",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-dac",
     "maxclass": "ezdac~",
     "patching_rect": [
      24.0,
      420.0,
      45.0,
      45.0
     ],
     "numinlets": 2,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-stack",
     "maxclass": "message",
     "patching_rect": [
      170.0,
      420.0,
      200.0,
      22.0
     ],
     "text": "",
     "numinlets": 2,
     "numoutlets": 1,
     "outlettype": [
      ""
     ]
    }
   },
   {
    "box": {
     "id": "obj-stack-c",
     "maxclass": "comment",
     "patching_rect": [
      170.0,
      444.0,
      270.0,
      20.0
     ],
     "text": "the stack after each evaluation",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-keys",
     "maxclass": "comment",
     "patching_rect": [
      500.0,
      150.0,
      380.0,
      141.0
     ],
     "text": "Keys\nShift-Return  line or selection\nCmd-Return  paragraph or selection\nCmd-Shift-Return  everything, or the selection\nTab / Shift-Tab  complete, indent / outdent\nUp, Down, Return  move in and accept the popup; Esc closes it\nCmd-A C X V Z, Shift-Cmd-Z  select all, clipboard, undo, redo\nRight-click  edit menu, Save / Open a file",
     "linecount": 8,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-notes",
     "maxclass": "comment",
     "patching_rect": [
      500.0,
      310.0,
      380.0,
      100.0
     ],
     "text": "Notes\nA paragraph is a run of non-blank lines.\nCompletion offers sapf's built-in and prelude words.\nText after ; on a line is a comment.\nThe text is saved in the patcher; @file loads and writes a .sapf file.",
     "linecount": 5,
     "numinlets": 1,
     "numoutlets": 0
    }
   }
  ],
  "lines": [
   {
    "patchline": {
     "source": [
      "obj-attr-theme",
      0
     ],
     "destination": [
      "obj-ed",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-attr-fontsize",
      0
     ],
     "destination": [
      "obj-ed",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-bang",
      0
     ],
     "destination": [
      "obj-ed",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-ed",
      0
     ],
     "destination": [
      "obj-sapf",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-stop",
      0
     ],
     "destination": [
      "obj-sapf",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-sapf",
      0
     ],
     "destination": [
      "obj-dac",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-sapf",
      1
     ],
     "destination": [
      "obj-dac",
      1
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-sapf",
      2
     ],
     "destination": [
      "obj-stack",
      1
     ]
    }
   }
  ]
 }
}
