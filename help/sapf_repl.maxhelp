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
   940.0,
   720.0
  ],
  "autosave": 0,
  "boxes": [
   {
    "box": {
     "id": "obj-1",
     "maxclass": "comment",
     "patching_rect": [
      20.0,
      8.0,
      420.0,
      24.0
     ],
     "text": "sapf_repl: a sapf console for [sapf~]",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0,
     "fontsize": 14.0
    }
   },
   {
    "box": {
     "id": "obj-2",
     "maxclass": "comment",
     "patching_rect": [
      20.0,
      34.0,
      460.0,
      20.0
     ],
     "text": "Runs code in the sapf~ object whose @name is @sapf. No patch cord.",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-3",
     "maxclass": "attrui",
     "patching_rect": [
      20.0,
      62.0,
      460.0,
      22.0
     ],
     "attr": "sapf",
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
     "id": "obj-4",
     "maxclass": "attrui",
     "patching_rect": [
      20.0,
      88.0,
      460.0,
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
     "id": "obj-5",
     "maxclass": "attrui",
     "patching_rect": [
      20.0,
      114.0,
      460.0,
      22.0
     ],
     "attr": "promptcolor",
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
     "id": "obj-6",
     "maxclass": "sapf_repl",
     "patching_rect": [
      20.0,
      145.0,
      460.0,
      300.0
     ],
     "numinlets": 1,
     "numoutlets": 0,
     "sapf": "repl_help"
    }
   },
   {
    "box": {
     "id": "obj-7",
     "maxclass": "newobj",
     "patching_rect": [
      20.0,
      460.0,
      140.0,
      22.0
     ],
     "text": "sapf~ @name repl_help",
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
     "id": "obj-8",
     "maxclass": "comment",
     "patching_rect": [
      170.0,
      460.0,
      310.0,
      20.0
     ],
     "text": "the engine the console runs code in",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-9",
     "maxclass": "ezdac~",
     "patching_rect": [
      20.0,
      490.0,
      45.0,
      45.0
     ],
     "numinlets": 2,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-10",
     "maxclass": "message",
     "patching_rect": [
      80.0,
      500.0,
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
     "id": "obj-11",
     "maxclass": "comment",
     "patching_rect": [
      285.0,
      500.0,
      200.0,
      20.0
     ],
     "text": "the stack, also from the outlet",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-12",
     "maxclass": "message",
     "patching_rect": [
      20.0,
      550.0,
      180.0,
      22.0
     ],
     "text": "run 440 0 sinosc .1 * play",
     "numinlets": 2,
     "numoutlets": 1,
     "outlettype": [
      ""
     ]
    }
   },
   {
    "box": {
     "id": "obj-13",
     "maxclass": "message",
     "patching_rect": [
      20.0,
      578.0,
      180.0,
      22.0
     ],
     "text": "run [1 2 3] 10 *",
     "numinlets": 2,
     "numoutlets": 1,
     "outlettype": [
      ""
     ]
    }
   },
   {
    "box": {
     "id": "obj-14",
     "maxclass": "message",
     "patching_rect": [
      20.0,
      606.0,
      180.0,
      22.0
     ],
     "text": "run stop",
     "numinlets": 2,
     "numoutlets": 1,
     "outlettype": [
      ""
     ]
    }
   },
   {
    "box": {
     "id": "obj-15",
     "maxclass": "message",
     "patching_rect": [
      20.0,
      634.0,
      180.0,
      22.0
     ],
     "text": "clear",
     "numinlets": 2,
     "numoutlets": 1,
     "outlettype": [
      ""
     ]
    }
   },
   {
    "box": {
     "id": "obj-16",
     "maxclass": "message",
     "patching_rect": [
      20.0,
      662.0,
      180.0,
      22.0
     ],
     "text": "history clear",
     "numinlets": 2,
     "numoutlets": 1,
     "outlettype": [
      ""
     ]
    }
   },
   {
    "box": {
     "id": "obj-17",
     "maxclass": "comment",
     "patching_rect": [
      210.0,
      550.0,
      280.0,
      20.0
     ],
     "text": "run: as if typed and submitted",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-18",
     "maxclass": "comment",
     "patching_rect": [
      210.0,
      606.0,
      280.0,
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
     "id": "obj-19",
     "maxclass": "comment",
     "patching_rect": [
      210.0,
      634.0,
      280.0,
      20.0
     ],
     "text": "clear the transcript",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-20",
     "maxclass": "comment",
     "patching_rect": [
      210.0,
      662.0,
      280.0,
      20.0
     ],
     "text": "forget the saved history",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-21",
     "maxclass": "comment",
     "patching_rect": [
      510.0,
      62.0,
      400.0,
      20.0
     ],
     "text": "Keys",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-22",
     "maxclass": "comment",
     "patching_rect": [
      510.0,
      84.0,
      400.0,
      144.0
     ],
     "text": "Return          run once brackets and strings close,\n                else a new line\nShift+Return    new line\nCmd+Return      run\nUp, Down        history (on the first or last input row)\nTab             complete sapf words\nCtrl+C          stop a run; idle: discard the input\nCmd+K, Ctrl+L   clear the transcript\nPageUp, Down    scroll",
     "linecount": 9,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-23",
     "maxclass": "comment",
     "patching_rect": [
      510.0,
      250.0,
      400.0,
      20.0
     ],
     "text": "Notes",
     "linecount": 1,
     "numinlets": 1,
     "numoutlets": 0
    }
   },
   {
    "box": {
     "id": "obj-24",
     "maxclass": "comment",
     "patching_rect": [
      510.0,
      272.0,
      400.0,
      330.0
     ],
     "text": "Output and errors go to the transcript, not the Max\nconsole. After each run the transcript shows the stack.\n\nCode runs on Max's main thread, so the patch UI waits\nuntil the run ends. Audio keeps running: play starts a\nplayer that outlives the run.\n\nCtrl+C stops a run at its next opcode or list step,\ne.g. printing an infinite list. Players keep sounding;\nrun stop silences them. Ctrl+C only acts while Max is\nthe frontmost app.\n\nA sapf~ takes @name sapf by default, or a unique name\nwhen sapf is taken. The name is fixed at creation.\n\nHistory and the unsent input are saved with the patch;\nthe transcript is not.\n\nThe title shows 'not found' when no sapf~ has the\n@sapf name, and 'abi mismatch' when sapf~ is older\nthan sapf_repl.",
     "linecount": 21,
     "numinlets": 1,
     "numoutlets": 0
    }
   }
  ],
  "lines": [
   {
    "patchline": {
     "source": [
      "obj-3",
      0
     ],
     "destination": [
      "obj-6",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-4",
      0
     ],
     "destination": [
      "obj-6",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-5",
      0
     ],
     "destination": [
      "obj-6",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-7",
      0
     ],
     "destination": [
      "obj-9",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-7",
      1
     ],
     "destination": [
      "obj-9",
      1
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-7",
      2
     ],
     "destination": [
      "obj-10",
      1
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-12",
      0
     ],
     "destination": [
      "obj-6",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-13",
      0
     ],
     "destination": [
      "obj-6",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-14",
      0
     ],
     "destination": [
      "obj-6",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-15",
      0
     ],
     "destination": [
      "obj-6",
      0
     ]
    }
   },
   {
    "patchline": {
     "source": [
      "obj-16",
      0
     ],
     "destination": [
      "obj-6",
      0
     ]
    }
   }
  ]
 }
}
