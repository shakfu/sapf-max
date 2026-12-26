# mx-code

Code editor UI objects for Max/MSP: one editor, specialised per language by an adapter.

## Layout

| Path | What |
|-|-|
| `source/projects/mxcode/core/` | headless editor: text, undo, wrap, scroll, completion, palette, snippets |
| `source/projects/mxcode/syntax/` | `Syntax` interface; `TsSyntax`, its tree-sitter base |
| `source/projects/mxcode/max/` | jbox glue (`mxcode_max`): paint, input, attributes, files |
| `source/projects/mxcode/repl/` | headless console core: transcript, history, stack, Return rule |
| `source/projects/mxcode/max/repl/` | console box (`mxcode_repl`): a transcript above an input, run by a language adapter |
| `source/projects/mx.code/` | plain text editor, the reference adapter |
| `cmake/mxcode.cmake` | `mxcode_add_external`, the CMake helper for an adapter |
| `source/thirdparty/tree-sitter/` | tree-sitter runtime |
| `source/max-sdk-base/` | Max SDK |

## Build

```sh
make        # libraries, tests, externals/mx.code.mxo
make test   # unit tests of mxcode
```

Targets macOS and Windows.

The language adapters (`py_code`, `joy_code`, `csnd_code`, `ck_code`) live in
[mx-code-adapters](https://github.com/shakfu/mx-code-adapters).

## Using mx-code from another project

Add it as a submodule and as a CMake subdirectory. As a subproject it builds only `mxcode_core`, `mxcode_max` and the tree-sitter runtime, and defines `mxcode_add_external`. It does not build `mx.code` or its tests, and it leaves the parent's cache alone. Set `MAX_SDK_BASE` first to use the parent's Max SDK:

```cmake
set(MAX_SDK_BASE ${CMAKE_CURRENT_SOURCE_DIR}/source/max-sdk-base)
add_subdirectory(source/thirdparty/mx-code)
```

## Updating the projects that use mx-code

After pushing a change here, `scripts/update_hosts.py` moves every repository beside this one that has `source/thirdparty/mx-code`, as a submodule or as copied files, to `origin/main`:

```sh
scripts/update_hosts.py check                  # where each one is; changes nothing
scripts/update_hosts.py update                 # move them; --test also runs `make test` in each
scripts/update_hosts.py update py ../joy-max   # only these
```

It never stages or commits. It skips a repository whose copy of mx-code has local changes.

## Writing an adapter

See `source/projects/mxcode/max/mxcode.h` and `source/projects/mx.code/`. An external:

1. subclasses `mxc::Language`: its `Syntax` (usually a `TsSyntax` with the grammar and highlight query), and overrides for keys, emitted messages, title, title bar buttons (`actions`), status bar and diagnostics as needed;

2. optionally extends `t_mxcode`, as its first member, for its own attributes, registered in `Spec::init`;

3. fills an `mxc::Spec` and calls `mxc::register_class` from `ext_main`, linking `mxcode_max`.

Its `CMakeLists.txt` calls `mxcode_add_external` (`cmake/mxcode.cmake`):

```cmake
file(GLOB TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tests/*_test.cpp)
mxcode_add_external(
    SOURCES ck_code.cpp                        # the external
    CORE_SOURCES ck_syntax.cpp shreds.cpp      # ck_code_core: headless, tested
    GRAMMARS ${CMAKE_CURRENT_SOURCE_DIR}/../../thirdparty/tree-sitter-chuck/src
    TESTS ${TESTS})                            # ck_code_tests on mxcode's harness
```

The targets are named after the folder; add includes or definitions to them after the call.

## Writing a console adapter

See `source/projects/mxcode/max/repl/mxrepl.h`; `py_repl` in [py](https://github.com/shakfu/py) is the reference. An external subclasses `mxc::repl::Language` (input grammar, link to its engine object, runs, completeness, completion, interrupt), fills a `mxc::repl::Spec` and calls `mxc::repl::register_class`. Its `CMakeLists.txt` passes `REPL` to `mxcode_add_external`, which links `mxcode_repl` in place of `mxcode_max`.
