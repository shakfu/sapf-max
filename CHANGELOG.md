# Changelog

All notable changes to the sapf~ Max external will be documented in this file.

## [Unreleased]

### Added
- `[sapf_code]`, a code editor for `[sapf~]` built on mx-code: SAPF highlighting from `tree-sitter-sapf`, completion and status-bar help from sapf's own word table, paragraph evaluation. A test fails when `vocab/sapf_words.inc` lags the engine or the prelude.
- `code <text>` message: compiles one symbol unchanged. Plain messages lose code, because Max splits them at `;` and `,` and handles quotes itself.
- `make test`.
- Help patchers `help/sapf_code.maxhelp` and `help/sapf_repl.maxhelp`.
- `[sapf_repl]`, a console for `[sapf~]` on mx-code's console box. It links to a `[sapf~]` by name, not by patch cord, so output, errors and the stack go to its transcript rather than the Max console. Return submits once brackets and strings close, as sapf's lexer reads them.
- `@name` attribute on `[sapf~]`, fixed at creation, and the hidden methods `repl_abi`, `repl_run`, `repl_interrupt` that `[sapf_repl]` calls (`sapf_repl_abi.h`). A name over a patch cord, because a cord would carry only Max messages: the console needs a return status, captured output and an interrupt from another thread.
- **Audio input support**: New `adc` and `adcn` primitives to read audio from Max inlet
  - `0 adc` - Read from first input channel (returns signal)
  - `1 adc` - Read from second input channel
  - `2 adcn` - Read multiple channels (returns list of signals)
- Example: `0 adc 1000 lpf play` - Low-pass filter input at 1000Hz
- Example: `0 adc dup 0.3 delayl + play` - Add delayed copy to input (echo)
- Thread synchronization mutex for safe message/audio thread interaction

### Changed
- `source/max-sdk-base` and `source/thirdparty/mx-code` are now submodules instead of copied files. `max-sdk-base` moves to `c03a292`, which no longer sets a minimum macOS version, so `CMakeLists.txt` sets 11.0. After cloning or pulling, run `git submodule update --init`.
- Re-synced the embedded SAPF engine (`include/`, `src/engine/`, language `.txt` files) with standalone sapf `aabbab2`, from `d983ecc`. The only local patch is the `sapf_post()` rename. Device backends and replxx are switched off in `source/projects/sapf/CMakeLists.txt`, so `src/engine/CMakeLists.txt` stays identical to upstream.
- `adc`/`adcn` now come from upstream's `MaxAudioBackend`, which reads input through a frame-indexed FIFO. Input is bit-exact at any Max vector size, with a fixed latency equal to the engine block size.
- New `@blocksize` attribute sets the SAPF engine block size, which is also the `adc` latency. The default is 256, down from 512: 5.3 ms at 48 kHz instead of 10.7 ms. 256 because `sapf~` serves both live input and synthesis. Measured CPU relative to 512 is 1.3x to 2x at 128. The first `sapf~` created fixes the value, because each SAPF `Thread` copies the rate when created; later instances asking for another value get a warning. `n kr`/`n krc` need `n` to divide the block size.
- `@` attributes in the object box are now applied at creation (`attr_args_process` was missing), including `@verbose`.
- Renamed SAPF library's `post()` function to `sapf_post()` to avoid collision with Max SDK's `post()` function
- Changed message handling from `code` prefix to direct SAPF code input via `anything` method
- Added `list` method handler to support messages starting with numbers (e.g., `5 5 +`)
- Simplified command dispatch - `status`, `help`, `stack`, `clear`, `stop` now handled directly by Max method registration
- Audio inlet now actively used - input is passed to SAPF backend for `adc`/`adcn` access

### Fixed
- SAPF's own messages (parse errors, undefined words, `help`, printed values) now appear in the Max console. They went to stdout, which Max does not show. They are buffered into whole lines, because SAPF posts line fragments.
- Fixed `post()` function name collision between SAPF library and Max SDK that prevented Max console output from working
- Special commands (`status`, `help`, `stack`, `clear`, `stop`) now work correctly
- Added thread safety with mutex protection for compile/execute operations
- Fixed crash in `AdcGen::pull()` when using `adc`/`adcn` primitives - the generator now correctly advances `mOut` to the next list node after `fulfillz()`
- Fixed audio distortion when using `adc`/`adcn` - the generator now uses Max's actual vector size instead of SAPF's default block size (512), ensuring proper sample-by-sample alignment with the input buffer
- Fixed incorrect delay examples in README - `delayl`/`delayc` require three arguments: `(input delaytime maxdelay)`
- Fixed incorrect use of `dup` in README examples - SAPF uses `aa` for stack duplication
- Fixed leading space in compiled code string when messages start with numbers

### Removed
- Removed `code` message prefix requirement - SAPF code can now be sent directly
- Removed unused thirdparty dependencies (rtaudio, rtmidi, fftw) from embedded SAPF library
- Removed libmanta, tests, and CLI from embedded SAPF library to reduce size
- Removed .git directory from embedded SAPF library

### Internal
- Refactored to use external SAPF library instead of embedded implementation
- SAPF library now located at `source/projects/sapf/`
- Simplified CMakeLists.txt build configuration
- Reduced external bundle size to ~2.5MB
- Reduced SAPF dependency size to ~1.7MB
- Added input buffer management in sapf_tilde for double-to-float conversion
- Added `RegisterMaxAudioPrimitives()` to register Max-specific SAPF functions

## [0.1.0] - Initial Release

### Added
- Basic SAPF language integration with Max/MSP
- Configurable output channels (1-8, default 2)
- Audio generation via `play` command
- Stack inspection and manipulation commands
- Text outlet for stack value output
- Prelude file loading for standard library functions
