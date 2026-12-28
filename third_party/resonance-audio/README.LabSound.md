# Resonance Audio (core renderer)

From https://github.com/resonance-audio/resonance-audio at
4556a46afd4ffae092aa281bfd072eb0279d3a29, Apache-2.0 (see LICENSE).

Only what the binaural renderer needs is here: no tests, geometrical acoustics,
Ogg Vorbis recorder or platform plugins. `cmake/resonance.cmake` builds it.
It needs PFFFT (`third_party/pffft`, from https://bitbucket.org/jpommier/pffft
at 67a4a6a113179ab4ac398298f46fce8dd60498dc) and Eigen 3.4.

Changes from upstream:

- `base/simd_utils.cc`: `Sqrt`, `ReciprocalSqrt` and `ApproxComplexMagnitude`
  did nothing without SIMD (WebAssembly, for one), so reverbs died away far too soon.
- `graph/gain_mixer_node`: no allocation per source and quantum.
- `utils/lockless_task_queue`: tasks are stored in place (`utils/inline_task.h`),
  so the setters do not allocate. The queue holds 4096 tasks, not 25600.
