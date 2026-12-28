# Resonance Audio (core renderer)

From https://github.com/resonance-audio/resonance-audio at
4556a46afd4ffae092aa281bfd072eb0279d3a29, Apache-2.0 (see LICENSE).

Only what the binaural renderer needs is here: no tests, geometrical acoustics,
Ogg Vorbis recorder or platform plugins. `cmake/resonance.cmake` builds it.
It needs PFFFT (`third_party/pffft`, from https://bitbucket.org/jpommier/pffft
at 67a4a6a113179ab4ac398298f46fce8dd60498dc) and Eigen 3.4.
