load("@with_cfg.bzl", "with_cfg")
load("//tools/skylark:cc.bzl", "cc_library")
load(
    "//tools/workspace/libpng:defs.bzl",
    "LIBPNG_COPTS",
    "LIBPNG_LABEL_FLAGS",
    "LIBPNG_LOCAL_DEFINES",
)
load(
    "//tools/workspace/libtiff:defs.bzl",
    "LIBTIFF_COPTS",
    "LIBTIFF_LABEL_FLAGS",
    "LIBTIFF_LOCAL_DEFINES",
)

_EXTERNAL_COPTS = [
    "-w",
    "-fvisibility=hidden",
] + LIBPNG_COPTS + LIBTIFF_COPTS
_EXTERNAL_LABEL_FLAGS = LIBPNG_LABEL_FLAGS | LIBTIFF_LABEL_FLAGS
_EXTERNAL_LOCAL_DEFINES = LIBPNG_LOCAL_DEFINES + LIBTIFF_LOCAL_DEFINES

# cc_transitioned_external_library is a cc_library transition that recompiles
# the libraries listed in its `deps` using only static linking and adding
# drake-specific flags, including `copts = ["-fvisibility=hidden"]` and other
# library-specific flags.
#
# This is useful when linking third-party C libraries into libdrake.so when we
# don't control the BUILD files (so can't directly set copts or linkstatic). The
# same set of flags is added to all third-party libraries with this rule to
# avoid fracturing the build graph.
_builder = with_cfg(cc_library)
_builder.extend("copt", _EXTERNAL_COPTS)
_builder.extend("features", ["-supports_dynamic_linker"])

[
    _builder.set(Label(label), value)
    for label, value in _EXTERNAL_LABEL_FLAGS.items()
]

_cc_transitioned_external_library_impl, _ = _builder.build()

def cc_transitioned_external_library(name, **kwargs):
    _cc_transitioned_external_library_impl(
        name = name,
        local_defines = _EXTERNAL_LOCAL_DEFINES,
        **kwargs
    )
