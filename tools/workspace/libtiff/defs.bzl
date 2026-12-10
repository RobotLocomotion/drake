"""Transition definitions for libtiff. These are loaded in
//tools/skylark:cc_external.bzl.
"""

# Empty for now, but here to support future changes.
LIBTIFF_COPTS = [
]

LIBTIFF_LABEL_FLAGS = {
    "@module_libtiff//:LIBDEFLATE_SUPPORT": False,
    "@module_libtiff//:CCITT_SUPPORT": False,
    "@module_libtiff//:PIXARLOG_SUPPORT": False,
}

# Empty for now, but here to support future changes.
LIBTIFF_LOCAL_DEFINES = [
]
