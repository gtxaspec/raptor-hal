# Vendored: johnchia/sigmastar-headers @ 6fb6eec01b7f

Copied verbatim from https://github.com/johnchia/sigmastar-headers at
`6fb6eec01b7f773fc25496c5c33dfe41b324fc25`, the commit johnchia/raptor-hal `672f8b3` pins as its
submodule, so the Infinity6C backend builds with nothing fetched.

How the layouts were derived is in `infinity6c/DERIVED.md`: mostly from disassembly of the
shipped MI libraries (`i6c_aud.h` from vendor headers), cross-checked against OpenIPC Divinus.
Refresh by re-copying from a newer commit; do not edit in place.

Only `infinity6c/` (MI 3.0) is vendored. The repository's `infinity6e/` (MI 2.x) serves John
Chia's `src/star/` backend, which this tree does not carry; `README.md` is as vendored and still
names it.
