# sdk-core

The core tier of the PS2 SDK: EE and IOP libraries and drivers, one package per module, resolved and built by [`ps2build`](https://github.com/ps2build/ps2build) with either the GCC or the LLVM toolchain.

## Attribution

Based on code originally developed by the [ps2dev/ps2sdk](https://github.com/ps2dev/ps2sdk) project and its contributors. This repository is a permanent hard fork: it starts with fresh history and changes are not merged back upstream. It is not affiliated with or endorsed by ps2sdk or its maintainers; do not file issues about it against the upstream repository.

## Licensing

Code carried over from ps2sdk keeps its original license and copyright notices. Most of it is under the Academic Free License v2.0 (see `LICENSE`). Some files carry other notices: AFL-3.0 in hdpro_atad and in common's `ps2smb.h`, BSD terms in the lwIP stack in ps2ip and in some socket headers, and MIT, BSD, APSL-1.1 and newlib terms in the third-party libc code in sysclib. sdk-core contains no GPL or LGPL code. New code is licensed AFL-2.0 unless a file says otherwise.
