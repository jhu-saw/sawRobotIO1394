sawRobotIO1394
==============

This SAW component contains code for interfacing with the QLA (Quad
Linear Amplifier) via IEEE 1394 (FireWire), using the Amp1394 library.
This component is used in the da Vinci Research Kit.

License
-------

You may use sawRobotIO1394 under either the [MIT License](LICENSE) or the
[CISST Software License Agreement](LICENSE-CISST), at your option.
In the source headers, `LicenseRef-CISST` refers to `LICENSE-CISST`.

The Amp1394 submodule is distributed under its own license.

Links
=====
 * JHU-LCSR software: http://jhu-lcsr.github.io/software/
 * QLA mechatronics and Amp1394 library: http://jhu-cisst.github.io/mechatronics
 * da Vinci Research Kit: http://github.com/jhu-dvrk

Dependencies
============
 * Amp1394 library requires `libraw1394` (Linux) or `pcap`/`WinPcap` (multi-platform, experimental)
 * cisst libraries: https://github.com/jhu-cisst/cisst
