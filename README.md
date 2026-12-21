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

The Amp1394 dependency is distributed under its own license.

Links
=====
 * JHU-LCSR software: http://jhu-lcsr.github.io/software/
 * QLA mechatronics and Amp1394 library: http://jhu-cisst.github.io/mechatronics
 * da Vinci Research Kit: http://github.com/jhu-dvrk

Dependencies
============
 * Amp1394 library requires `libraw1394` (Linux) or `pcap`/`WinPcap` (multi-platform, experimental)
 * cisst libraries: https://github.com/jhu-cisst/cisst

CMake downloads and builds the pinned Amp1394 revision automatically using
`FetchContent`. Git and network access are required for the initial download.
Amp1394 build options continue to be available in CMake.

To build with a local Amp1394 checkout, including when working offline, configure
with `-DFETCHCONTENT_SOURCE_DIR_AMP1394=/absolute/path/to/mechatronics-software`.
