# gr-dvbs2rx

[![Formatting](https://github.com/igorauad/gr-dvbs2rx/actions/workflows/formatting.yml/badge.svg)](https://github.com/igorauad/gr-dvbs2rx/actions/workflows/formatting.yml)
[![Tests](https://github.com/igorauad/gr-dvbs2rx/actions/workflows/test.yml/badge.svg)](https://github.com/igorauad/gr-dvbs2rx/actions/workflows/test.yml)

## Overview

`gr-dvbs2rx` is a GNU Radio [out-of-tree (OOT) module](https://wiki.gnuradio.org/index.php/OutOfTreeModules) with full DVB-S2 transmitter and receiver implementations for software-defined radio (SDR).

For the receiver side, this project includes a shared library with the essential signal processing blocks to process input IQ samples and recover an MPEG transport stream (TS) on the output. The processing blocks include:
- The physical layer (PL) synchronization stages (frame timing, symbol timing, carrier frequency, and phase recovery).
- Forward error correction (FEC) blocks.
- Baseband frame (BBFRAME) processing.

These blocks are wired together in the `dvbs2-rx` application and within the example GNU Radio flowgraphs.

Additionally, the project provides the `dvbs2-tx` transmitter application. While this OOT module focuses on the Rx signal processing blocks, the Tx blocks are taken directly from the [`gr-dtv`](https://github.com/gnuradio/gnuradio/tree/master/gr-dtv) in-tree GNU Radio module for digital TV. Like the Rx application, the `dvbs2-tx` application wires the Tx processing blocks together while offering a flexible user interface.

The Tx and Rx applications are highly customizable through the command-line options detailed in the [usage section](docs/usage.md). For instance, they include customization of the input/output interface and parameters like MODCOD, frame size, PL pilots, and roll-off factor. Also, they support using SDR devices (RTL-SDR, USRP, PlutoSDR, and BladeRF) as input/output interfaces.

This repository is a fork of drmpeg's [gr-dvbs2rx](http://github.com/drmpeg/gr-dvbs2rx) original project, including the SIMD-accelerated LDPC decoder from [xdsopl/LDPC](https://github.com/xdsopl/LDPC). Among a variety of improvements, this fork adds:
- The physical layer blocks required for a fully-fledged receiver.
- The flexible `dvbs2-tx` and `dvbs2-rx` command-line applications.
- A new BCH decoder implementation that is approximately 2.5x faster than the original (introduced in version 1.3.0)

## DVB-S2X mode-166 demapper

The normal-frame 16APSK 25/36 demapper supports ETSI EN 302 307-2 V1.4.1
Table 17a mode 166 (PLS 166/167, pilots off/on). It uses the Table 11a
linear-channel radius ratio 2.77 and Table 9a interleaver pattern 2310,
with the existing normal 25/36 LDPC/BCH blocks. Short 25/36 frames are
rejected. The demapper QA compares three complete frames against the
independent GNU Radio `dtv` transmitter.

This is a demapper/FEC building block, not a claim that the legacy
`dvbs2-rx` application performs extended-PLS acquisition or mode switching.
WaveScope supplies its own ordinary-PLHEADER extraction. Other Table 17a
profiles, VL-SNR framing and Annex E superframes require separate work.

## Adaptive native building blocks

`ldpc_decoder_bb(..., debug_level=0, max_batch_wait_ms=0)` accepts an optional
ninth argument. Zero preserves full-SIMD batching and the existing partial
tail handling at actual upstream EOF. Values 1..1000 enable bounded waiting
for complete partial SIMD batches on a still-open input. The first complete
frame starts the window; a full SIMD batch is decoded as soon as available.
Incomplete frames never become output. Waiting retains at most one SIMD
batch, sleeps between idle checks (at most 10 ms), and remains responsive to
Stop. Output backpressure, decoding and OS/GNU Radio scheduling can extend the
wait: this is scheduler-bound latency, **not hard realtime**.

Feedback `simd_size`, PDU length, frame ordinals and reference tags describe
only actual frames, including failed decoding attempts, never padding lanes.
The default path and full-batch decoding/padding are unchanged.

`PLFRAME_SOURCE_RANGE` keeps its existing `start`/`end` source coordinates
and now includes an exact PMT boolean `pilots` from that frame's decoded PLS.
The associated `XFECFRAME` `(modcod, short)` tag is unchanged. This metadata
does not relax acquisition, FEC or payload-integrity gates, and these native
prerequisites alone do not provide adaptive application-level GSE recovery.

## License

The project is licensed under GPLv3 and was developed primarily for non-commercial research, experimentation, and education. Please feel free to contribute or get in touch to request features or report any problems.

## User Guide

- [Supported operation modes and limitations.](docs/support.md)
- [Installation instructions.](docs/installation.md)
- [Usage instructions.](docs/usage.md)
- [Experiment-only CPU symbol, LLR and frame export.](docs/reference-export.md)
- [Finite-input receiver startup and carrier correction.](docs/startup.md)

## Main Authors

- [Ahmet Inan](https://github.com/xdsopl)
- [Igor Freire](https://github.com/igorauad)
- [Ron Economos](https://github.com/drmpeg/)

## Further Information

- [Igor Freire's talk at GRCon22: "gr-dvbs2rx: An Overview of the project state and path forward."](https://www.youtube.com/watch?v=qcqvfElQUVk&t)
