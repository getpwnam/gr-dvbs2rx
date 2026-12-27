#!/usr/bin/env python3
# -*- coding: utf-8 -*-
#
# Copyright (c) 2019-2021 Igor Freire.
#
# SPDX-License-Identifier: GPL-3.0-or-later
#

import random
from math import floor, pi, sqrt

import numpy as np
import pmt
from gnuradio import analog, blocks, digital, gr, gr_unittest

try:
    from gnuradio.dvbs2rx import plsync_cc, rotator_cc
except ImportError:
    from python.dvbs2rx import plsync_cc, rotator_cc

SQRT2_2 = sqrt(2) / 2
JSQRT2_2 = SQRT2_2 * 1j
EXPJ45 = (+SQRT2_2 + JSQRT2_2)
EXPJ135 = (-SQRT2_2 + JSQRT2_2)
EXPJ225 = (-SQRT2_2 - JSQRT2_2)
EXPJ315 = (+SQRT2_2 - JSQRT2_2)


def make_plheader(sof, scrambled_codeword):
    constellations = ((EXPJ45, EXPJ225), (EXPJ135, EXPJ315))
    return sof + tuple(
        constellations[i % 2][(scrambled_codeword >> (63 - i)) & 1]
        for i in range(64))


def gold_sequence(gold_code, length):

    def parity(value, mask):
        return bin(value & mask).count("1") & 1

    x = 0x00001
    y = 0x3FFFF
    for _ in range(gold_code):
        feedback = parity(x, 0x0081)
        x = (x >> 1) | (feedback << 17)

    sequence = []
    for _ in range(length):
        xa = parity(x, 0x8050)
        xb = parity(x, 0x0081)
        xc = x & 1
        x = (x >> 1) | (xb << 17)
        ya = parity(y, 0x04A1)
        yb = parity(y, 0xFF60)
        yc = y & 1
        y = (y >> 1) | (ya << 17)
        sequence.append(((xa ^ yb) << 1) + (xc ^ yc))
    return sequence


def get_test_plframe(pilots, gold_code=0):
    """Generate a PLFRAME for testing

    Returns one of two PLFRAME options: (modcod=21, short_frame=1, pilots=1),
    or (modcod=21, short_frame=1, pilots=0).

    Args:
        pilots (bool]): Whether the test frame should contain pilots.

    Returns:
        (tuple): Tuple containing the PLFRAME (tuple), MODCOD (int), short
            frame flag (bool), and the number of slots (int).

    """
    if (pilots):
        # This PLHEADER corresponds to:
        # {MODCOD: 21, Short FECFRAME: 1, Pilots: 1}
        # {n_mod: 4, S: 45, PLFRAME length: 4212}
        modcod = 21
        short_frame = True
        slots = 45
        plheader = (EXPJ45, EXPJ315, EXPJ225, EXPJ135, EXPJ45, EXPJ135,
                    EXPJ225, EXPJ315, EXPJ45, EXPJ315, EXPJ45, EXPJ135,
                    EXPJ225, EXPJ135, EXPJ225, EXPJ315, EXPJ225, EXPJ135,
                    EXPJ225, EXPJ135, EXPJ45, EXPJ135, EXPJ45, EXPJ135,
                    EXPJ225, EXPJ135, EXPJ225, EXPJ315, EXPJ225, EXPJ135,
                    EXPJ225, EXPJ135, EXPJ45, EXPJ135, EXPJ225, EXPJ315,
                    EXPJ225, EXPJ315, EXPJ225, EXPJ135, EXPJ225, EXPJ315,
                    EXPJ45, EXPJ135, EXPJ45, EXPJ315, EXPJ225, EXPJ135,
                    EXPJ225, EXPJ135, EXPJ225, EXPJ135, EXPJ225, EXPJ135,
                    EXPJ225, EXPJ315, EXPJ225, EXPJ315, EXPJ45, EXPJ135,
                    EXPJ225, EXPJ315, EXPJ45, EXPJ315, EXPJ45, EXPJ315,
                    EXPJ225, EXPJ315, EXPJ45, EXPJ315, EXPJ225, EXPJ135,
                    EXPJ225, EXPJ315, EXPJ45, EXPJ315, EXPJ45, EXPJ135,
                    EXPJ225, EXPJ135, EXPJ225, EXPJ315, EXPJ45, EXPJ315,
                    EXPJ225, EXPJ135, EXPJ45, EXPJ135, EXPJ225, EXPJ315)
        pilot_blk_1 = generate_pilot_blk([
            3, 2, 2, 2, 1, 1, 2, 3, 2, 0, 1, 3, 1, 2, 0, 0, 3, 0, 0, 0, 1, 2,
            2, 3, 2, 2, 3, 3, 1, 2, 3, 2, 3, 1, 1, 0
        ])
        pilot_blk_2 = generate_pilot_blk([
            0, 3, 1, 3, 3, 3, 1, 2, 2, 1, 1, 2, 2, 2, 3, 1, 2, 1, 3, 3, 2, 1,
            3, 0, 3, 1, 3, 1, 0, 0, 2, 0, 3, 2, 2, 2
        ])
        plframe = plheader + tuple(np.zeros(16 * 90)) + pilot_blk_1 + \
            tuple(np.zeros(16 * 90)) + pilot_blk_2 + \
            tuple(np.zeros(13 * 90))
        if gold_code != 0:
            payload = list(plframe[90:])
            sequence = gold_sequence(gold_code, len(payload))
            for block in range(2):
                start = ((block + 1) * 1476) - 36
                payload[start:start + 36] = generate_pilot_blk(
                    sequence[start:start + 36])
            plframe = plheader + tuple(payload)

    else:
        # This PLHEADER corresponds to:
        # {MODCOD: 21, Short FECFRAME: 1, Pilots: 0}
        # {n_mod: 4, S: 45, PLFRAME length: 4140}
        modcod = 21
        short_frame = True
        slots = 45
        plheader = (EXPJ45, EXPJ315, EXPJ225, EXPJ135, EXPJ45, EXPJ135,
                    EXPJ225, EXPJ315, EXPJ45, EXPJ315, EXPJ45, EXPJ135,
                    EXPJ225, EXPJ135, EXPJ225, EXPJ315, EXPJ225, EXPJ135,
                    EXPJ225, EXPJ135, EXPJ45, EXPJ135, EXPJ45, EXPJ135,
                    EXPJ225, EXPJ135, EXPJ225, EXPJ135, EXPJ225, EXPJ315,
                    EXPJ225, EXPJ315, EXPJ45, EXPJ315, EXPJ225, EXPJ135,
                    EXPJ225, EXPJ135, EXPJ225, EXPJ315, EXPJ225, EXPJ135,
                    EXPJ45, EXPJ315, EXPJ45, EXPJ135, EXPJ225, EXPJ315,
                    EXPJ225, EXPJ315, EXPJ225, EXPJ315, EXPJ225, EXPJ315,
                    EXPJ225, EXPJ135, EXPJ225, EXPJ135, EXPJ45, EXPJ315,
                    EXPJ225, EXPJ135, EXPJ45, EXPJ135, EXPJ45, EXPJ135,
                    EXPJ225, EXPJ135, EXPJ45, EXPJ135, EXPJ225, EXPJ315,
                    EXPJ225, EXPJ135, EXPJ45, EXPJ135, EXPJ45, EXPJ315,
                    EXPJ225, EXPJ315, EXPJ225, EXPJ135, EXPJ45, EXPJ135,
                    EXPJ225, EXPJ315, EXPJ45, EXPJ315, EXPJ225, EXPJ135)
        payload = tuple(np.zeros(4140 - 90))
        plframe = plheader + payload

    return plframe, modcod, short_frame, slots


def generate_pilot_blk(scrambler_seq):
    """Generate the 36-symbol pilot block for a given scrambler sequence"""
    assert (len(scrambler_seq) == 36)
    # Start with the unscrambled pilots
    p = EXPJ45 * np.ones(36)
    # Scramble using the supplied scrambler sequence
    for n in range(len(p)):
        Rn = scrambler_seq[n]
        if (Rn == 1):
            p[n] = complex(-p[n].imag, p[n].real)
        elif (Rn == 2):
            p[n] = -p[n]
        elif (Rn == 3):
            p[n] = complex(p[n].imag, -p[n].real)
    return tuple(p)


def replicate_plframes(n, plframe):
    """Replicate a given PLFRAME n times

    Args:
        n : Number of PLFRAMEs to generate.
        plframe (tuple): Test PLFRAME.

    Returns:
        (tuple) IQ sequence with n PLFRAMEs and n+1 PLHEADERs.

    """
    assert (n > 0)
    seq = tuple()
    for _ in range(n):
        seq += plframe
    # Add an extra PLHEADER in the end due to how PLFRAMEs are found
    # between two consecutive SOFs.
    seq += plframe[:90]
    return seq


def calc_noise_std(snr_db):
    """Compute the complex AWGN standard deviation for a target SNR

    This standard deviation is equivalent to sqrt(N0), in the usual N0 notation
    denoting the complex noise variance.

    """
    noise_var = 1.0 / (10**(float(snr_db) / 10))
    return sqrt(noise_var)


def rnd_const_mapper_input(n_symbols, bits_per_sym):
    """Generate random symbols (int numbers) to a constellation mapper input

    Args:
        n_symbols    : Desired number of symbols in the output
        bits_per_sym : Number of bits carried by each const symbol

    Returns:
        Random input symbols

    """
    rndm = random.Random(0)
    n_bits = int(bits_per_sym * n_symbols)
    in_vec = tuple([rndm.randint(0, 1) for i in range(0, n_bits)])
    return in_vec


class qa_plsync_cc(gr_unittest.TestCase):

    def setUp(self):
        self.tb = gr.top_block()
        self.gold_code = 0
        self.tx_gold_code = 0
        self.debug_level = 0
        self.sps = 1.0  # oversampling ratio
        self.freq_est_period = 1
        self.rng = np.random.RandomState(1)

    def tearDown(self):
        self.tb = None

    def _observe(self, symbols):
        plsync = plsync_cc(0, 1, 1.0, 0, True, False, (1 << 64) - 1,
                           (1 << 64) - 1)
        sink = blocks.vector_sink_c()
        self.tb.connect(blocks.vector_source_c(symbols), plsync)
        self.tb.connect(plsync, sink)
        self.tb.run(max_noutput_items=450)
        return plsync, sink, pmt.to_python(plsync.get_unknown_pls())

    def test_reserved_pls_between_standard_frames(self):
        standard, modcod, short_frame, slots = get_test_plframe(False)
        sof = standard[:26]
        dummy = make_plheader(sof, 0x719d83c953422dfa) + (0j, ) * 3240
        # DVB-S2 scrambled PLSC words for 119 and 124; their payload lengths
        # deliberately do not match any of the reserved-code dummy assumptions.
        unknown = make_plheader(sof, 0xe7f415a03ad4446c) + (0j, ) * 4909
        long_unknown = make_plheader(sof, 0x4d5e40f5907e1139) + (0j, ) * 41910
        symbols = (dummy + standard + unknown * 2 + long_unknown +
                   standard * 2 + unknown)
        plsync, sink, snapshot = self._observe(symbols)

        self.assertEqual(plsync.get_frame_count(), 3)
        self.assertEqual(plsync.get_dummy_count(), 1)
        self.assertEqual(len(sink.data()), 3 * slots * 90)
        tags = [
            tag for tag in sink.tags()
            if pmt.symbol_to_string(tag.key) == "XFECFRAME"
        ]
        self.assertEqual([tag.offset for tag in tags],
                         [i * slots * 90 for i in range(3)])
        for tag in tags:
            self.assertEqual(pmt.to_long(pmt.car(tag.value)), modcod)
            self.assertEqual(pmt.to_bool(pmt.cdr(tag.value)), short_frame)

        stats = snapshot[119]
        self.assertEqual(stats["detected_count"], 3)
        observations = stats["observations"]
        offsets = (len(dummy) + len(standard),
                   len(dummy) + len(standard) + len(unknown),
                   len(symbols) - len(unknown))
        self.assertEqual(len(observations), len(offsets))
        for entry, offset in zip(observations, offsets):
            self.assertEqual(entry["symbol_offset"], offset)
            self.assertGreater(entry["correlation"], 0.99)
        self.assertEqual(
            [entry.get("symbols_to_next_sof") for entry in observations],
            [len(unknown), len(unknown), None])
        self.assertEqual(
            snapshot[124]["observations"][0]["symbols_to_next_sof"],
            len(long_unknown))

    def test_reserved_only_observations_are_bounded(self):
        standard, _, _, _ = get_test_plframe(False)
        unknown = make_plheader(standard[:26],
                                0xe7f415a03ad4446c) + (0j, ) * 450
        plsync, sink, snapshot = self._observe(unknown * 20)
        self.assertFalse(plsync.get_locked())
        self.assertEqual(len(sink.data()), 0)
        self.assertEqual(snapshot[119]["detected_count"], 20)
        self.assertEqual(len(snapshot[119]["observations"]), 16)

    def test_inferred_reserved_header_drops_lock_without_payload(self):
        standard, modcod, short_frame, _ = get_test_plframe(False)
        unknown = list(
            make_plheader(standard[:26], 0xe7f415a03ad4446c) + (0j,) * 4910
        )
        rng = np.random.RandomState(7)
        unknown[:26] = np.exp(2j * np.pi * rng.random_sample(26))
        for index in range(4):
            unknown[26 + (2 * index) + 1] *= -1
        symbols = tuple(standard) * 4 + tuple(unknown)
        plsync, sink, snapshot = self._observe(symbols)

        self.assertIn(119, snapshot)
        self.assertGreater(snapshot[119]["inferred_count"], 0)
        self.assertEqual(snapshot[119]["detected_count"], 0)
        tags = [
            tag for tag in sink.tags()
            if pmt.symbol_to_string(tag.key) == "XFECFRAME"
        ]
        self.assertGreaterEqual(len(tags), 2)
        self.assertTrue(all(
            pmt.to_long(pmt.car(tag.value)) == modcod
            and pmt.to_bool(pmt.cdr(tag.value)) == short_frame
            for tag in tags
        ))
        self.assertFalse(plsync.get_locked())

    def test_standard_frames_reacquire_after_inferred_reserved_header(self):
        standard, modcod, short_frame, _ = get_test_plframe(False)
        unknown = list(
            make_plheader(standard[:26], 0xe7f415a03ad4446c) + (0j,) * 4910
        )
        rng = np.random.RandomState(7)
        unknown[:26] = np.exp(2j * np.pi * rng.random_sample(26))
        for index in range(4):
            unknown[26 + (2 * index) + 1] *= -1
        symbols = (
            tuple(standard) * 4
            + tuple(unknown)
            + tuple(standard) * 4
        )
        plsync, sink, snapshot = self._observe(symbols)

        self.assertGreater(snapshot[119]["inferred_count"], 0)
        tags = [
            tag for tag in sink.tags()
            if pmt.symbol_to_string(tag.key) == "XFECFRAME"
        ]
        self.assertGreaterEqual(len(tags), 2)
        self.assertTrue(all(
            pmt.to_long(pmt.car(tag.value)) == modcod
            and pmt.to_bool(pmt.cdr(tag.value)) == short_frame
            for tag in tags
        ))
        self.assertTrue(plsync.get_locked())

    def test_unknown_pls_observation_preserves_negative_source_coordinate(
            self):
        standard, _, _, _ = get_test_plframe(False)
        unknown = (
            make_plheader(standard[:26], 0xe7f415a03ad4446c) + (0j,) * 4910
        )
        self._run_flowgraph(
            1,
            source_coordinates=True,
            source_coord_start=-1000.25,
            symbol_sequence=unknown * 2,
        )
        snapshot = pmt.to_python(self.plsync.get_unknown_pls())
        coordinate = snapshot[119]["observations"][0]["source_sof"]
        self.assertLess(coordinate, 0)
        self.assertAlmostEqual(coordinate, -1000.25)

    def _run_flowgraph(self,
                       nframes,
                       freq_offset=0,
                       noise_std=0,
                       rnd_offset=False,
                       closed_loop=False,
                       pilots=False,
                       debug_tags=True,
                       source_coordinates=False,
                       pilot_sequence=None,
                       symbol_sequence=None,
                       source_coord_start=1000.25,
                       rotator_buffer_size=1024):
        """Set up and run the flowgraph to completion

        Args:
            nframes (int): Number of PLFRAMEs to generate as input.
            freq_offset (float): Frequency offset disturbing the input symbols.
            noise_std (float): Standard deviation of the complex AWGN.
            rnd_offset (bool): Whether to simulate a time offset by prepeding a
                random-length all-zeros interval to the input stream.
            closed_loop (bool): Whether to use the closed-loop architecture,
                where the PL Sync block controls an external rotator block.
            pilots (bool): Whether to use a test PLFRAME containing pilots.
            debug_tags (bool): Wether to debug the XFECFRAME tags.
            source_coordinates (bool): Whether to provide source coordinates.
            pilot_sequence (list): Optional per-frame pilot settings.
            symbol_sequence (tuple): Optional complete symbol stream override.
            source_coord_start (float): First value in the coordinate stream.
            rotator_buffer_size (int): Maximum output buffer size for the
                closed-loop frequency correction rotator.

        Returns:
            (list) List of tags collected by the Tag Debug block if
            debug_tags=True. None otherwise.

        """
        self.tb = gr.top_block()

        # --- PL Sync parameters ---
        acm_vcm = True
        multistream = True
        pls_filter_lo = 0xFFFFFFFFFFFFFFFF
        pls_filter_hi = 0xFFFFFFFFFFFFFFFF

        # --- Input ---
        self._set_test_plframe(pilots)
        in_syms = replicate_plframes(nframes, self.plframe)
        if symbol_sequence is not None:
            in_syms = tuple(symbol_sequence)
        elif pilot_sequence is not None:
            frames = [
                get_test_plframe(enabled, self.tx_gold_code)[0]
                for enabled in pilot_sequence
            ]
            # One trailing PLHEADER is needed to delimit the final payload.
            in_syms = tuple(symbol for frame in frames for symbol in frame)
            in_syms += tuple(frames[0][:90])
        if (rnd_offset):
            delay = 2 * self.rng.randint(1000)
            in_syms = tuple(np.zeros(delay)) + in_syms
            # NOTE: the delay has to be an even number, otherwise the scheduler
            # may not process all the test samples.

        # Append some trailing zeros to ensure the flowgraph runner processes
        # all the PLFRAME IQ samples. That is, if the runner leaves some
        # samples unprocessed, make sure they are zero-padding samples.
        in_syms += tuple(np.zeros(100))
        if source_coordinates:
            source_coord_step = 2.0
            source_coords = tuple(source_coord_start + (source_coord_step * i)
                                  for i in range(len(in_syms)))

        # --- Blocks ---
        src = blocks.vector_source_c(in_syms)
        if source_coordinates:

            class coordinate_source(gr.sync_block):

                def __init__(self, coordinates):
                    gr.sync_block.__init__(
                        self,
                        name="coordinate_source",
                        in_sig=None,
                        out_sig=[np.float64],
                    )
                    self.coordinates = coordinates
                    self.offset = 0

                def work(self, input_items, output_items):
                    remaining = len(self.coordinates) - self.offset
                    produced = min(len(output_items[0]), remaining)
                    if produced == 0:
                        return -1
                    output_items[0][:produced] = self.coordinates[
                        self.offset:self.offset + produced]
                    self.offset += produced
                    return produced

            coord_src = coordinate_source(source_coords)
        phase_rot = 2 * pi * freq_offset
        chan_rot = rotator_cc(phase_rot)  # channel rotation
        freq_corr_rot = rotator_cc(0, True)  # frequency correction
        freq_corr_rot.set_max_output_buffer(rotator_buffer_size)
        noise = analog.noise_source_c(analog.GR_GAUSSIAN, noise_std, 1)
        nadder = blocks.add_cc()
        self.plsync = plsync = plsync_cc(self.gold_code, self.freq_est_period,
                                         self.sps, self.debug_level, acm_vcm,
                                         multistream, pls_filter_lo,
                                         pls_filter_hi)
        if debug_tags:
            snk = blocks.tag_debug(gr.sizeof_gr_complex, "XFECFRAME")
            snk.set_save_all(True)
        else:
            snk = blocks.null_sink(gr.sizeof_gr_complex)

        # Scale the combination of signal+noise such that it achieves unit RMS.
        # This scaling represents a static/converged (ideal) AGC. It is
        # required because the PL Sync block assumes the input has unit RMS.
        rms = sqrt(noise_std**2 + 1)  # assuming the original signal RMS=1
        gain = 1 / rms
        static_agc = blocks.multiply_const_cc(gain)

        # --- Connections ---
        self.tb.connect(src, chan_rot)
        self.tb.connect(chan_rot, (nadder, 0))
        self.tb.connect(noise, (nadder, 1))
        if (closed_loop):
            self.tb.msg_connect((plsync, 'rotator_phase_inc'),
                                (freq_corr_rot, 'cmd'))
            self.tb.connect(nadder, static_agc, freq_corr_rot, plsync, snk)
        else:
            self.tb.connect(nadder, static_agc, plsync, snk)
        if source_coordinates:
            self.tb.connect(coord_src, (plsync, 1))

        # --- Run ---
        self.tb.run()

        if (debug_tags):
            return snk.current_tags()

    def _set_test_plframe(self, pilots):
        """Define the PLFRAME to be used for testing"""
        plframe, modcod, short_frame, slots = get_test_plframe(
            pilots, self.tx_gold_code)
        n_pilot_blks = floor(slots / 16) if pilots else 0
        self.frame_len = ((slots + 1) * 90) + (n_pilot_blks * 36)
        self.xfecframe_len = slots * 90
        self.modcod = modcod
        self.short_frame = short_frame
        self.plframe = plframe

    def _assert_tags(self,
                     tags,
                     key,
                     n_expected,
                     val_expected,
                     offset_expected,
                     val_equality=True,
                     places=7):
        """Assert that tag(s) are located and valued as expected

        Args:
            tags (list): Vector of tags obtained from the Tag Debug block..
            key (str): Key of the tag of interest.
            n_expected (int): Number of tags that were expected.
            val_expected (list): Values expected for each tag.
            offset_expected (list): Symbol index where the tags are expected.
            val_equality (bool): Whether the expected value should be checked
                for equality. Otherwise, expect the tag value to be greater
                than the corresponding `val_expected`.
            places (int): decimal places when checking equality

        """
        assert (type(val_expected) is list)
        assert (type(offset_expected) is list)
        assert (n_expected == len(val_expected))
        assert (n_expected == len(offset_expected))

        # Filter tags by key
        filt_tags = list()
        for tag in tags:
            if (pmt.eq(tag.key, pmt.intern(key))):
                filt_tags.append(tag)

        # Confirm that the number of tags found matches expectation
        self.assertEqual(len(filt_tags), n_expected)

        for i, tag in enumerate(filt_tags):
            if pmt.is_dict(tag.value):
                tag_val = (
                    pmt.to_double(
                        pmt.dict_ref(tag.value, pmt.intern("start"),
                                     pmt.PMT_NIL)),
                    pmt.to_double(
                        pmt.dict_ref(tag.value, pmt.intern("end"),
                                     pmt.PMT_NIL)),
                )
            elif pmt.is_pair(tag.value):
                tag_val = (pmt.to_long(pmt.car(tag.value)),
                           pmt.to_bool(pmt.cdr(tag.value)))
            else:
                tag_val = (pmt.to_double(tag.value), )

            if (not isinstance(val_expected[i], tuple)):
                val_expected[i] = (val_expected[i], )

            for j, val in enumerate(val_expected[i]):
                if (val_equality):
                    self.assertAlmostEqual(tag_val[j], val, places=places)
                else:
                    self.assertTrue(tag_val[j] > val)

            # Check the location (symbol index/offset) of the tag
            self.assertEqual(tag.offset, offset_expected[i])

    def test_detect_ideal_plheader(self):
        """Test detection of ideal/noiseless modulated PLHEADERs

        The PL Sync block shall tag the first data symbol after each PLHEADER,
        i.e., the start of each output XFECFRAME. Each tag must contain the
        correct PLSC information.

        """
        nframes = 2  # at least two PLFRAMEs for locking
        tags = self._run_flowgraph(nframes)
        self._assert_tags(tags, "XFECFRAME", 2,
                          [(self.modcod, self.short_frame),
                           (self.modcod, self.short_frame)],
                          [0, self.xfecframe_len])

    def test_pilot_coherence_ranks_nonzero_gold_code(self):
        self.tx_gold_code = 37
        self.gold_code = self.tx_gold_code
        self._run_flowgraph(2, pilots=True, debug_tags=False)
        matching_score = self.plsync.get_pilot_coherence()

        self.gold_code = 0
        self._run_flowgraph(2, pilots=True, debug_tags=False)
        wrong_score = self.plsync.get_pilot_coherence()

        self.assertGreater(matching_score, 0.99)
        self.assertLess(wrong_score, 0.5)

    def test_source_coordinates(self):
        """Test PLFRAME source ranges from the optional coordinate input."""
        nframes = 2
        source_coord_start = 1000.25
        source_coord_step = 2.0
        tags = self._run_flowgraph(nframes, source_coordinates=True)
        expected_starts = [
            source_coord_start,
            source_coord_start + (source_coord_step * self.frame_len),
        ]
        expected_ranges = [
            (expected_starts[0], expected_starts[1]),
            (expected_starts[1],
             expected_starts[1] + (source_coord_step * self.frame_len)),
        ]
        self._assert_tags(tags, "PLFRAME_SOURCE_RANGE", 2, expected_ranges,
                          [0, self.xfecframe_len])

    def test_source_coordinates_mixed_pilots(self):
        sequence = [False, True, True, False, True, False]
        tags = self._run_flowgraph(len(sequence),
                                   source_coordinates=True,
                                   pilot_sequence=sequence)
        ranges = [
            tag for tag in tags
            if pmt.eq(tag.key, pmt.intern("PLFRAME_SOURCE_RANGE"))
        ]
        xfecframes = [
            tag for tag in tags if pmt.eq(tag.key, pmt.intern("XFECFRAME"))
        ]
        self.assertEqual(len(ranges), len(sequence))
        self.assertEqual(len(xfecframes), len(sequence))
        start = 1000.25
        for index, (tag, xfecframe,
                    pilots) in enumerate(zip(ranges, xfecframes, sequence)):
            end = start + 2.0 * len(get_test_plframe(pilots)[0])
            self.assertEqual(tag.offset, index * self.xfecframe_len)
            self.assertEqual(xfecframe.offset, tag.offset)
            self.assertEqual(pmt.to_long(pmt.car(xfecframe.value)),
                             self.modcod)
            self.assertTrue(pmt.to_bool(pmt.cdr(xfecframe.value)))
            self.assertEqual(
                pmt.to_double(
                    pmt.dict_ref(tag.value, pmt.intern("start"), pmt.PMT_NIL)),
                start)
            self.assertEqual(
                pmt.to_double(
                    pmt.dict_ref(tag.value, pmt.intern("end"), pmt.PMT_NIL)),
                end)
            pilot_value = pmt.dict_ref(tag.value, pmt.intern("pilots"),
                                       pmt.PMT_NIL)
            self.assertTrue(pmt.is_bool(pilot_value))
            self.assertEqual(pmt.to_bool(pilot_value), pilots)
            start = end

    def test_detect_noisy_plheader_open_loop(self):
        """Test detection of a noisy modulated PLHEADER in open loop

        In this case, the PLHEADER is disturbed by frequency offset, AWGN, and
        a time offset (delay). Test the open-loop approach, where the PL Sync
        block does not rely on an external rotator for frequency correction.

        The PL Sync block should detect the PLHEADERs and tag the start of the
        corresponding XFECFRAMEs. The random time offset should not change the
        tag location: the zero samples representing the time offset do not
        reach the output (only the actual XFECFRAMEs are output).

        """
        snr_db = 5.0  # SNR in dB
        fe = 0.2  # normalized frequency offset
        nframes = 2  # at least two PLFRAMEs for locking
        tags = self._run_flowgraph(nframes,
                                   freq_offset=fe,
                                   noise_std=calc_noise_std(snr_db),
                                   rnd_offset=True)
        self._assert_tags(tags, "XFECFRAME", 2,
                          [(self.modcod, self.short_frame),
                           (self.modcod, self.short_frame)],
                          [0, self.xfecframe_len])

    def test_detect_noisy_plheader_closed_loop(self):
        """Test detection of a noisy modulated PLHEADER in closed loop

        Same as the preceding test, but in closed loop.

        """
        snr_db = 5.0  # SNR in dB
        fe = 0.2  # normalized frequency offset
        nframes = 2  # at least two PLFRAMEs for locking
        tags = self._run_flowgraph(nframes,
                                   freq_offset=fe,
                                   noise_std=calc_noise_std(snr_db),
                                   rnd_offset=True,
                                   closed_loop=True)
        self._assert_tags(tags, "XFECFRAME", 2,
                          [(self.modcod, self.short_frame),
                           (self.modcod, self.short_frame)],
                          [0, self.xfecframe_len])

    def test_closed_loop_reacquires_pls_with_dropped_rotator_updates(self):
        standard, modcod, short_frame, _ = get_test_plframe(False)
        unknown = (
            make_plheader(standard[:26], 0xe7f415a03ad4446c) + (0j,) * 4910
        )
        frames = tuple(standard) * 4 + unknown + tuple(standard) * 4
        symbols = list(frames + tuple(standard[:90]))
        shift_start = (4 * len(standard)) + 90
        for index in range(shift_start, len(symbols)):
            symbols[index] *= np.exp(2j * pi * 0.01 * (index - shift_start))

        tags = self._run_flowgraph(1,
                                   closed_loop=True,
                                   rotator_buffer_size=100000,
                                   symbol_sequence=symbols)
        xfecframes = [
            tag for tag in tags
            if pmt.eq(tag.key, pmt.intern("XFECFRAME"))
        ]
        self.assertGreaterEqual(len(xfecframes), 6)
        self.assertTrue(all(
            pmt.to_long(pmt.car(tag.value)) == modcod
            and pmt.to_bool(pmt.cdr(tag.value)) == short_frame
            for tag in xfecframes
        ))
        self.assertEqual(self.plsync.get_frame_count(), len(xfecframes))

    def test_non_plheader_qpsk(self):
        """Test random sequence of noisy QPSK symbols

        This sequence does not contain the PLHEADER and, therefore, it should
        not lead to a false-positive frame detection.

        """
        # Parameters
        snr_db = 0.0
        frame_len = 10000
        agc_rate = 1e-2
        agc_gain = 1
        agc_ref = 1
        acm_vcm = True
        multistream = True
        pls_filter_lo = 0xFFFFFFFFFFFFFFFF
        pls_filter_hi = 0xFFFFFFFFFFFFFFFF

        # Constants
        bits_per_sym = 2
        noise_std = calc_noise_std(snr_db)
        qpsk_const = (EXPJ225, EXPJ315, EXPJ135, EXPJ45)

        # Random input symbols
        in_vec = rnd_const_mapper_input(frame_len, bits_per_sym)

        # Flowgraph
        src = blocks.vector_source_b(in_vec)
        pack = blocks.repack_bits_bb(1, bits_per_sym, "", False,
                                     gr.GR_MSB_FIRST)
        cmap = digital.chunks_to_symbols_bc(qpsk_const)
        noise = analog.noise_source_c(analog.GR_GAUSSIAN, noise_std, 1)
        nadder = blocks.add_cc()
        agc = analog.agc_cc(agc_rate, agc_ref, agc_gain)
        agc.set_max_gain(65536)
        plsync = plsync_cc(self.gold_code, self.freq_est_period, self.sps,
                           self.debug_level, acm_vcm, multistream,
                           pls_filter_lo, pls_filter_hi)
        snk = blocks.tag_debug(gr.sizeof_gr_complex, "SOF")

        # Connect source into flowgraph
        self.tb.connect(src, pack, cmap)
        self.tb.connect(cmap, (nadder, 0))
        self.tb.connect(noise, (nadder, 1))
        self.tb.connect(nadder, agc, plsync, snk)
        self.tb.run()

        # Check if there was any false positive
        tags = snk.current_tags()
        self.assertTrue(len(tags) == 0)

    def test_freq_est_noiseless_rot_stream_open_loop(self):
        """Test frequency offset estimation over noiseless but rotated stream

        Use the open-loop approach, where the PL Sync works standalone without
        an external rotator block.

        Since the PLFRAME stream is noiseless and only rotated, use the default
        period=1 for the coarse frequency offset estimation.

        """
        fe = self.rng.uniform(-.25, .25)  # normalized frequency offset
        nframes = 1  # one frame is enough to estimate
        self._run_flowgraph(nframes, freq_offset=fe, debug_tags=False)
        self.assertAlmostEqual(self.plsync.get_freq_offset(), fe)

    def test_freq_est_noiseless_rot_stream_closed_loop_pilotless_mode(self):
        """Test closed-loop freq. estimation over a noiseless+rotated stream

        Same as the previous test, but in closed-loop.

        """
        fe = self.rng.uniform(-.25, .25)  # normalized frequency offset
        nframes = 3
        # Three frames are enough to produce one fine frequency offset
        # estimate. The second PLHEADER is when the frame synchronizer locks,
        # so it sends the frequency correction to the rotator. On the third
        # PLHEADER, the correction is already applied, so the frequency
        # synchronizer should enter the coarse-corrected state. Finally, the
        # fine estimate is obtained after processing the third payload.
        self._run_flowgraph(nframes,
                            freq_offset=fe,
                            closed_loop=True,
                            debug_tags=False)
        self.assertAlmostEqual(self.plsync.get_freq_offset(), fe)

    def test_freq_est_noiseless_rot_stream_closed_loop_pilot_mode(self):
        """Test closed-loop freq. estimation over a noiseless+rotated stream

        Same as the previous test, but now with PLFRAMEs containing pilot
        symbols so that the pilot-mode fine frequency offset estimation can be
        used by the PL Sync block.

        """
        fe = self.rng.uniform(-.25, .25)  # normalized frequency offset
        nframes = 3  # see the explanation in the previous test
        self._run_flowgraph(nframes,
                            freq_offset=fe,
                            closed_loop=True,
                            pilots=True,
                            debug_tags=False)
        self.assertAlmostEqual(self.plsync.get_freq_offset(), fe)

    def test_carrier_updates_preserve_periodic_estimator(self):
        self.freq_est_period = 20
        for offset in (-2e-5, 2e-5, 0.02):
            with self.subTest(offset=offset):
                self._run_flowgraph(120,
                                    freq_offset=offset,
                                    closed_loop=True,
                                    pilots=True,
                                    debug_tags=False)
                self.assertTrue(self.plsync.get_locked())
                self.assertGreater(self.plsync.get_frame_count(), 100)
                self.assertTrue(self.plsync.get_coarse_freq_corr_state())
                self.assertAlmostEqual(self.plsync.get_freq_offset(),
                                       offset,
                                       places=5)

    def test_freq_est_noisy_rot_stream_closed_loop(self):
        """Test closed-loop freq. estimation over a noisy but rotated stream

        This time, introduce AWGN at various SNR levels. To overcome the noise,
        estimate the coarse frequency offset over a sufficiently large period
        to achieve better averaging. Also, use the closed-loop architecture,
        and PLFRAMEs containing pilot symbols, such that fine frequency offset
        estimations can be used to boost the performance.

        """
        nframes = 200
        # Lock loss resets coarse averaging. At low SNR, use a period that
        # can finish between lock losses rather than requiring 30 frames.
        self.freq_est_period = 5
        for snr_db in reversed(range(0, 10)):
            with self.subTest(snr_db=snr_db):
                fe = self.rng.uniform(-.25, .25)
                self._run_flowgraph(nframes,
                                    freq_offset=fe,
                                    noise_std=calc_noise_std(snr_db),
                                    closed_loop=True,
                                    pilots=True,
                                    debug_tags=False)
                self.assertGreater(self.plsync.get_frame_count(), 0)
                # Expect a rough estimate, especially at low SNR.
                self.assertAlmostEqual(self.plsync.get_freq_offset(),
                                       fe,
                                       places=2)


if __name__ == '__main__':
    gr_unittest.run(qa_plsync_cc)
