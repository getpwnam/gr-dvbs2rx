#!/usr/bin/env python
# -*- coding: utf-8 -*-
#
# Copyright 2023 Igor Freire.
#
# SPDX-License-Identifier: GPL-3.0-or-later
#

import random
import time
from math import pi
from queue import Empty, Queue

import numpy as np
import pmt
from gnuradio import blocks, dtv, gr, gr_unittest

try:
    from python.dvbs2rx import (C3_4, C4_5, C5_6, C25_36, FECFRAME_NORMAL,
                                FECFRAME_SHORT, INFO_OFF, MOD_16APSK,
                                MOD_32APSK, OM_CODEWORD, OM_MESSAGE,
                                STANDARD_DVBS2, bch_decoder_bb, ldpc_decoder_bb,
                                plsync_cc, rotator_cc, xfecframe_demapper_cb)
except ImportError:
    from gnuradio.dvbs2rx import (C3_4, C4_5, C5_6, C25_36, FECFRAME_NORMAL,
                                  FECFRAME_SHORT, INFO_OFF, MOD_16APSK,
                                  MOD_32APSK, OM_CODEWORD, OM_MESSAGE,
                                  STANDARD_DVBS2, bch_decoder_bb, ldpc_decoder_bb,
                                  plsync_cc, rotator_cc, xfecframe_demapper_cb)


class held_open_llr_source(gr.sync_block):
    """Deliberately never returns WORK_DONE, including while its queue is empty."""

    def __init__(self):
        gr.sync_block.__init__(self, "held_open_llr_source", None, [np.int8])
        self.queue = Queue()
        self.pending = np.empty(0, dtype=np.int8)

    def append(self, llrs):
        self.queue.put(np.asarray(llrs, dtype=np.uint8).view(np.int8))

    def work(self, input_items, output_items):
        if not len(self.pending):
            try:
                self.pending = self.queue.get_nowait()
            except Empty:
                time.sleep(0.005)
                return 0
        count = min(len(output_items[0]), len(self.pending))
        output_items[0][:count] = self.pending[:count]
        self.pending = self.pending[count:]
        return count


class qa_dtv_round_trip(gr_unittest.TestCase):

    def setUp(self):
        self.tb = gr.top_block()

    def tearDown(self):
        self.tb = None

    def _wait_until(self, predicate, timeout=4):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.005)
        self.assertTrue(predicate(), "held-open decoder did not make progress")

    def _ldpc_graph(self, source, wait_ms, output_mode=OM_MESSAGE, trials=1,
                    framesize=FECFRAME_NORMAL):
        top = gr.top_block()
        decoder = ldpc_decoder_bb(STANDARD_DVBS2, framesize,
                                  C4_5, MOD_16APSK, output_mode,
                                  INFO_OFF, trials, 0,
                                  max_batch_wait_ms=wait_ms)
        decoder.set_reference_export(True)
        sink = blocks.vector_sink_b()
        feedback = blocks.message_debug()
        top.connect(source, decoder, sink)
        top.msg_connect((decoder, "llr_pdu"), (feedback, "store"))
        return top, decoder, sink, feedback

    def _batch_evidence(self, sink):
        evidence = []
        for tag in sink.tags():
            if str(tag.key) != "ldpc_reference":
                continue
            meta, llrs = pmt.car(tag.value), pmt.cdr(tag.value)
            evidence.append((
                tag.offset,
                pmt.to_python(meta),
                bytes(pmt.u8vector_elements(llrs)),
            ))
        return evidence

    def test_ldpc_batch_wait_validation(self):
        for wait_ms in (-1, 1001):
            with self.assertRaises(ValueError):
                self._ldpc_graph(blocks.vector_source_b([127]), wait_ms)
        for wait_ms in (0, 1, 1000):
            self._ldpc_graph(blocks.vector_source_b([127]), wait_ms)

    def test_ldpc_held_open_partial_batches(self):
        rng = np.random.default_rng(2003)
        first = np.full(3 * 64800, 127, dtype=np.uint8)
        # An ordinary failed lane must still count and be included in feedback.
        first[64800:2 * 64800] = rng.choice([127, 129], 64800)
        second = np.full(2 * 64800, 127, dtype=np.uint8)
        for mode, frame_bytes in ((OM_MESSAGE, 6480), (OM_CODEWORD, 8100)):
            with self.subTest(output_mode=mode):
                expected = []
                for burst in (first, second):
                    finite, _, finite_sink, _ = self._ldpc_graph(
                        blocks.vector_source_b(burst.tolist(), False), 0, mode)
                    finite.run()
                    expected.extend(finite_sink.data())
                source = held_open_llr_source()
                top, decoder, sink, feedback = self._ldpc_graph(source, 40, mode)
                top.start()
                try:
                    source.append(first[:32400])
                    self._wait_until(lambda: source.nitems_written(0) == 32400)
                    time.sleep(0.1)
                    self.assertEqual(len(sink.data()), 0)
                    self.assertEqual(feedback.num_messages(), 0)
                    source.append(first[32400:])
                    self._wait_until(lambda: len(sink.data()) == 3 * frame_bytes)
                    self._wait_until(lambda: feedback.num_messages() == 1)
                    self.assertEqual(decoder.nitems_read(0), len(first))
                    time.sleep(0.08)
                    self.assertEqual(len(sink.data()), 3 * frame_bytes)
                    source.append(second)
                    self._wait_until(lambda: len(sink.data()) == 5 * frame_bytes)
                    self._wait_until(lambda: feedback.num_messages() == 2)
                    self.assertEqual(decoder.nitems_read(0), 5 * 64800)
                    self.assertEqual(list(sink.data()), expected)
                    for index, (start, count) in enumerate(((0, 3), (3, 2))):
                        message = feedback.get_message(index)
                        meta = pmt.to_python(pmt.car(message))
                        self.assertEqual(meta["frame_cnt"], start)
                        self.assertEqual(meta["simd_size"], count)
                        self.assertEqual(pmt.length(pmt.cdr(message)), count * 64800)
                    evidence = self._batch_evidence(sink)
                    self.assertEqual(len(evidence), 2)
                    self.assertEqual([entry[0] for entry in evidence],
                                     [0, 3 * frame_bytes])
                    self.assertFalse(evidence[0][1]["batch_converged"])
                    self.assertTrue(evidence[1][1]["batch_converged"])
                finally:
                    top.stop()
                    top.wait()

    def test_ldpc_zero_wait_keeps_open_partial_batch(self):
        source = held_open_llr_source()
        top, _, sink, feedback = self._ldpc_graph(source, 0)
        source.append(np.full(3 * 64800, 127, dtype=np.uint8))
        top.start()
        try:
            self._wait_until(lambda: source.nitems_written(0) == 3 * 64800)
            time.sleep(0.15)
            self.assertEqual(len(sink.data()), 0)
            self.assertEqual(feedback.num_messages(), 0)
        finally:
            top.stop()
            top.wait()

    def test_ldpc_short_held_open_partial_feedback(self):
        source = held_open_llr_source()
        top, decoder, sink, feedback = self._ldpc_graph(
            source, 20, framesize=FECFRAME_SHORT)
        source.append(np.full(2 * 16200 + 500, 127, dtype=np.uint8))
        top.start()
        try:
            self._wait_until(lambda: len(sink.data()) == 2 * 1575)
            self._wait_until(lambda: feedback.num_messages() == 1)
            self.assertEqual(decoder.nitems_read(0), 2 * 16200)
            np.testing.assert_array_equal(sink.data(), np.zeros(2 * 1575))
            message = feedback.get_message(0)
            meta = pmt.to_python(pmt.car(message))
            self.assertEqual(meta["frame_cnt"], 0)
            self.assertEqual(meta["simd_size"], 2)
            self.assertEqual(pmt.length(pmt.cdr(message)), 2 * 16200)
            time.sleep(0.06)
            self.assertEqual(len(sink.data()), 2 * 1575)
            self.assertEqual(feedback.num_messages(), 1)
        finally:
            top.stop()
            top.wait()

    def test_ldpc_partial_wait_does_not_spin_or_flush_immediately(self):
        source = held_open_llr_source()
        top, decoder, sink, _ = self._ldpc_graph(source, 500)
        source.append(np.full(64800, 127, dtype=np.uint8))
        top.start()
        try:
            self._wait_until(lambda: decoder.nitems_read(0) == 64800)
            cpu_start = time.process_time()
            time.sleep(0.15)
            cpu_used = time.process_time() - cpu_start
            self.assertEqual(len(sink.data()), 0)
            # A broad sanity check, not a latency or throughput qualification.
            self.assertLess(cpu_used, 0.1)
            self._wait_until(lambda: len(sink.data()) == 6480)
        finally:
            top.stop()
            top.wait()

    def test_ldpc_bounded_full_batch_and_eof_parity(self):
        rng = np.random.default_rng(2004)
        bits = rng.integers(0, 2, size=33 * 51840, dtype=np.uint8)
        transmitter = gr.top_block()
        source = blocks.vector_source_b(bits.tolist(), False)
        encoder = dtv.dvb_ldpc_bb(dtv.STANDARD_DVBS2, dtv.FECFRAME_NORMAL,
                                  dtv.C4_5, dtv.MOD_OTHER)
        encoded = blocks.vector_sink_b()
        transmitter.connect(source, encoder, encoded)
        transmitter.run()
        codewords = np.asarray(encoded.data(), dtype=np.uint8)
        codewords[np.arange(33) * 64800 + 4] ^= 1
        llrs = np.where(codewords, 129, 127).astype(np.uint8)
        reference = None
        for wait_ms, held_open in ((0, False), (1000, False), (1000, True)):
            received = (held_open_llr_source() if held_open else
                        blocks.vector_source_b(llrs.tolist(), False))
            top, _, sink, _ = self._ldpc_graph(
                received, wait_ms, trials=25)
            if held_open:
                # Full SIMD batches must not wait for EOF or the 1000 ms window.
                received.append(llrs[:32 * 64800])
                top.start()
                try:
                    self._wait_until(lambda: len(sink.data()) == 32 * 6480,
                                     timeout=0.9)
                    received.append(llrs[32 * 64800:])
                    self._wait_until(lambda: len(sink.data()) == 33 * 6480)
                finally:
                    top.stop()
                    top.wait()
            else:
                top.run()
            np.testing.assert_array_equal(sink.data(), np.packbits(bits))
            evidence = self._batch_evidence(sink)
            counts = [entry[1]["simd_size"] for entry in evidence]
            self.assertEqual(sum(counts), 33)
            self.assertIn(counts[0], (16, 32))
            self.assertEqual(counts[-1], 1)
            if reference is None:
                reference = evidence
            else:
                self.assertEqual(evidence, reference)

    def test_ldpc_instances_keep_independent_code_rates(self):
        receivers = []
        for rate, native_rate, message_bits, seed in (
            (dtv.C4_5, C4_5, 51840, 4),
            (dtv.C5_6, C5_6, 54000, 5),
        ):
            rng = np.random.default_rng(seed)
            bits = rng.integers(0, 2, size=32 * message_bits, dtype=np.uint8)
            transmitter = gr.top_block()
            source = blocks.vector_source_b(bits.tolist(), False)
            encoder = dtv.dvb_ldpc_bb(dtv.STANDARD_DVBS2, dtv.FECFRAME_NORMAL,
                                      rate, dtv.MOD_OTHER)
            encoded = blocks.vector_sink_b()
            transmitter.connect(source, encoder, encoded)
            transmitter.run()

            codewords = np.asarray(encoded.data(), dtype=np.uint8)
            self.assertEqual(len(codewords), 32 * 64800)
            codewords[np.arange(32) * 64800 + seed] ^= 1
            llrs = np.where(codewords, 129, 127).astype(np.uint8)
            received = blocks.vector_source_b(llrs.tolist(), False)
            decoder = ldpc_decoder_bb(STANDARD_DVBS2, FECFRAME_NORMAL,
                                      native_rate, MOD_16APSK, OM_MESSAGE,
                                      INFO_OFF, 25, 0)
            decoded = blocks.vector_sink_b()
            self.tb.connect(received, decoder, decoded)
            receivers.append((decoded, np.packbits(bits)))

        self.tb.run()
        for decoded, expected in receivers:
            np.testing.assert_array_equal(decoded.data(), expected)

    def test_s2x_16apsk_25_36_recovers_independent_transmitter_bits(self):
        rng = random.Random(166)
        expected = [rng.getrandbits(1) for _ in range(3 * 64800)]
        source = blocks.vector_source_b(expected, False)
        interleaver = dtv.dvbs2_interleaver_bb(dtv.FECFRAME_NORMAL, dtv.C25_36,
                                               dtv.MOD_16APSK)
        mapper = dtv.dvbs2_modulator_bc(dtv.FECFRAME_NORMAL, dtv.C25_36,
                                        dtv.MOD_16APSK, dtv.INTERPOLATION_OFF)
        demapper = xfecframe_demapper_cb(FECFRAME_NORMAL, C25_36, MOD_16APSK)
        sink = blocks.vector_sink_b()
        self.tb.connect(source, interleaver, mapper, demapper, sink)
        self.tb.run()
        actual = [int(value >= 128) for value in sink.data()]
        self.assertEqual(actual, expected)

    def test_pilotless_carrier_rotator_transitions(self):
        for order, constellation, rate, modcod in (
            (4, dtv.MOD_QPSK, dtv.C1_2, 4),
            (8, dtv.MOD_8PSK, dtv.C3_5, 12),
        ):
            for offset in (-0.18, 0.18):
                with self.subTest(order=order, offset=offset):
                    self.tb = gr.top_block()
                    length = 16200 // int(np.log2(order))
                    rng = np.random.RandomState(42)
                    payload = np.exp(2j * pi *
                                     rng.randint(order, size=length) / order)
                    source = blocks.vector_source_c(tuple(payload) * 24)
                    framer = dtv.dvbs2_physical_cc(dtv.FECFRAME_SHORT, rate,
                                                   constellation,
                                                   dtv.PILOTS_OFF, 0)
                    symbols = blocks.keep_m_in_n(gr.sizeof_gr_complex, 1, 2, 0)
                    channel = rotator_cc(2 * pi * offset)
                    correction = rotator_cc(0, True)
                    correction.set_max_output_buffer(1024)
                    pls = (modcod << 2) | 2
                    sync = plsync_cc(0, 4, 1.0, 0, False, False, 1 << pls, 0)
                    sink = blocks.vector_sink_c()
                    applied = blocks.vector_sink_c()
                    feedback = blocks.message_debug()
                    self.tb.connect(source, framer, symbols, channel,
                                    correction, sync, sink)
                    self.tb.connect(correction, applied)
                    self.tb.msg_connect((sync, 'rotator_phase_inc'),
                                        (correction, 'cmd'))
                    self.tb.msg_connect((sync, 'rotator_phase_inc'),
                                        (feedback, 'store'))
                    self.tb.run()

                    self.assertGreater(sync.get_frame_count(), 12)
                    self.assertGreater(feedback.num_messages(), 2)
                    applied_tags = [
                        tag for tag in applied.tags()
                        if pmt.eq(tag.key, pmt.intern("rot_phase_inc"))
                    ]
                    self.assertGreater(len(applied_tags), 0)
                    for index in range(feedback.num_messages()):
                        message = feedback.get_message(index)
                        increment = pmt.to_double(
                            pmt.dict_ref(message, pmt.intern("inc"),
                                         pmt.PMT_NIL))
                        self.assertAlmostEqual(-increment / (2 * pi),
                                               offset,
                                               delta=1e-4)
                    self.assertAlmostEqual(sync.get_freq_offset(),
                                           offset,
                                           delta=1e-4)
                    corrected = np.asarray(sink.data()[-length:])
                    residual = corrected / payload
                    phase_steps = np.angle(residual[1:] * residual[:-1].conj())
                    self.assertLess(np.max(np.abs(phase_steps)), 1e-3)

    def test_16apsk_normal_5_6_reference_round_trip(self):
        bits = [((index * 73 + index // 7) & 1) for index in range(64800)]
        source = blocks.vector_source_b(bits, False)
        interleaver = dtv.dvbs2_interleaver_bb(dtv.FECFRAME_NORMAL, dtv.C5_6,
                                               dtv.MOD_16APSK)
        modulator = dtv.dvbs2_modulator_bc(dtv.FECFRAME_NORMAL, dtv.C5_6,
                                           dtv.MOD_16APSK,
                                           dtv.INTERPOLATION_OFF)
        demapper = xfecframe_demapper_cb(FECFRAME_NORMAL, C5_6, MOD_16APSK)
        sink = blocks.vector_sink_b()

        self.tb.connect(source, interleaver, modulator, demapper, sink)
        self.tb.run()

        llrs = sink.data()
        self.assertEqual(len(llrs), len(bits))
        self.assertEqual(
            [(llr >= 128) for llr in llrs],
            [bool(bit) for bit in bits],
        )

    def test_16apsk_normal_4_5_reference_round_trip(self):
        bits = [((index * 73 + index // 7) & 1) for index in range(64800)]
        source = blocks.vector_source_b(bits, False)
        interleaver = dtv.dvbs2_interleaver_bb(dtv.FECFRAME_NORMAL, dtv.C4_5,
                                               dtv.MOD_16APSK)
        modulator = dtv.dvbs2_modulator_bc(dtv.FECFRAME_NORMAL, dtv.C4_5,
                                           dtv.MOD_16APSK,
                                           dtv.INTERPOLATION_OFF)
        demapper = xfecframe_demapper_cb(FECFRAME_NORMAL, C4_5, MOD_16APSK)
        sink = blocks.vector_sink_b()

        self.tb.connect(source, interleaver, modulator, demapper, sink)
        self.tb.run()

        llrs = sink.data()
        self.assertEqual(len(llrs), len(bits))
        self.assertEqual(
            [(llr >= 128) for llr in llrs],
            [bool(bit) for bit in bits],
        )

    def test_16apsk_normal_5_6_fec_round_trip(self):
        frame = [((index * 73 + index // 7) & 1) for index in range(53840)]
        bits = frame * 32

        tx_source = blocks.vector_source_b(bits, False)
        bch_encoder = dtv.dvb_bch_bb(dtv.STANDARD_DVBS2, dtv.FECFRAME_NORMAL,
                                     dtv.C5_6)
        ldpc_encoder = dtv.dvb_ldpc_bb(dtv.STANDARD_DVBS2, dtv.FECFRAME_NORMAL,
                                       dtv.C5_6, dtv.MOD_OTHER)
        encoded_sink = blocks.vector_sink_b()
        self.tb.connect(tx_source, bch_encoder, ldpc_encoder, encoded_sink)
        self.tb.run()

        self.tb = gr.top_block()
        encoded_source = blocks.vector_source_b(encoded_sink.data(), False)
        interleaver = dtv.dvbs2_interleaver_bb(dtv.FECFRAME_NORMAL, dtv.C5_6,
                                               dtv.MOD_16APSK)
        modulator = dtv.dvbs2_modulator_bc(dtv.FECFRAME_NORMAL, dtv.C5_6,
                                           dtv.MOD_16APSK,
                                           dtv.INTERPOLATION_OFF)
        demapper = xfecframe_demapper_cb(FECFRAME_NORMAL, C5_6, MOD_16APSK)
        llr_sink = blocks.vector_sink_b()
        self.tb.connect(encoded_source, interleaver, modulator, demapper,
                        llr_sink)
        self.tb.run()

        self.tb = gr.top_block()
        llr_source = blocks.vector_source_b(llr_sink.data(), False)
        ldpc_decoder = ldpc_decoder_bb(STANDARD_DVBS2, FECFRAME_NORMAL, C5_6,
                                       MOD_16APSK, OM_MESSAGE, INFO_OFF, 25, 0)
        bch_decoder = bch_decoder_bb(STANDARD_DVBS2, FECFRAME_NORMAL, C5_6,
                                     OM_MESSAGE, 0)
        decoded_sink = blocks.vector_sink_b()
        self.tb.connect(llr_source, ldpc_decoder, bch_decoder, decoded_sink)
        self.tb.run()

        expected = [
            sum(bits[offset + bit] << (7 - bit) for bit in range(8))
            for offset in range(0, len(bits), 8)
        ]
        self.assertEqual(bch_decoder.get_frame_count(), 32)
        self.assertEqual(bch_decoder.get_error_count(), 0)
        self.assertEqual(list(decoded_sink.data()), expected)

    def test_16apsk_normal_4_5_fec_round_trip(self):
        frame = [((index * 73 + index // 7) & 1) for index in range(51648)]
        bits = frame * 32

        tx_source = blocks.vector_source_b(bits, False)
        bch_encoder = dtv.dvb_bch_bb(dtv.STANDARD_DVBS2, dtv.FECFRAME_NORMAL,
                                     dtv.C4_5)
        ldpc_encoder = dtv.dvb_ldpc_bb(dtv.STANDARD_DVBS2, dtv.FECFRAME_NORMAL,
                                       dtv.C4_5, dtv.MOD_OTHER)
        encoded_sink = blocks.vector_sink_b()
        self.tb.connect(tx_source, bch_encoder, ldpc_encoder, encoded_sink)
        self.tb.run()

        self.tb = gr.top_block()
        encoded_source = blocks.vector_source_b(encoded_sink.data(), False)
        interleaver = dtv.dvbs2_interleaver_bb(dtv.FECFRAME_NORMAL, dtv.C4_5,
                                               dtv.MOD_16APSK)
        modulator = dtv.dvbs2_modulator_bc(dtv.FECFRAME_NORMAL, dtv.C4_5,
                                           dtv.MOD_16APSK,
                                           dtv.INTERPOLATION_OFF)
        demapper = xfecframe_demapper_cb(FECFRAME_NORMAL, C4_5, MOD_16APSK)
        llr_sink = blocks.vector_sink_b()
        self.tb.connect(encoded_source, interleaver, modulator, demapper,
                        llr_sink)
        self.tb.run()

        self.tb = gr.top_block()
        llr_source = blocks.vector_source_b(llr_sink.data(), False)
        ldpc_decoder = ldpc_decoder_bb(STANDARD_DVBS2, FECFRAME_NORMAL, C4_5,
                                       MOD_16APSK, OM_MESSAGE, INFO_OFF, 25, 0)
        bch_decoder = bch_decoder_bb(STANDARD_DVBS2, FECFRAME_NORMAL, C4_5,
                                     OM_MESSAGE, 0)
        decoded_sink = blocks.vector_sink_b()
        self.tb.connect(llr_source, ldpc_decoder, bch_decoder, decoded_sink)
        self.tb.run()

        expected = [
            sum(bits[offset + bit] << (7 - bit) for bit in range(8))
            for offset in range(0, len(bits), 8)
        ]
        self.assertEqual(bch_decoder.get_frame_count(), 32)
        self.assertEqual(bch_decoder.get_error_count(), 0)
        self.assertEqual(list(decoded_sink.data()), expected)

    def test_32apsk_short_3_4_reference_round_trip(self):
        bits = [((index * 73 + index // 7) & 1) for index in range(16200)]
        source = blocks.vector_source_b(bits, False)
        interleaver = dtv.dvbs2_interleaver_bb(dtv.FECFRAME_SHORT, dtv.C3_4,
                                               dtv.MOD_32APSK)
        modulator = dtv.dvbs2_modulator_bc(dtv.FECFRAME_SHORT, dtv.C3_4,
                                           dtv.MOD_32APSK,
                                           dtv.INTERPOLATION_OFF)
        demapper = xfecframe_demapper_cb(FECFRAME_SHORT, C3_4, MOD_32APSK)
        sink = blocks.vector_sink_b()

        self.tb.connect(source, interleaver, modulator, demapper, sink)
        self.tb.run()

        llrs = sink.data()
        self.assertEqual(len(llrs), len(bits))
        self.assertEqual(
            [(llr >= 128) for llr in llrs],
            [bool(bit) for bit in bits],
        )

    def test_32apsk_short_3_4_fec_round_trip(self):
        frame = [((index * 73 + index // 7) & 1) for index in range(11712)]
        bits = frame * 32

        tx_source = blocks.vector_source_b(bits, False)
        bch_encoder = dtv.dvb_bch_bb(dtv.STANDARD_DVBS2, dtv.FECFRAME_SHORT,
                                     dtv.C3_4)
        ldpc_encoder = dtv.dvb_ldpc_bb(dtv.STANDARD_DVBS2, dtv.FECFRAME_SHORT,
                                       dtv.C3_4, dtv.MOD_OTHER)
        encoded_sink = blocks.vector_sink_b()
        self.tb.connect(tx_source, bch_encoder, ldpc_encoder, encoded_sink)
        self.tb.run()

        self.tb = gr.top_block()
        encoded_source = blocks.vector_source_b(encoded_sink.data(), False)
        interleaver = dtv.dvbs2_interleaver_bb(dtv.FECFRAME_SHORT, dtv.C3_4,
                                               dtv.MOD_32APSK)
        modulator = dtv.dvbs2_modulator_bc(dtv.FECFRAME_SHORT, dtv.C3_4,
                                           dtv.MOD_32APSK,
                                           dtv.INTERPOLATION_OFF)
        demapper = xfecframe_demapper_cb(FECFRAME_SHORT, C3_4, MOD_32APSK)
        llr_sink = blocks.vector_sink_b()
        self.tb.connect(encoded_source, interleaver, modulator, demapper,
                        llr_sink)
        self.tb.run()

        self.tb = gr.top_block()
        llr_source = blocks.vector_source_b(llr_sink.data(), False)
        ldpc_decoder = ldpc_decoder_bb(STANDARD_DVBS2, FECFRAME_SHORT, C3_4,
                                       MOD_32APSK, OM_MESSAGE, INFO_OFF, 25, 0)
        bch_decoder = bch_decoder_bb(STANDARD_DVBS2, FECFRAME_SHORT, C3_4,
                                     OM_MESSAGE, 0)
        decoded_sink = blocks.vector_sink_b()
        self.tb.connect(llr_source, ldpc_decoder, bch_decoder, decoded_sink)
        self.tb.run()

        expected = [
            sum(bits[offset + bit] << (7 - bit) for bit in range(8))
            for offset in range(0, len(bits), 8)
        ]
        self.assertEqual(bch_decoder.get_frame_count(), 32)
        self.assertEqual(bch_decoder.get_error_count(), 0)
        self.assertEqual(list(decoded_sink.data()), expected)


if __name__ == '__main__':
    gr_unittest.run(qa_dtv_round_trip)
