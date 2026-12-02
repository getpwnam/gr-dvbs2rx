/* -*- c++ -*- */
/*
 * Copyright 2022 Igor Freire.
 *
 * This file is part of gr-dvbs2rx.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "algorithms.hh"
#include "layered_decoder.hh"

#define FACTOR 2

namespace ldpc_generic {

typedef SIMD<int8_t, 16> simd_type;
typedef NormalUpdate<simd_type> update_type;
typedef OffsetMinSumAlgorithm<simd_type, update_type, FACTOR> algorithm_type;

using decoder_type = LDPCDecoder<simd_type, algorithm_type>;

LDPCDecoderHandle ldpc_dec_init(LDPCInterface* it)
{
    return make_ldpc_decoder<decoder_type>(it);
}

int ldpc_dec_decode(void* context, void* buffer, int8_t* code, int trials)
{
    return (*static_cast<decoder_type*>(context))(buffer, code, trials);
}

} // namespace ldpc_generic
