/***************************************************************************//**
 * \file mtb_biss_c_parser.h
 *
 * \brief
 * Raw BiSS-C frame parsing and CRC validation helpers.
 *
 ***************************************************************************************************
 * \copyright
 * (c) 2026, Infineon Technologies AG, or an affiliate of Infineon
 * Technologies AG.  SPDX-License-Identifier: Apache-2.0
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 **************************************************************************************************/

#ifndef MTB_BISS_C_PARSER_H
#define MTB_BISS_C_PARSER_H

#include "mtb_biss_c.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Capture conditions stored in mtb_biss_c_buf_slot_t::capture_status by the frame-end interrupt
 * and mapped to the public frame-level statuses by the parser. */
/** Capture condition: the MA measurement of the frame is not valid. */
#define MTB_BISS_C_CAPTURE_MA_INVALID   (0x01U)
/** Capture condition: the CDM could not be sampled before the end of the slave timeout. */
#define MTB_BISS_C_CAPTURE_CDM_INVALID  (0x02U)
/** Capture condition: the last MA edge was a CDM return edge and was removed.
 *  The trimmed measurement is valid, so this internal diagnostic is not mapped to a public
 *  status; it is used by UUT and debugging only. */
#define MTB_BISS_C_CAPTURE_MA_TRIMMED   (0x04U)

/**
 * \brief Decodes one normalized data channel, validates its CRC, and checks the MA frequency.
 *
 * The first data channel bit is stored in bit 31 of \p slot->raw_high. If the
 * data channel exceeds 32 bits, the remaining bits continue at bit 31 of
 * \p slot->raw_low. The capture status of the slot is mapped to the
 * frame-level CDM and MA statuses, and all frame-level statuses are stored in
 * \p frame_info->status. The MA frequency is calculated from \p ma_clock_hz.
 *
 * \param config Initialized BiSS-C monitor configuration.
 * \param ma_clock_hz Clock of the MA measurement timer in Hz (CLK_PERI). The
 *                    caller reads it once per read API call.
 * \param slot Raw data channel slot to decode.
 * \param frame_info Output decoded frame information.
 *
 * \return \c CY_RSLT_SUCCESS or cumulative frame-level status flags.
 */
cy_rslt_t mtb_biss_c_parser_parse_frame(
    const mtb_biss_c_config_t* config,
    uint32_t ma_clock_hz,
    const mtb_biss_c_buf_slot_t* slot,
    mtb_biss_c_frame_info_t* frame_info);

/**
 * \brief Calculates the inverted BiSS CRC for consecutive bits in a slot.
 *
 * \param slot Normalized data channel slot.
 * \param first_bit Index of the first bit included in the CRC.
 * \param bit_count Number of bits included in the CRC.
 * \param crc_bits CRC width, up to 16.
 * \param crc_poly CRC polynomial mask; bits above \p crc_bits are ignored.
 *
 * \return Calculated inverted CRC value.
 */
uint16_t mtb_biss_c_parser_calculate_crc(const mtb_biss_c_buf_slot_t* slot,
                                         uint16_t first_bit,
                                         uint16_t bit_count,
                                         uint16_t crc_bits,
                                         uint32_t crc_poly);

#ifdef __cplusplus
}
#endif

#endif /* MTB_BISS_C_PARSER_H */
