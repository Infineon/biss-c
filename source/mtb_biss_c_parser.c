/******************************************************************************
 * \file mtb_biss_c_parser.c
 *
 * \brief Private raw-frame decoder and BiSS-C CRC validation helpers.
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
#include <stdbool.h>
#include <stddef.h>

#include "mtb_biss_c_buf.h"
#include "mtb_biss_c_parser.h"

//--------------------------------------------------------------------------------------------------
// mtb_biss_c_parser_get_bit
//--------------------------------------------------------------------------------------------------
/**
 * \brief Extracts one bit from a normalized data channel slot.
 *
 * Bit index 0 is the first data channel bit, stored in bit 31 of \p slot->raw_high.
 * Indexes 32 and above continue at bit 31 of \p slot->raw_low.
 *
 * \param slot Normalized data channel slot.
 * \param bit_index Data channel bit index, below \ref MTB_BISS_C_DATA_CHANNEL_BITS_MAX.
 *
 * \return Bit value, either 0 or 1.
 */
static uint8_t mtb_biss_c_parser_get_bit(const mtb_biss_c_buf_slot_t* slot,
                                         uint16_t bit_index)
{
    uint32_t word;
    uint16_t word_bit = 31U - (bit_index % 32U);

    word = (bit_index < 32U) ? slot->raw_high : slot->raw_low;

    return (uint8_t)((word >> word_bit) & 1UL);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_parser_calculate_crc
//--------------------------------------------------------------------------------------------------
uint16_t mtb_biss_c_parser_calculate_crc(const mtb_biss_c_buf_slot_t* slot,
                                         uint16_t first_bit,
                                         uint16_t bit_count,
                                         uint16_t crc_bits,
                                         uint32_t crc_poly)
{
    uint32_t crc = 0U;
    uint32_t crc_mask = (1UL << crc_bits) - 1UL;
    uint32_t polynomial = crc_poly & crc_mask;

    for (uint16_t offset = 0U; offset < bit_count; offset++)
    {
        uint32_t feedback = (crc >> (crc_bits - 1U)) & 1UL;
        uint32_t input_bit = mtb_biss_c_parser_get_bit(slot,
                                                       first_bit + offset);

        crc = (crc << 1U) & crc_mask;
        if (input_bit != feedback)
        {
            crc ^= polynomial;
        }
    }

    return (uint16_t)((~crc) & crc_mask);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_parser_check_ma
//--------------------------------------------------------------------------------------------------
/**
 * \brief Calculates the MA frequency of a frame and compares it with the expected frequency.
 *
 * The comparison is done in timer ticks: \c ma_periods expected periods last
 * \c ma_periods * (freq_period + 1) ticks, plus or minus \c ma_tol_ticks.
 * Fewer ticks mean a higher MA frequency.
 *
 * \param config Initialized BiSS-C monitor configuration.
 * \param ma_clock_hz Clock of the MA measurement timer in Hz.
 * \param slot Raw slot with the MA measurement and the capture status.
 * \param frame_info Output decoded frame information.
 *
 * \return Frame-level MA status flags, or zero when the frequency is in tolerance.
 */
static uint16_t mtb_biss_c_parser_check_ma(const mtb_biss_c_config_t* config,
                                           uint32_t ma_clock_hz,
                                           const mtb_biss_c_buf_slot_t* slot,
                                           mtb_biss_c_frame_info_t* frame_info)
{
    uint16_t status = 0U;
    uint64_t ticks = (uint64_t)slot->ma_ticks;
    uint64_t expected_ticks;
    uint64_t frequency_hz;

    frame_info->ma_ticks = slot->ma_ticks;
    frame_info->ma_periods = slot->ma_periods;
    frame_info->ma_freq_hz = 0U;

    if (((slot->capture_status & MTB_BISS_C_CAPTURE_MA_INVALID) != 0U) ||
        (slot->ma_ticks == 0U) || (slot->ma_periods == 0U))
    {
        status = MTB_BISS_C_STATUS_MA_INVALID;
    }
    else
    {
        frequency_hz = (((uint64_t)slot->ma_periods * (uint64_t)ma_clock_hz) + (ticks / 2U)) /
                       ticks;
        frame_info->ma_freq_hz = (frequency_hz > UINT32_MAX) ? UINT32_MAX :
                                 (uint32_t)frequency_hz;

        expected_ticks = (uint64_t)slot->ma_periods * ((uint64_t)config->freq_period + 1U);

        if ((ticks + (uint64_t)config->ma_tol_ticks) < expected_ticks)
        {
            status = MTB_BISS_C_STATUS_MA_FREQ_HIGH;
        }
        else if (ticks > (expected_ticks + (uint64_t)config->ma_tol_ticks))
        {
            status = MTB_BISS_C_STATUS_MA_FREQ_LOW;
        }
        else
        {
            /* The MA frequency is within the tolerance.
             * Required by MISRA C:2012 Rule 15.7: an else if chain shall be
             * terminated with an else. */
        }
    }

    return status;
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_parser_parse_frame
//--------------------------------------------------------------------------------------------------
cy_rslt_t mtb_biss_c_parser_parse_frame(
    const mtb_biss_c_config_t* config,
    uint32_t ma_clock_hz,
    const mtb_biss_c_buf_slot_t* slot,
    mtb_biss_c_frame_info_t* frame_info)
{
    uint16_t position_bits;
    uint16_t bit_index = 0U;
    uint16_t received_crc = 0U;
    uint16_t calculated_crc;
    uint16_t status = 0U;

    position_bits = config->channel_bits - MTB_BISS_C_FRAME_ERR_WARN_BITS - config->crc_bits;

    frame_info->cds = slot->cds;
    frame_info->high = 0U;
    frame_info->low = 0U;
    for (uint16_t position_bit = 0U; position_bit < position_bits; position_bit++)
    {
        uint8_t value = mtb_biss_c_parser_get_bit(slot, bit_index);

        bit_index++;

        if ((position_bits > 32U) &&
            (position_bit < (position_bits - 32U)))
        {
            frame_info->high = (frame_info->high << 1U) | value;
        }
        else
        {
            frame_info->low = (frame_info->low << 1U) | value;
        }
    }

    frame_info->error_warning = (uint8_t)(mtb_biss_c_parser_get_bit(slot,
                                                                    bit_index) << 1U);
    bit_index++;
    frame_info->error_warning |= mtb_biss_c_parser_get_bit(slot, bit_index);
    bit_index++;
    frame_info->crc_data_length = position_bits + MTB_BISS_C_FRAME_ERR_WARN_BITS;
    frame_info->crc_data = ((uint64_t)frame_info->high << 32U) | frame_info->low;
    frame_info->crc_data = (frame_info->crc_data << MTB_BISS_C_FRAME_ERR_WARN_BITS) |
                           frame_info->error_warning;

    for (uint16_t crc_bit = 0U; crc_bit < config->crc_bits; crc_bit++)
    {
        received_crc = (uint16_t)((uint16_t)(received_crc << 1U) |
                                  mtb_biss_c_parser_get_bit(slot, bit_index));
        bit_index++;
    }
    frame_info->crc = received_crc;
    frame_info->index = slot->index;
    frame_info->cdm = slot->cdm;

    calculated_crc = mtb_biss_c_parser_calculate_crc(
        slot,
        0U,
        frame_info->crc_data_length,
        config->crc_bits,
        config->crc_poly);

    if (calculated_crc != received_crc)
    {
        status |= MTB_BISS_C_STATUS_CRC_ERROR;
    }

    if ((slot->capture_status & MTB_BISS_C_CAPTURE_CDM_INVALID) != 0U)
    {
        status |= MTB_BISS_C_STATUS_CDM_INVALID;
    }

    status |= mtb_biss_c_parser_check_ma(config, ma_clock_hz, slot, frame_info);
    frame_info->status = status;

    return (status == 0U) ? CY_RSLT_SUCCESS : MTB_BISS_C_RSLT_FROM_STATUS(status);
}
