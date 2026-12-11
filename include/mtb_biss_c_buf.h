/***************************************************************************//**
 * \file mtb_biss_c_buf.h
 *
 * \brief
 * Fixed-size ring buffer for captured BiSS-C monitor frames.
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

#ifndef MTB_BISS_C_BUF_H
#define MTB_BISS_C_BUF_H

#include "mtb_biss_c.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    mtb_biss_c_buf_slot_t* slots;
    volatile uint16_t wr_ptr;
    volatile uint16_t rd_ptr;
    volatile uint16_t count;
    volatile uint16_t pending_status;
    uint32_t dropped_count;
    uint32_t overrun_count;
} mtb_biss_c_buf_t;

/**
 * \brief Resets ring positions, counters, and pending status.
 *
 * \param buffer Ring buffer state to reset.
 */
void mtb_biss_c_buf_reset(mtb_biss_c_buf_t* buffer);

/**
 * \brief Stores one complete captured frame in the ring buffer.
 *
 * All members of \p frame except \c index are copied into the next slot. The
 * slot is not modified after it is stored.
 *
 * \param buffer Ring buffer state.
 * \param frame Complete frame: CDS, CDM, capture status, data channel, and MA
 *              measurement.
 *
 * \return \c CY_RSLT_SUCCESS or the selected full-buffer policy status.
 */
cy_rslt_t mtb_biss_c_buf_push(
    mtb_biss_c_buf_t* buffer,
    const mtb_biss_c_buf_slot_t* frame);

/**
 * \brief Removes and returns the oldest stored frame.
 *
 * \param buffer Ring buffer state.
 * \param frame Output slot for the oldest frame.
 *
 * \return \c CY_RSLT_SUCCESS or \ref MTB_BISS_C_RSLT_BUFFER_EMPTY.
 */
cy_rslt_t mtb_biss_c_buf_pop(
    mtb_biss_c_buf_t* buffer,
    mtb_biss_c_buf_slot_t* frame);

/**
 * \brief Copies the most recent stored frames without removing them from the buffer.
 *
 * Frames are copied newest first. When fewer frames are available than
 * requested, \p requested_count is reduced to the available count.
 *
 * \param buffer Ring buffer state.
 * \param frames Output array for copied slots.
 * \param requested_count Requested frame count and returned available count.
 *
 * \return \c CY_RSLT_SUCCESS or \ref MTB_BISS_C_RSLT_BUFFER_EMPTY.
 */
cy_rslt_t mtb_biss_c_buf_get_recent(
    const mtb_biss_c_buf_t* buffer,
    mtb_biss_c_buf_slot_t* frames,
    uint16_t* requested_count);

/**
 * \brief Returns and clears accumulated full-buffer status flags.
 *
 * \param buffer Ring buffer state.
 *
 * \return Pending status flags, or zero when none are pending.
 */
uint16_t mtb_biss_c_buf_take_pending_status(mtb_biss_c_buf_t* buffer);

#ifdef __cplusplus
}
#endif

#endif /* MTB_BISS_C_BUF_H */
