/******************************************************************************
 * \file mtb_biss_c_buf.c
 *
 * \brief Private circular buffer operations for captured BiSS-C frames.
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

#include "mtb_biss_c_buf.h"

//--------------------------------------------------------------------------------------------------
// mtb_biss_c_buf_next_index
//--------------------------------------------------------------------------------------------------
/**
 * \brief Advances a ring position by one slot.
 *
 * \param index Current slot position, below \ref MTB_BISS_C_RING_SLOT_COUNT.
 *
 * \return Next slot position, wrapped to the ring size.
 */
static uint16_t mtb_biss_c_buf_next_index(uint16_t index)
{
    return (uint16_t)((index + 1U) % (uint16_t)MTB_BISS_C_RING_SLOT_COUNT);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_buf_reset
//--------------------------------------------------------------------------------------------------
void mtb_biss_c_buf_reset(mtb_biss_c_buf_t* buffer)
{
    buffer->wr_ptr = 0U;
    buffer->rd_ptr = 0U;
    buffer->count = 0U;
    buffer->pending_status = 0U;
    buffer->dropped_count = 0U;
    buffer->overrun_count = 0U;
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_buf_push
//--------------------------------------------------------------------------------------------------
cy_rslt_t mtb_biss_c_buf_push(
    mtb_biss_c_buf_t* buffer,
    const mtb_biss_c_buf_slot_t* frame)
{
    mtb_biss_c_buf_slot_t* slot;

    if (buffer->count == MTB_BISS_C_RING_SLOT_COUNT)
    {
        #if (MTB_BISS_C_RING_WRITE_MODE == MTB_BISS_C_RING_DROP)
        buffer->dropped_count++;
        buffer->pending_status |= MTB_BISS_C_STATUS_BUFFER_FULL_DROP;
        return MTB_BISS_C_RSLT_BUFFER_FULL_DROP;
        #else
        buffer->rd_ptr = mtb_biss_c_buf_next_index(buffer->rd_ptr);
        buffer->overrun_count++;
        buffer->pending_status |= MTB_BISS_C_STATUS_BUFFER_FULL_OVERRUN;
        #endif
    }
    else
    {
        buffer->count++;
    }

    slot = &buffer->slots[buffer->wr_ptr];
    *slot = *frame;
    slot->index = (uint8_t)buffer->wr_ptr;

    buffer->wr_ptr = mtb_biss_c_buf_next_index(buffer->wr_ptr);

    return CY_RSLT_SUCCESS;
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_buf_pop
//--------------------------------------------------------------------------------------------------
cy_rslt_t mtb_biss_c_buf_pop(
    mtb_biss_c_buf_t* buffer,
    mtb_biss_c_buf_slot_t* frame)
{
    uint32_t interrupt_state = Cy_SysLib_EnterCriticalSection();

    if (buffer->count == 0U)
    {
        Cy_SysLib_ExitCriticalSection(interrupt_state);
        return MTB_BISS_C_RSLT_BUFFER_EMPTY;
    }

    *frame = buffer->slots[buffer->rd_ptr];
    buffer->rd_ptr = mtb_biss_c_buf_next_index(buffer->rd_ptr);
    buffer->count--;

    Cy_SysLib_ExitCriticalSection(interrupt_state);

    return CY_RSLT_SUCCESS;
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_buf_get_recent
//--------------------------------------------------------------------------------------------------
cy_rslt_t mtb_biss_c_buf_get_recent(
    const mtb_biss_c_buf_t* buffer,
    mtb_biss_c_buf_slot_t* frames,
    uint16_t* requested_count)
{
    uint16_t slot_index;

    uint32_t interrupt_state = Cy_SysLib_EnterCriticalSection();
    /* Snapshot keeps the copied frames contiguous if the ISR writes during the loop. */
    uint16_t wr_ptr = buffer->wr_ptr;
    uint16_t count = buffer->count;
    Cy_SysLib_ExitCriticalSection(interrupt_state);

    if (count == 0U)
    {
        return MTB_BISS_C_RSLT_BUFFER_EMPTY;
    }

    if (*requested_count > count)
    {
        *requested_count = count;
    }

    for (uint16_t index = 0U; index < *requested_count; index++)
    {
        slot_index = (uint16_t)((wr_ptr + MTB_BISS_C_RING_SLOT_COUNT - 1U - index) %
                                MTB_BISS_C_RING_SLOT_COUNT);
        frames[index] = buffer->slots[slot_index];
    }

    return CY_RSLT_SUCCESS;
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_buf_take_pending_status
//--------------------------------------------------------------------------------------------------
uint16_t mtb_biss_c_buf_take_pending_status(mtb_biss_c_buf_t* buffer)
{
    uint32_t interrupt_state;
    uint16_t status;

    interrupt_state = Cy_SysLib_EnterCriticalSection();
    status = buffer->pending_status;
    buffer->pending_status = 0U;
    Cy_SysLib_ExitCriticalSection(interrupt_state);

    return status;
}
