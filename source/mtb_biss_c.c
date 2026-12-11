/******************************************************************************
 * \file mtb_biss_c.c
 *
 * \brief Public BiSS-C monitor API and private runtime state.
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

#include <stddef.h>
#include "cy_pdl.h"
#include "cy_syslib.h"
#include "mtb_biss_c.h"
#include "mtb_biss_c_buf.h"
#include "mtb_biss_c_parser.h"

/** Narrowest SPI RX FIFO element width accepted by the SCB hardware. */
#define MTB_BISS_C_RX_ELEMENT_BITS_MIN  (4U)
/** Widest SPI RX FIFO element width accepted by the SCB hardware. */
#define MTB_BISS_C_RX_ELEMENT_BITS_MAX  (32U)
/** Smallest CRC supported by the BiSS-C protocol. */
#define MTB_BISS_C_CRC_BITS_MIN         (6U)
/** Widest CRC supported by the BiSS-C protocol. */
#define MTB_BISS_C_CRC_BITS_MAX         (16U)
/** Widest capture window the interrupt handler can accumulate. */
#define MTB_BISS_C_CAPTURE_BITS_MAX     (128U)
/** Number of RX FIFO elements of the widest capture window at the narrowest element. */
#define MTB_BISS_C_WINDOW_ELEMENTS      ((uint32_t)MTB_BISS_C_CAPTURE_BITS_MAX / \
                                         (uint32_t)MTB_BISS_C_RX_ELEMENT_BITS_MIN)
/** Time between the RX FIFO clear and the check that no frame started around it. It must
 * exceed the latency of the SPI bus-busy status behind the slave select. */
#define MTB_BISS_C_START_CHECK_US       (1U)
/** The MA edge timer is a 16-bit counter; capture differences wrap at this mask. */
#define MTB_BISS_C_MA_TICKS_MASK        (0xFFFFUL)
/** The MA measurement window starts at this rising edge of the burst; the edges before it
 * are excluded so that a CDM return edge merged at the start of the burst is not measured. */
#define MTB_BISS_C_MA_FIRST_EDGE        (2UL)
/** Readouts of the MA captures. The inter-frame gap leaves room for at most one edge, the
 * CDM return edge, during the handler, so one retry yields a consistent readout. */
#define MTB_BISS_C_MA_READ_ATTEMPTS     (2UL)
/** Pins of one GPIO port; \c ma_pin and \c sl_pin must be below it. */
#define MTB_BISS_C_PORT_PINS            (8U)
/** Marks a consumed CDM sample. A GPIO input register never reads all ones. */
#define MTB_BISS_C_CDM_SAMPLE_EMPTY     (UINT32_MAX)

/** Resolved monitor configuration copied from the application at initialization.
 * The negative default IRQ keeps stop a no-op until init succeeds.
 */
static mtb_biss_c_config_t mtb_biss_c_config = { .nvic_number = (IRQn_Type)-1 };
/** Set only by a successful init; start is rejected while it is clear. */
static bool mtb_biss_c_initialized = false;
/** Private ring-buffer metadata associated with the application's slot storage. */
static mtb_biss_c_buf_t mtb_biss_c_buffer;
/** MA part of the frame being assembled: CDM, MA measurement, and capture status. */
static mtb_biss_c_buf_slot_t mtb_biss_c_ma_part;
/** Raw RX FIFO elements of the capture window being assembled, oldest first. */
static uint32_t mtb_biss_c_window[MTB_BISS_C_WINDOW_ELEMENTS];
/** The MA part is captured and waits for the data part of the same frame. */
static bool mtb_biss_c_ma_ready = false;
/** The data part is captured and waits for the MA part of the same frame. */
static bool mtb_biss_c_data_ready = false;

//--------------------------------------------------------------------------------------------------
// mtb_biss_c_capture_element_mask
//--------------------------------------------------------------------------------------------------
/**
 * \brief Returns the bit mask for one configured SPI RX FIFO element.
 *
 * \param element_bits Configured width of the FIFO element, in the range 4 to 32.
 *
 * \return Mask with the least-significant \p element_bits bits set.
 */
static uint32_t mtb_biss_c_capture_element_mask(uint16_t element_bits)
{
    return (element_bits ==
            MTB_BISS_C_RX_ELEMENT_BITS_MAX) ? UINT32_MAX : ((1UL << element_bits) - 1UL);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_channel_mask
//--------------------------------------------------------------------------------------------------
/**
 * \brief Returns the bit mask for one BiSS-C data channel.
 *
 * \param channel_bits Configured data channel length, in the range 1 to 64.
 *
 * \return Mask with the least-significant \p channel_bits bits set.
 */
static uint64_t mtb_biss_c_channel_mask(uint16_t channel_bits)
{
    return (channel_bits >=
            MTB_BISS_C_DATA_CHANNEL_BITS_MAX) ? UINT64_MAX : (((uint64_t)1U << channel_bits) -
                                                              (uint64_t)1U);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_counters_are_distinct
//--------------------------------------------------------------------------------------------------
/**
 * \brief Checks that the MA counters are different counters.
 *
 * \param config Caller-provided monitor configuration.
 *
 * \return \c true when all three counter numbers differ, otherwise \c false.
 */
static bool mtb_biss_c_counters_are_distinct(const mtb_biss_c_config_t* config)
{
    return (config->ma_edge_cnt != config->ma_count_cnt) &&
           (config->ma_edge_cnt != config->ma_end_cnt) &&
           (config->ma_count_cnt != config->ma_end_cnt);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_irq_sources_are_configured
//--------------------------------------------------------------------------------------------------
/**
 * \brief Checks the application-owned setup of the frame-end and window-end sources.
 *
 * The window end must be the only SPI RX interrupt source, raised when the RX FIFO holds
 * one capture window: the handler clears no other RX source. The frame end must be the
 * completion interrupt of the CDM DMA channel.
 *
 * \param config Monitor configuration with valid \c spi_base and \c cdm_dma_base.
 *
 * \return \c true when the RX FIFO trigger level and both interrupt masks match,
 *         otherwise \c false.
 */
static bool mtb_biss_c_irq_sources_are_configured(const mtb_biss_c_config_t* config)
{
    uint32_t rx_level = Cy_SCB_GetRxFifoLevel(config->spi_base);
    uint32_t rx_mask = Cy_SCB_GetRxInterruptMask(config->spi_base);
    uint32_t dma_mask = Cy_DMA_Channel_GetInterruptMask(config->cdm_dma_base,
                                                        config->cdm_dma_channel);

    return (rx_level == ((uint32_t)config->rx_element_count - 1U)) &&
           (rx_mask == CY_SCB_RX_INTR_LEVEL) && (dma_mask == CY_DMA_INTR_MASK);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_monitor_config_is_valid
//--------------------------------------------------------------------------------------------------
/**
 * \brief Checks whether a configuration can be used safely by capture and parsing.
 *
 * Validates the mandatory pointers, the interrupt number, and the MA counters,
 * and checks that the resolved data channel and CRC widths fit into the
 * configured RX FIFO capture window. Zeroed channel and CRC widths are
 * evaluated with their default values. A configuration that passes these checks
 * is then checked against the RX FIFO trigger level and the interrupt masks.
 *
 * \param config Caller-provided monitor configuration.
 *
 * \return \c true when every input parameter is valid, otherwise \c false.
 */
static bool mtb_biss_c_monitor_config_is_valid(const mtb_biss_c_config_t* config)
{
    uint16_t channel_bits;
    uint16_t crc_bits;
    uint32_t capture_bits;
    bool valid = false;

    if ((config != NULL) && (config->buffer != NULL) &&
        (config->spi_base != NULL) &&
        (config->tcpwm_base != NULL) && mtb_biss_c_counters_are_distinct(config) &&
        (config->cdm_sample != NULL) && (config->cdm_dma_base != NULL) &&
        (config->ma_pin < MTB_BISS_C_PORT_PINS) &&
        (config->sl_pin < MTB_BISS_C_PORT_PINS) &&
        (config->nvic_number >= (IRQn_Type)0) &&
        (config->rx_element_bits >= MTB_BISS_C_RX_ELEMENT_BITS_MIN) &&
        (config->rx_element_bits <= MTB_BISS_C_RX_ELEMENT_BITS_MAX) &&
        (config->rx_element_count > 0U))
    {
        channel_bits = (config->channel_bits == 0U) ? (uint16_t)MTB_BISS_C_DATA_CHANNEL_BITS :
                       config->channel_bits;
        crc_bits = (config->crc_bits == 0U) ? (uint16_t)MTB_BISS_C_CRC_BITS : config->crc_bits;
        capture_bits = (uint32_t)config->rx_element_bits * (uint32_t)config->rx_element_count;

        valid = ((channel_bits >= MTB_BISS_C_DATA_CHANNEL_BITS_MIN) &&
                 (channel_bits <= MTB_BISS_C_DATA_CHANNEL_BITS_MAX) &&
                 (crc_bits >= MTB_BISS_C_CRC_BITS_MIN) && (crc_bits <= MTB_BISS_C_CRC_BITS_MAX) &&
                 (channel_bits > (crc_bits + MTB_BISS_C_FRAME_ERR_WARN_BITS)) &&
                 (capture_bits >= ((uint32_t)channel_bits + MTB_BISS_C_FRAME_SERVICE_BITS)) &&
                 (capture_bits <= MTB_BISS_C_CAPTURE_BITS_MAX));
    }

    if (valid)
    {
        valid = mtb_biss_c_irq_sources_are_configured(config);
    }

    return valid;
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_capture_cdm
//--------------------------------------------------------------------------------------------------
/**
 * \brief Reads the CDM bit of the frame from the DMA sample and marks the sample consumed.
 *
 * The master sends the CDM inverted on MA during the slave timeout, and the
 * slave holds SL low until the timeout ends. The DMA copies the MA port before
 * the SL port: a low SL in the sample proves that MA was copied within the timeout.
 * A sample that the DMA has not written since it was last consumed is invalid.
 *
 * \param frame Slot that receives the CDM or the invalid-CDM capture status.
 */
static void mtb_biss_c_capture_cdm(mtb_biss_c_buf_slot_t* frame)
{
    volatile mtb_biss_c_cdm_sample_t* sample = mtb_biss_c_config.cdm_sample;
    uint32_t ma_port = sample->ma_port;
    uint32_t sl_port = sample->sl_port;

    sample->ma_port = MTB_BISS_C_CDM_SAMPLE_EMPTY;
    sample->sl_port = MTB_BISS_C_CDM_SAMPLE_EMPTY;
    /* The channel disables itself after one sample, so a later terminal count, for example
     * of a CDM return edge, cannot overwrite the sample before it is read. */
    Cy_DMA_Channel_Enable(mtb_biss_c_config.cdm_dma_base, mtb_biss_c_config.cdm_dma_channel);

    if ((ma_port == MTB_BISS_C_CDM_SAMPLE_EMPTY) || (sl_port == MTB_BISS_C_CDM_SAMPLE_EMPTY) ||
        (((sl_port >> mtb_biss_c_config.sl_pin) & 1UL) != 0UL))
    {
        frame->capture_status |= MTB_BISS_C_CAPTURE_CDM_INVALID;
    }
    else
    {
        frame->cdm = (((ma_port >> mtb_biss_c_config.ma_pin) & 1UL) != 0UL) ? 0U : 1U;
    }
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_capture_ma
//--------------------------------------------------------------------------------------------------
/**
 * \brief Reads the raw MA measurement of the burst and prepares the edge counter for the next one.
 *
 * The measurement window runs from the second to the last MA rising edge. When
 * the last edge gap exceeds 1.25 mean periods, the last edge is a CDM return
 * edge merged into the burst and is removed from the window. The return edge may
 * arrive at any point of the handler, so the result does not depend on its timing.
 *
 * \param frame Slot that receives the MA measurement or the invalid-MA capture status.
 *
 * \return \c true when the burst has more than \c MTB_BISS_C_MA_FIRST_EDGE edges and so can
 *         be the clock of a frame, otherwise \c false, for example for an isolated CDM
 *         return edge.
 */
static bool mtb_biss_c_capture_ma(mtb_biss_c_buf_slot_t* frame)
{
    TCPWM_Type* tcpwm = mtb_biss_c_config.tcpwm_base;
    /* Every MA edge restarts the end-of-burst counter. Read before the captures, a running
     * counter proves that the restarting edge is already in the captures. */
    bool end_running = ((Cy_TCPWM_Counter_GetStatus(tcpwm, mtb_biss_c_config.ma_end_cnt) &
                         CY_TCPWM_COUNTER_STATUS_COUNTER_RUNNING) != 0U);
    bool consistent = false;
    bool frame_burst;
    uint32_t edges = 0U;
    uint32_t t_window = 0U;
    uint32_t t_prev = 0U;
    uint32_t t_last = 0U;
    uint32_t ticks;
    uint32_t periods;
    uint32_t last_gap;

    /* An unchanged edge count proves that no edge hit the readout. */
    for (uint32_t attempt = 0U; (attempt < MTB_BISS_C_MA_READ_ATTEMPTS) && !consistent;
         attempt++)
    {
        edges = Cy_TCPWM_Counter_GetCounter(tcpwm, mtb_biss_c_config.ma_count_cnt);
        t_window = Cy_TCPWM_Counter_GetCapture1Val(tcpwm, mtb_biss_c_config.ma_edge_cnt);
        t_prev = Cy_TCPWM_Counter_GetCapture0BufVal(tcpwm, mtb_biss_c_config.ma_edge_cnt);
        t_last = Cy_TCPWM_Counter_GetCapture0Val(tcpwm, mtb_biss_c_config.ma_edge_cnt);
        consistent =
            (Cy_TCPWM_Counter_GetCounter(tcpwm, mtb_biss_c_config.ma_count_cnt) == edges);
    }

    Cy_TCPWM_Counter_SetCounter(tcpwm, mtb_biss_c_config.ma_count_cnt, 0U);
    frame_burst = (edges > MTB_BISS_C_MA_FIRST_EDGE);

    if (!consistent || !frame_burst)
    {
        frame->capture_status |= MTB_BISS_C_CAPTURE_MA_INVALID;
        return frame_burst;
    }

    periods = edges - MTB_BISS_C_MA_FIRST_EDGE;
    ticks = (t_last - t_window) & MTB_BISS_C_MA_TICKS_MASK;
    last_gap = (t_last - t_prev) & MTB_BISS_C_MA_TICKS_MASK;

    /* last_gap > 1.25 * ticks / periods, without a division in the interrupt. */
    if ((periods > 1U) &&
        (((uint64_t)last_gap * 4U * (uint64_t)periods) > ((uint64_t)ticks * 5U)))
    {
        periods--;
        ticks = (t_prev - t_window) & MTB_BISS_C_MA_TICKS_MASK;
        frame->capture_status |= MTB_BISS_C_CAPTURE_MA_TRIMMED;
    }
    else if (end_running)
    {
        /* The next burst started, which the inter-frame gap excludes; captures may mix. */
        frame->capture_status |= MTB_BISS_C_CAPTURE_MA_INVALID;
        return true;
    }
    else
    {
        /* No edge followed the burst.
         * Required by MISRA C:2012 Rule 15.7: an else if chain shall be
         * terminated with an else. */
    }

    if (periods > (uint32_t)UINT16_MAX)
    {
        frame->capture_status |= MTB_BISS_C_CAPTURE_MA_INVALID;
        return true;
    }

    frame->ma_ticks = (uint16_t)ticks;
    frame->ma_periods = (uint16_t)periods;

    return true;
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_decode_window
//--------------------------------------------------------------------------------------------------
/**
 * \brief Extracts the CDS bit and the data channel of the frame from the captured window.
 *
 * \param frame Slot that receives the CDS bit and the MSB-aligned data channel.
 */
static void mtb_biss_c_decode_window(mtb_biss_c_buf_slot_t* frame)
{
    uint64_t capture_high = 0U;
    uint64_t capture_low = 0U;
    uint32_t element_count = (uint32_t)mtb_biss_c_config.rx_element_count;
    uint32_t element_bits = (uint32_t)mtb_biss_c_config.rx_element_bits;
    uint32_t element_mask =
        mtb_biss_c_capture_element_mask((uint16_t)mtb_biss_c_config.rx_element_bits);
    uint32_t capture_bits;
    uint32_t frame_bits;
    uint32_t padding_bits;
    uint32_t cds_bit_index;
    uint16_t channel_bits;
    uint64_t channel_data;

    for (uint32_t element = 0U; element < element_count; element++)
    {
        uint32_t rx_element = mtb_biss_c_window[element] & element_mask;

        /* A 128-bit accumulator is required because a frame can exceed 64 bits. */
        capture_high =
            (capture_high <<
             element_bits) | (capture_low >> (MTB_BISS_C_DATA_CHANNEL_BITS_MAX - element_bits));
        capture_low = (capture_low << element_bits) | (uint64_t)rx_element;
    }
    channel_bits = mtb_biss_c_config.channel_bits;
    capture_bits = element_count * element_bits;
    frame_bits = (uint32_t)channel_bits + MTB_BISS_C_FRAME_SERVICE_BITS;
    padding_bits = capture_bits - frame_bits;

    if (padding_bits >= MTB_BISS_C_DATA_CHANNEL_BITS_MAX)
    {
        capture_low = capture_high >> (padding_bits - MTB_BISS_C_DATA_CHANNEL_BITS_MAX);
        capture_high = 0U;
    }
    else if (padding_bits > 0U)
    {
        capture_low =
            (capture_low >>
             padding_bits) | (capture_high <<
                              (MTB_BISS_C_DATA_CHANNEL_BITS_MAX - padding_bits));
        capture_high >>= padding_bits;
    }
    else
    {
        /* The capture window matches the frame exactly.
         * Required by MISRA C:2012 Rule 15.7: an else if chain shall be
         * terminated with an else. */
    }

    cds_bit_index = (uint32_t)channel_bits + MTB_BISS_C_FRAME_STOP_BITS;
    frame->cds =
        (uint8_t)(((cds_bit_index < MTB_BISS_C_DATA_CHANNEL_BITS_MAX) ?
                   (capture_low >> cds_bit_index) :
                   (capture_high >>
                    (cds_bit_index - MTB_BISS_C_DATA_CHANNEL_BITS_MAX))) & (uint64_t)1U);

    /* The stop bit sits at bit 0 of the frame and is discarded. */
    channel_data =
        ((capture_low >>
          MTB_BISS_C_FRAME_STOP_BITS) |
         (capture_high << (MTB_BISS_C_DATA_CHANNEL_BITS_MAX - MTB_BISS_C_FRAME_STOP_BITS))) &
        mtb_biss_c_channel_mask(channel_bits);
    channel_data <<= (MTB_BISS_C_DATA_CHANNEL_BITS_MAX - channel_bits);

    frame->raw_low = (uint32_t)channel_data;
    frame->raw_high = (uint32_t)(channel_data >> 32U);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_handle_frame_end
//--------------------------------------------------------------------------------------------------
/**
 * \brief Captures the MA part of the frame at the end of the MA burst.
 *
 * The CDM sample of the DMA is consumed at every frame end, so a burst that is not a frame
 * cannot leave its sample to the next frame. An isolated CDM return edge is not the clock
 * of a frame and leaves the MA part of the frame unchanged. A new burst replaces an MA part
 * that is still waiting, which belongs to a burst without a capture window.
 */
static void mtb_biss_c_handle_frame_end(void)
{
    mtb_biss_c_buf_slot_t ma_part = { 0U };

    /* Cleared before the sample is read and the channel enabled again: a terminal count
     * right after the enable then completes with its interrupt kept, not cleared here. */
    Cy_DMA_Channel_ClearInterrupt(mtb_biss_c_config.cdm_dma_base,
                                  mtb_biss_c_config.cdm_dma_channel);
    mtb_biss_c_capture_cdm(&ma_part);
    Cy_TCPWM_ClearInterrupt(mtb_biss_c_config.tcpwm_base, mtb_biss_c_config.ma_end_cnt,
                            CY_TCPWM_INT_ON_TC);

    if (mtb_biss_c_capture_ma(&ma_part))
    {
        mtb_biss_c_ma_part = ma_part;
        mtb_biss_c_ma_ready = true;
    }
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_handle_window_end
//--------------------------------------------------------------------------------------------------
/**
 * \brief Reads one capture window from the RX FIFO when it holds a complete window.
 *
 * Exactly \c rx_element_count elements, the oldest, are read: the FIFO holds only whole
 * windows from the start of capture, so they are the window that raised the trigger. Later
 * elements stay in the FIFO for the next trigger. Only the raw elements are copied, so a
 * frame end that follows is not delayed by the decoding.
 *
 * Edges that the MA part has not consumed yet prove that the window belongs to the burst
 * still pending; an MA part waiting at that point belongs to an earlier burst without a
 * window and is discarded. The first complete window of a pending burst is its frame; a
 * later one, for example a window started by an SL edge after the frame, is discarded.
 * Without such edges the window belongs to the waiting MA part, or, when none waits, to no
 * burst and is discarded. The trigger is cleared after the read; it is raised again when
 * another complete window is in the FIFO.
 */
static void mtb_biss_c_handle_window_end(void)
{
    uint32_t element_count = (uint32_t)mtb_biss_c_config.rx_element_count;
    bool burst_pending = (Cy_TCPWM_Counter_GetCounter(mtb_biss_c_config.tcpwm_base,
                                                      mtb_biss_c_config.ma_count_cnt) >
                          MTB_BISS_C_MA_FIRST_EDGE);
    bool complete = (Cy_SCB_SPI_GetNumInRxFifo(mtb_biss_c_config.spi_base) >= element_count);
    bool frame_window;

    if (burst_pending)
    {
        frame_window = !mtb_biss_c_data_ready;
        mtb_biss_c_ma_ready = false;
    }
    else
    {
        frame_window = mtb_biss_c_ma_ready;
    }

    if (complete)
    {
        for (uint32_t element = 0U; element < element_count; element++)
        {
            uint32_t rx_element = Cy_SCB_SPI_Read(mtb_biss_c_config.spi_base);

            /* The configuration check limits element_count to the window size. */
            if (frame_window && (element < MTB_BISS_C_WINDOW_ELEMENTS))
            {
                mtb_biss_c_window[element] = rx_element;
            }
        }

        mtb_biss_c_data_ready = mtb_biss_c_data_ready || frame_window;
    }

    Cy_SCB_ClearRxInterrupt(mtb_biss_c_config.spi_base, CY_SCB_RX_INTR_LEVEL);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_store_complete_frame
//--------------------------------------------------------------------------------------------------
/**
 * \brief Stores the frame once both of its parts are captured.
 *
 * Called after each part, so the stored window cannot be replaced by a later window that
 * the same handler call reads.
 */
static void mtb_biss_c_store_complete_frame(void)
{
    mtb_biss_c_buf_slot_t frame;

    if (mtb_biss_c_ma_ready && mtb_biss_c_data_ready)
    {
        frame = mtb_biss_c_ma_part;
        mtb_biss_c_decode_window(&frame);
        mtb_biss_c_ma_ready = false;
        mtb_biss_c_data_ready = false;
        (void)mtb_biss_c_buf_push(&mtb_biss_c_buffer, &frame);
    }
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_input_isr_handler
//--------------------------------------------------------------------------------------------------
void mtb_biss_c_input_isr_handler(void)
{
    /* The frame end goes first when both are pending, so a window of a burst whose edges
     * are already consumed finds its MA part waiting.
     * Whichever part of the frame comes second stores the frame. The frame end is the
     * completion of the CDM DMA, which the terminal count of ma_end_cnt triggers, so the
     * CDM sample is written before it is read. */
    if ((Cy_DMA_Channel_GetInterruptStatusMasked(mtb_biss_c_config.cdm_dma_base,
                                                 mtb_biss_c_config.cdm_dma_channel) &
         CY_DMA_INTR_MASK) != 0U)
    {
        mtb_biss_c_handle_frame_end();
        mtb_biss_c_store_complete_frame();
    }

    if ((Cy_SCB_GetRxInterruptStatusMasked(mtb_biss_c_config.spi_base) &
         CY_SCB_RX_INTR_LEVEL) != 0U)
    {
        mtb_biss_c_handle_window_end();
        mtb_biss_c_store_complete_frame();
    }
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_clear_rx_fifo_if_bus_idle
//--------------------------------------------------------------------------------------------------
/**
 * \brief Clears the RX FIFO when the SPI bus is idle.
 *
 * Bus busy follows the slave select, so an idle bus means the frame is over and
 * the FIFO holds only completed frames. The check and the clear are atomic:
 * otherwise preemption between them could let a new frame push an element that
 * the clear then drops. The clear also invalidates the RX shift register, so it
 * can still hit a frame that started right at the check; the caller detects this
 * with mtb_biss_c_rx_fifo_stayed_clear().
 *
 * \return \c true when the bus was idle and the FIFO was cleared, otherwise \c false.
 */
static bool mtb_biss_c_clear_rx_fifo_if_bus_idle(void)
{
    uint32_t interrupt_state = Cy_SysLib_EnterCriticalSection();
    bool bus_idle = !Cy_SCB_SPI_IsBusBusy(mtb_biss_c_config.spi_base);

    if (bus_idle)
    {
        Cy_SCB_SPI_ClearRxFifo(mtb_biss_c_config.spi_base);
    }

    Cy_SysLib_ExitCriticalSection(interrupt_state);

    return bus_idle;
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_rx_fifo_stayed_clear
//--------------------------------------------------------------------------------------------------
/**
 * \brief Checks that no frame started around the preceding RX FIFO clear.
 *
 * The clear also invalidates the RX shift register, so a frame whose slave select became
 * active just before or during the clear loses its first element, and the next capture
 * is misaligned by one element. The bus-busy status follows the slave select with a short
 * delay, so the idle check alone cannot exclude this. Called \c MTB_BISS_C_START_CHECK_US
 * microseconds
 * after the clear, the check sees such a frame either as a busy bus or, if the frame is
 * already over, as elements in the RX FIFO.
 *
 * \return \c true when the bus is idle and the RX FIFO is empty, otherwise \c false.
 */
static bool mtb_biss_c_rx_fifo_stayed_clear(void)
{
    uint32_t interrupt_state = Cy_SysLib_EnterCriticalSection();
    bool bus_idle = !Cy_SCB_SPI_IsBusBusy(mtb_biss_c_config.spi_base);
    uint32_t fifo_elements = Cy_SCB_SPI_GetNumInRxFifo(mtb_biss_c_config.spi_base);

    Cy_SysLib_ExitCriticalSection(interrupt_state);

    return bus_idle && (fifo_elements == 0U);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_default_ma_tol_ticks
//--------------------------------------------------------------------------------------------------
/**
 * \brief Returns the default MA frequency tolerance of +/-0.5 MA pulse in timer ticks.
 *
 * \param freq_period Resolved TCPWM period value of the expected MA clock.
 *
 * \return Half of one expected MA period, rounded up and limited to \c UINT16_MAX.
 */
static uint16_t mtb_biss_c_default_ma_tol_ticks(uint32_t freq_period)
{
    uint64_t half_period = ((uint64_t)freq_period + 2U) / 2U;

    return (half_period > (uint64_t)UINT16_MAX) ? (uint16_t)UINT16_MAX : (uint16_t)half_period;
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_monitor_init
//--------------------------------------------------------------------------------------------------
cy_rslt_t mtb_biss_c_monitor_init(const mtb_biss_c_config_t* config)
{
    mtb_biss_c_initialized = false;

    if (!mtb_biss_c_monitor_config_is_valid(config))
    {
        return MTB_BISS_C_RSLT_BAD_PARAM;
    }

    /* Keeps the bound ISR from running before the new configuration is committed. */
    NVIC_DisableIRQ(config->nvic_number);

    mtb_biss_c_config = *config;
    mtb_biss_c_config.freq_period = (config->freq_period == 0U) ?
                                    MTB_BISS_C_USER_FREQ_PERIOD : config->freq_period;
    mtb_biss_c_config.channel_bits = (config->channel_bits == 0U) ?
                                     (uint16_t)MTB_BISS_C_DATA_CHANNEL_BITS : config->channel_bits;
    mtb_biss_c_config.crc_bits = (config->crc_bits == 0U) ?
                                 (uint16_t)MTB_BISS_C_CRC_BITS : config->crc_bits;
    mtb_biss_c_config.crc_poly = (config->crc_poly == 0U) ?
                                 (uint32_t)MTB_BISS_C_CRC_POLY : config->crc_poly;
    mtb_biss_c_config.ma_tol_ticks = (config->ma_tol_ticks == 0U) ?
                                     mtb_biss_c_default_ma_tol_ticks(
        mtb_biss_c_config.freq_period) : config->ma_tol_ticks;

    mtb_biss_c_buffer.slots = config->buffer;
    mtb_biss_c_buf_reset(&mtb_biss_c_buffer);
    mtb_biss_c_ma_ready = false;
    mtb_biss_c_data_ready = false;
    mtb_biss_c_initialized = true;

    return CY_RSLT_SUCCESS;
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_monitor_start
//--------------------------------------------------------------------------------------------------
cy_rslt_t mtb_biss_c_monitor_start(void)
{
    uint32_t timeout_us = MTB_BISS_C_START_TIMEOUT_US;

    if (!mtb_biss_c_initialized)
    {
        return MTB_BISS_C_RSLT_BAD_PARAM;
    }

    /* The waits run with interrupts enabled; only the checks and the clear are atomic.
     * A clear that a frame overlapped is repeated, and every repetition uses the same
     * timeout budget as the wait for an idle bus. */
    for (;;)
    {
        if (mtb_biss_c_clear_rx_fifo_if_bus_idle())
        {
            Cy_SysLib_DelayUs(MTB_BISS_C_START_CHECK_US);

            if (mtb_biss_c_rx_fifo_stayed_clear())
            {
                break;
            }

            timeout_us = (timeout_us > MTB_BISS_C_START_CHECK_US) ?
                         (timeout_us - MTB_BISS_C_START_CHECK_US) : 0U;
        }

        if (timeout_us == 0U)
        {
            return MTB_BISS_C_RSLT_TIMEOUT;
        }

        Cy_SysLib_DelayUs(1U);
        timeout_us--;
    }

    /* A burst cut by the FIFO clear must not be counted into the first measured frame. */
    Cy_TCPWM_Counter_SetCounter(mtb_biss_c_config.tcpwm_base, mtb_biss_c_config.ma_count_cnt, 0U);
    Cy_TCPWM_ClearInterrupt(mtb_biss_c_config.tcpwm_base, mtb_biss_c_config.ma_end_cnt,
                            CY_TCPWM_INT_ON_TC);
    /* A sample of a burst before the start must not be taken for the first frame. */
    mtb_biss_c_config.cdm_sample->ma_port = MTB_BISS_C_CDM_SAMPLE_EMPTY;
    mtb_biss_c_config.cdm_sample->sl_port = MTB_BISS_C_CDM_SAMPLE_EMPTY;
    /* Flags raised while capture was stopped belong to no frame after the FIFO clear. */
    Cy_SCB_ClearRxInterrupt(mtb_biss_c_config.spi_base, CY_SCB_RX_INTR_LEVEL);
    Cy_DMA_Channel_ClearInterrupt(mtb_biss_c_config.cdm_dma_base,
                                  mtb_biss_c_config.cdm_dma_channel);
    /* The one-shot channel may have disabled itself on a burst before the start. */
    Cy_DMA_Channel_Enable(mtb_biss_c_config.cdm_dma_base, mtb_biss_c_config.cdm_dma_channel);
    mtb_biss_c_ma_ready = false;
    mtb_biss_c_data_ready = false;
    NVIC_ClearPendingIRQ(mtb_biss_c_config.nvic_number);
    NVIC_EnableIRQ(mtb_biss_c_config.nvic_number);

    return CY_RSLT_SUCCESS;
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_monitor_stop
//--------------------------------------------------------------------------------------------------
void mtb_biss_c_monitor_stop(void)
{
    NVIC_DisableIRQ(mtb_biss_c_config.nvic_number);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_monitor_get_frame
//--------------------------------------------------------------------------------------------------
cy_rslt_t mtb_biss_c_monitor_get_frame(mtb_biss_c_frame_info_t* frame_info)
{
    mtb_biss_c_buf_slot_t frame;
    cy_rslt_t result;
    uint16_t status;

    if (frame_info == NULL)
    {
        return MTB_BISS_C_RSLT_BAD_PARAM;
    }

    result = mtb_biss_c_buf_pop(&mtb_biss_c_buffer, &frame);

    /* Retrieve status flags accumulated by previous buffer writes. */
    status = mtb_biss_c_buf_take_pending_status(&mtb_biss_c_buffer);

    if (result != CY_RSLT_SUCCESS)
    {
        status |= (uint16_t)CY_RSLT_GET_CODE(result);
        return MTB_BISS_C_RSLT_FROM_STATUS(status);
    }

    result = mtb_biss_c_parser_parse_frame(&mtb_biss_c_config,
                                           Cy_SysClk_ClkPeriGetFrequency(),
                                           &frame,
                                           frame_info);
    status |= (uint16_t)CY_RSLT_GET_CODE(result);

    return (status == 0U) ? CY_RSLT_SUCCESS : MTB_BISS_C_RSLT_FROM_STATUS(status);
}


//--------------------------------------------------------------------------------------------------
// mtb_biss_c_monitor_get_recent_frames
//--------------------------------------------------------------------------------------------------
cy_rslt_t mtb_biss_c_monitor_get_recent_frames(
    mtb_biss_c_frame_info_t* frames_info,
    uint16_t* num)
{
    mtb_biss_c_buf_slot_t frames[MTB_BISS_C_RING_SLOT_COUNT];
    cy_rslt_t result;
    uint16_t status;
    uint32_t ma_clock_hz;

    if ((frames_info == NULL) || (num == NULL))
    {
        return MTB_BISS_C_RSLT_BAD_PARAM;
    }

    result = mtb_biss_c_buf_get_recent(&mtb_biss_c_buffer, frames, num);

    /* Retrieve status flags accumulated by previous buffer writes. */
    status = mtb_biss_c_buf_take_pending_status(&mtb_biss_c_buffer);

    if (result != CY_RSLT_SUCCESS)
    {
        status |= (uint16_t)CY_RSLT_GET_CODE(result);
        return MTB_BISS_C_RSLT_FROM_STATUS(status);
    }

    /* The clock tree is walked once per call, not once per frame. */
    ma_clock_hz = Cy_SysClk_ClkPeriGetFrequency();

    for (uint16_t index = 0U; index < *num; index++)
    {
        result = mtb_biss_c_parser_parse_frame(&mtb_biss_c_config,
                                               ma_clock_hz,
                                               &frames[index],
                                               &frames_info[index]);
        status |= (uint16_t)CY_RSLT_GET_CODE(result);
    }

    return (status == 0U) ? CY_RSLT_SUCCESS : MTB_BISS_C_RSLT_FROM_STATUS(status);
}
