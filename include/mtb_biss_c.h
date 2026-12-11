/***************************************************************************//**
 * \file mtb_biss_c.h
 *
 * \brief
 * Public API and configuration contract for the BiSS-C monitor.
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

#ifndef MTB_BISS_C_H
#define MTB_BISS_C_H

#include <stdbool.h>
#include <stdint.h>

#include "cy_pdl.h"
#include "cy_result.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * \defgroup group_biss_c BiSS-C monitor
 * \brief Monitor-only capture and decoding of externally clocked BiSS-C frames.
 *
 * This middleware observes frames supplied by an external BiSS-C master. It
 * does not configure or drive the SPI peripheral, TCPWM counters, GPIO,
 * clocks, MA, or CDM. The application owns all hardware setup, interrupt
 * registration, and the caller-provided ring-buffer storage.
 *
 * For every frame the middleware stores the data channel, the CDS bit, the
 * CDM bit, and the raw MA frequency measurement in one ring-buffer slot.
 *
 * \section group_biss_c_lifecycle Lifecycle
 * Configure the SPI capture path, the MA measurement counters, and the CDM
 * DMA channel, whose completion interrupt is the frame-end interrupt, and create one
 * \c cy_stc_sysint_t for the frame-end interrupt and one for the SPI interrupt,
 * both on the CPU interrupt \c nvic_number, before calling
 * mtb_biss_c_monitor_init(). After successful initialization, register
 * mtb_biss_c_input_isr_handler() for both with Cy_SysInt_Init(), then call
 * mtb_biss_c_monitor_start(). Read captured frames with
 * mtb_biss_c_monitor_get_frame() or mtb_biss_c_monitor_get_recent_frames().
 * Call mtb_biss_c_monitor_stop() before disabling or reconfiguring the
 * interrupts or their hardware.
 *
 * \section group_biss_c_ma MA measurement and CDM
 * Three counters of one TCPWM instance measure the MA burst of each frame:
 * - \c ma_edge_cnt is a free-running 16-bit capture timer clocked by CLK_PERI
 *   with divider 1. Capture 0 is triggered by every MA rising edge, capture 1
 *   by the second MA rising edge of the burst.
 * - \c ma_count_cnt counts the MA rising edges of the burst and triggers
 *   capture 1 of \c ma_edge_cnt on the second edge.
 * - \c ma_end_cnt is a one-shot counter reloaded by every MA rising edge. It
 *   expires 1.25 us after the last edge. Its terminal count triggers a DMA
 *   channel that copies the GPIO input registers of the MA and SL ports into
 *   \c cdm_sample; the completion interrupt of that channel is the frame-end
 *   interrupt, so the sample is always written before the handler reads it.
 *
 * The frame-end interrupt reads the CDM sample and the MA measurement. The
 * window-end interrupt, the SPI RX FIFO trigger level, reads one capture window
 * from the RX FIFO. SL lags MA by the encoder and cable delay, so either can come
 * first; the second one of a frame stores one complete slot. Neither waits for the
 * other. The CDM is sent inverted on MA during the slave timeout, so it is the
 * inverted MA level that the DMA copies 1.25 us after the last MA edge, independent
 * of the interrupt latency. When SL is already high in the same sample, the timeout
 * has ended and the CDM is reported as invalid. The read APIs calculate the MA
 * frequency and compare it with the frequency expected from \c freq_period.
 *
 * The MA frequency must be in the range 1 MHz to 10 MHz and the gap between
 * the last MA clock of a frame and the first MA clock of the next frame must
 * be at least 12.5 us. The MA burst of one frame must not exceed 65535 ticks of
 * the 16-bit \c ma_edge_cnt, about 819 us at a CLK_PERI of 80 MHz. Both events of
 * a frame must occur before the first MA clock of the next frame.
 *
 * \section group_biss_c_concurrency Concurrency and ISR model
 * The interrupt handler is the only producer of captured frames; the
 * foreground read APIs are consumers. mtb_biss_c_monitor_get_recent_frames()
 * is a best-effort snapshot: capture remains enabled while it copies frames.
 * None of the public APIs is reentrant. Do not call the start, stop, or init
 * APIs from interrupt context. The frame-end and window-end interrupts share
 * one CPU interrupt. The CDM is sampled by the DMA, so the interrupt latency
 * only has to keep both events of a frame before the first MA clock of the
 * next frame.
 *
 * \section group_biss_c_results Result handling
 * Read APIs return \c cy_rslt_t values that may combine capture status and
 * decode status. A CRC error does not invalidate decoded frame data: the
 * output \c mtb_biss_c_frame_info_t is populated and the caller must inspect
 * the returned result. A buffer-empty result does not modify output frame
 * storage. Full-buffer status is reported by the next read API and then
 * cleared.
 *
 * \par Call sequence
 * \code{.unparsed}
 * Configure SPI, TCPWM, triggers, and SysInt
 *     -> mtb_biss_c_monitor_init()
 *     -> Cy_SysInt_Init(..., mtb_biss_c_input_isr_handler) for both sources
 *     -> mtb_biss_c_monitor_start()
 *     -> mtb_biss_c_monitor_get_frame() or mtb_biss_c_monitor_get_recent_frames()
 *     -> mtb_biss_c_monitor_stop()
 * \endcode
 *
 * \section group_biss_c_snippets Code snippets
 * The snippets use the aliases of the QSG design (sSPI, Delay, MA_EDGE, MA_COUNT, MA_END)
 * and a 64-bit data channel captured as 3 x 22-bit RX FIFO elements.
 *
 * \subsection group_biss_c_snippet_init Initialization
 * Declare the ring-buffer storage and the two interrupt sources at file scope.
 * \snippet main.c snippet_biss_c_globals
 * Initialize the monitor and register the interrupt handler for both sources.
 * \snippet main.c snippet_biss_c_init
 *
 * \subsection group_biss_c_snippet_start_stop Start and stop capture
 * Start capture after the handler is registered.
 * \snippet main.c snippet_biss_c_start
 * Stop capture; the stored frames remain readable.
 * \snippet main.c snippet_biss_c_stop
 *
 * \subsection group_biss_c_snippet_get_frame Single-frame retrieval
 * Read the oldest unread frame. Any result without
 * \ref MTB_BISS_C_STATUS_BUFFER_EMPTY carries a decoded frame.
 * \snippet main.c snippet_biss_c_get_frame
 *
 * \subsection group_biss_c_snippet_get_recent Recent-frame batch retrieval
 * Read the most recent frames, newest first, without consuming them.
 * \snippet main.c snippet_biss_c_get_recent_frames
 */

/**
 * \defgroup group_biss_c_macros Configuration macros
 * \ingroup group_biss_c
 * \brief Compile-time defaults and ring-buffer policy selection.
 *
 * Compile-time defaults applied by \ref mtb_biss_c_monitor_init when the
 * corresponding runtime parameter is 0.
 */

/** \addtogroup group_biss_c_macros
 * @{
 */

/** Default data channel length used when \c channel_bits is 0. */
#define MTB_BISS_C_DATA_CHANNEL_BITS               (48UL)
/** Upper bound used by data channel length detection. */
#define MTB_BISS_C_DATA_CHANNEL_BITS_MAX           (64UL)
/** Lower bound used by data channel length detection. */
#define MTB_BISS_C_DATA_CHANNEL_BITS_MIN           (9UL)

/** Number of frame slots in the ring buffer. 255 max */
#ifndef MTB_BISS_C_RING_SLOT_COUNT
#define MTB_BISS_C_RING_SLOT_COUNT                 (32UL)
#endif
/** Ring buffer single slot capacity in bytes. Based on size of mtb_biss_c_buf_slot_t 4 words (16
   bytes). */
#define MTB_BISS_C_RING_SLOT_BYTES                 (16UL)

/** Raw byte capacity of the capture ring buffer. */
#ifndef MTB_BISS_C_RING_BUFFER_BYTES
#define MTB_BISS_C_RING_BUFFER_BYTES               \
    (MTB_BISS_C_RING_SLOT_COUNT * MTB_BISS_C_RING_SLOT_BYTES)
#endif

/** Default TCPWM period value for the expected BiSS-C clock. The application applies it to its
   clock generator; the frequency is the peripheral clock divided by this value plus one. */
#define MTB_BISS_C_USER_FREQ_PERIOD                (15UL)
/** CRC width in bits. */
#define MTB_BISS_C_CRC_BITS                        (6UL)
/** Default polynomial mask passed to the CRC calculation when \c crc_poly is 0. */
#ifndef MTB_BISS_C_CRC_POLY
#define MTB_BISS_C_CRC_POLY                        (0x43UL)
#endif

/** Ring write mode: drop newly received frames when the buffer is full. */
#define MTB_BISS_C_RING_DROP                       (0UL)
/** Ring write mode: overwrite the oldest frame when the buffer is full. */
#define MTB_BISS_C_RING_OVERRUN                    (1UL)
/** Selected ring buffer write mode. */
#ifndef MTB_BISS_C_RING_WRITE_MODE
#define MTB_BISS_C_RING_WRITE_MODE                 MTB_BISS_C_RING_DROP
#endif

/** Upper bound, in microseconds, that mtb_biss_c_monitor_start() waits for an idle bus,
 * including repetitions of a FIFO clear that a starting frame overlapped. */
#ifndef MTB_BISS_C_START_TIMEOUT_US
#define MTB_BISS_C_START_TIMEOUT_US                (1000UL)
#endif

/** Width of the control-data select field that precedes the data channel. */
#define MTB_BISS_C_FRAME_CDS_BITS       (1U)
/** Width of the error and warning field carried inside the data channel. */
#define MTB_BISS_C_FRAME_ERR_WARN_BITS  (2U)
/** Width of the stop field that follows the data channel. */
#define MTB_BISS_C_FRAME_STOP_BITS      (1U)
/** Total width of the fields that surround the data channel in a captured frame. */
#define MTB_BISS_C_FRAME_SERVICE_BITS   ((uint32_t)MTB_BISS_C_FRAME_CDS_BITS + \
                                         (uint32_t)MTB_BISS_C_FRAME_STOP_BITS)
/** @} */

#ifndef CY_RSLT_MODULE_MIDDLEWARE_BISS_C
/** Module identifier used to compose the result codes.
 *
 * \note Temporary fallback; replace with the officially allocated BiSS-C module ID.
 */
#define CY_RSLT_MODULE_MIDDLEWARE_BISS_C           CY_RSLT_MODULE_MIDDLEWARE_MW
#endif

/**
 * \defgroup group_biss_c_status Status flags
 * \ingroup group_biss_c
 * \brief Cumulative capture and decode conditions represented in results.
 *
 * Cumulative bitmask flags reported for capture and decode conditions.
 */

/** \addtogroup group_biss_c_status
 * @{
 */

/** Received CRC differs from the computed CRC. */
#define MTB_BISS_C_STATUS_CRC_ERROR                (0x0001U)
/** One or more input parameters are invalid. */
#define MTB_BISS_C_STATUS_BAD_PARAM                (0x0002U)
/** No stored frame is available. */
#define MTB_BISS_C_STATUS_BUFFER_EMPTY             (0x0004U)
/** Buffer is full and the new frame was dropped. */
#define MTB_BISS_C_STATUS_BUFFER_FULL_DROP         (0x0008U)
/** Buffer is full and the oldest frame was overwritten. */
#define MTB_BISS_C_STATUS_BUFFER_FULL_OVERRUN      (0x0010U)
/** The SPI bus did not become idle within \ref MTB_BISS_C_START_TIMEOUT_US. */
#define MTB_BISS_C_STATUS_TIMEOUT                  (0x0020U)
/** Measured MA frequency is above the expected frequency plus the tolerance. */
#define MTB_BISS_C_STATUS_MA_FREQ_HIGH             (0x0040U)
/** Measured MA frequency is below the expected frequency minus the tolerance. */
#define MTB_BISS_C_STATUS_MA_FREQ_LOW              (0x0080U)
/** MA measurement of the frame is not valid; the MA frequency is reported as 0. */
#define MTB_BISS_C_STATUS_MA_INVALID               (0x0100U)
/** CDM could not be sampled before the end of the slave timeout. */
#define MTB_BISS_C_STATUS_CDM_INVALID              (0x0200U)

/** Composes a \c cy_rslt_t error result from a status flag. */
#define MTB_BISS_C_RSLT_FROM_STATUS(status)                              \
    CY_RSLT_CREATE(CY_RSLT_TYPE_ERROR, CY_RSLT_MODULE_MIDDLEWARE_BISS_C,  \
                   (status))

/** @} */

/**
 * \defgroup group_biss_c_results Result codes
 * \ingroup group_biss_c
 * \brief \c cy_rslt_t values returned by the monitor API.
 *
 * Result codes returned by the BiSS-C monitor API.
 */

/** \addtogroup group_biss_c_results
 * @{
 */

/** Received CRC differs from the computed CRC. */
#define MTB_BISS_C_RSLT_CRC_ERROR                 \
    MTB_BISS_C_RSLT_FROM_STATUS(MTB_BISS_C_STATUS_CRC_ERROR)
/** One or more input parameters are invalid. */
#define MTB_BISS_C_RSLT_BAD_PARAM                 \
    MTB_BISS_C_RSLT_FROM_STATUS(MTB_BISS_C_STATUS_BAD_PARAM)
/** No stored frame is available. */
#define MTB_BISS_C_RSLT_BUFFER_EMPTY              \
    MTB_BISS_C_RSLT_FROM_STATUS(MTB_BISS_C_STATUS_BUFFER_EMPTY)
/** Buffer is full and the new frame was dropped. */
#define MTB_BISS_C_RSLT_BUFFER_FULL_DROP          \
    MTB_BISS_C_RSLT_FROM_STATUS(MTB_BISS_C_STATUS_BUFFER_FULL_DROP)
/** Buffer is full and the oldest frame was overwritten. */
#define MTB_BISS_C_RSLT_BUFFER_FULL_OVERRUN       \
    MTB_BISS_C_RSLT_FROM_STATUS(MTB_BISS_C_STATUS_BUFFER_FULL_OVERRUN)
/** The SPI bus did not become idle within \ref MTB_BISS_C_START_TIMEOUT_US. */
#define MTB_BISS_C_RSLT_TIMEOUT                   \
    MTB_BISS_C_RSLT_FROM_STATUS(MTB_BISS_C_STATUS_TIMEOUT)
/** Measured MA frequency is above the expected frequency plus the tolerance. */
#define MTB_BISS_C_RSLT_MA_FREQ_HIGH              \
    MTB_BISS_C_RSLT_FROM_STATUS(MTB_BISS_C_STATUS_MA_FREQ_HIGH)
/** Measured MA frequency is below the expected frequency minus the tolerance. */
#define MTB_BISS_C_RSLT_MA_FREQ_LOW               \
    MTB_BISS_C_RSLT_FROM_STATUS(MTB_BISS_C_STATUS_MA_FREQ_LOW)
/** MA measurement of the frame is not valid. */
#define MTB_BISS_C_RSLT_MA_INVALID                \
    MTB_BISS_C_RSLT_FROM_STATUS(MTB_BISS_C_STATUS_MA_INVALID)
/** CDM could not be sampled before the end of the slave timeout. */
#define MTB_BISS_C_RSLT_CDM_INVALID               \
    MTB_BISS_C_RSLT_FROM_STATUS(MTB_BISS_C_STATUS_CDM_INVALID)
/** @} */

/**
 * \defgroup group_biss_c_common Common types
 * \ingroup group_biss_c
 * \brief Public configuration and decoded-frame types.
 */

/** \addtogroup group_biss_c_common
 * @{
 */

/**
 * \brief Single captured frame stored in caller-owned ring-buffer storage.
 *
 * This type is supplied through mtb_biss_c_config_t::buffer. The middleware
 * writes its members from interrupt context; applications must not modify a
 * slot while capture is active.
 *
 * The raw members hold the data channel only, that is the position data, the
 * error and warning bits, and the CRC. The control-data select bit is stored
 * in \c cds and the stop bit is discarded during capture. The first data
 * channel bit is MSB-aligned at bit 31 of \c raw_high.
 *
 * \c ma_ticks and \c ma_periods hold the raw MA measurement: \c ma_periods
 * MA periods lasted \c ma_ticks CLK_PERI ticks. \c capture_status holds the
 * capture conditions detected by the frame-end interrupt; the read APIs map
 * them to the frame-level status flags.
 */
typedef struct
{
    uint8_t index;          /**< Immutable physical index of this ring-buffer slot. */
    uint8_t cds;            /**< Captured control-data select bit for this frame. */
    uint8_t cdm;            /**< Captured control-data master bit for this frame. */
    uint8_t capture_status; /**< Capture conditions of this frame (internal bits). */
    uint32_t raw_low;       /**< Least-significant 32 data channel bits. */
    uint32_t raw_high;      /**< Most-significant data channel bits, MSB-aligned. */
    uint16_t ma_ticks;      /**< Raw MA measurement: timer ticks. */
    uint16_t ma_periods;    /**< Raw MA measurement: MA periods in \c ma_ticks. */
} mtb_biss_c_buf_slot_t;

/**
 * \brief GPIO input registers of the MA and SL ports at the terminal count of \c ma_end_cnt.
 *
 * The application configures a DMA channel, triggered by the terminal count of
 * \c ma_end_cnt, that copies the \c IN register of the MA port into \c ma_port and then
 * the \c IN register of the SL port into \c sl_port. The middleware reads both in the
 * frame-end interrupt and then marks them as consumed. The sample must be in RAM that
 * the DMA channel can write. On a CPU with a data cache, it must also be in non-cacheable
 * memory; the XMC5000 CPUs have no data cache.
 */
typedef struct
{
    uint32_t ma_port; /**< GPIO \c IN register of the port of the MA pin. */
    uint32_t sl_port; /**< GPIO \c IN register of the port of the SL pin; copied after
                           \c ma_port. */
} mtb_biss_c_cdm_sample_t;

/**
 * \brief Customer-provided hardware and buffer configuration.
 *
 * All pointer members must remain valid from successful initialization until
 * capture is stopped. \c rx_element_bits multiplied by \c rx_element_count
 * must be at least \c channel_bits plus the CDS and stop bits.
 * A zero \c freq_period, \c channel_bits, \c crc_bits, \c crc_poly, or
 * \c ma_tol_ticks selects its documented default.
 *
 * The three counters must be different counters of \c tcpwm_base. The
 * middleware reads and resets only the MA counters.
 *
 * \note The counters of \c tcpwm_base, including the BiSS-C clock replica
 *       that \c freq_period describes, must be clocked by CLK_PERI with
 *       divider 1. The middleware calculates the MA frequency and the expected
 *       MA ticks from the CLK_PERI frequency and cannot detect another divider;
 *       with another divider the MA frequency and the MA statuses are wrong.
 */
typedef struct
{
    mtb_biss_c_buf_slot_t* buffer;          /**< Caller-owned slot array. */
    CySCB_Type* spi_base;                    /**< Preconfigured SPI hardware instance. */
    uint8_t rx_element_bits;                /**< Bit width of one configured SPI RX FIFO element,
                                                 in the range 4 to 32. */
    uint8_t rx_element_count;               /**< Number of RX FIFO elements captured for one frame;
                                                 the RX FIFO trigger level must be this value
                                                 minus one. */
    IRQn_Type nvic_number;                   /**< CPU interrupt shared by the frame-end interrupt
                                                and the SPI interrupt; monitor_start/stop
                                                enable and disable it. */
    uint32_t freq_period;                    /**< TCPWM period value of the expected BiSS-C clock;
                                                the frequency is CLK_PERI (divider 1) divided by
                                                freq_period plus one. It also defines the
                                                expected MA frequency. Zero selects the default. */
    uint16_t channel_bits;                   /**< BiSS-C data channel length; zero selects the
                                                default. */
    uint16_t crc_bits;                       /**< BiSS-C CRC width; zero selects the default. */
    uint32_t crc_poly;                       /**< CRC polynomial mask; zero selects
                                                \ref MTB_BISS_C_CRC_POLY. */
    TCPWM_Type* tcpwm_base;                  /**< TCPWM instance of the counters below. */
    uint32_t ma_edge_cnt;                    /**< Counter capturing MA rising-edge times; its
                                                capture 0 input is MA. */
    uint32_t ma_count_cnt;                   /**< Counter counting MA rising edges of one frame. */
    uint32_t ma_end_cnt;                     /**< Counter detecting the end of the MA burst; its
                                                terminal count triggers the DMA that fills
                                                \c cdm_sample. */
    volatile mtb_biss_c_cdm_sample_t* cdm_sample; /**< Caller-owned DMA destination of the CDM
                                                     sample. */
    DW_Type* cdm_dma_base;                   /**< DataWire instance of the DMA channel that fills
                                                \c cdm_sample. */
    uint32_t cdm_dma_channel;                /**< DMA channel that fills \c cdm_sample; its
                                                completion interrupt is the frame-end interrupt
                                                and must be enabled in its interrupt mask.
                                                The channel must disable itself after its
                                                descriptor (\c CY_DMA_CHANNEL_DISABLED); the
                                                middleware enables it again after each read. */
    uint8_t ma_pin;                          /**< Pin number of MA within its port, 0 to 7. */
    uint8_t sl_pin;                          /**< Pin number of SL within its port, 0 to 7. */
    uint16_t ma_tol_ticks;                   /**< MA frequency tolerance in timer ticks over the
                                                measured periods; zero selects +/-0.5 MA pulse. */
} mtb_biss_c_config_t;

/** @} */

/**
 * \defgroup group_biss_c_functions Monitor operations
 * \ingroup group_biss_c
 * \brief Initialization, interrupt capture, and frame-read APIs.
 */

/** \addtogroup group_biss_c_common
 * @{
 */

/**
 * \brief Decoded information returned for one captured BiSS-C frame.
 *
 * The fields are valid when a read API returns success or frame-level
 * statuses. They are not modified when mtb_biss_c_monitor_get_frame() returns
 * \ref MTB_BISS_C_RSLT_BUFFER_EMPTY.
 */
typedef struct
{
    uint8_t cds;              /**< Control-data select bit. */
    uint32_t high;            /**< Upper position data, up to 32 bits. */
    uint32_t low;             /**< Lower position data, up to 32 bits. */
    uint8_t error_warning;    /**< Error and warning bits reported by the slave. */
    uint16_t crc;             /**< CRC value taken from the frame. */
    uint64_t crc_data;        /**< Data the CRC was calculated over. */
    uint16_t crc_data_length; /**< Length of crc_data in bits. */
    uint16_t index;           /**< Ring buffer slot index the frame came from. */
    uint8_t cdm;              /**< CDM bit of this frame; not valid with
                                   \ref MTB_BISS_C_STATUS_CDM_INVALID. */
    uint16_t status;          /**< Frame-level MTB_BISS_C_STATUS_* flags of this frame. */
    uint32_t ma_freq_hz;      /**< Measured MA frequency in Hz; 0 with
                                   \ref MTB_BISS_C_STATUS_MA_INVALID. */
    uint16_t ma_ticks;        /**< Raw MA measurement: timer ticks. */
    uint16_t ma_periods;      /**< Raw MA measurement: MA periods in ma_ticks. */
} mtb_biss_c_frame_info_t;

/** @} */

/** \addtogroup group_biss_c_functions
 * @{
 */

/**
 * Initializes the BiSS-C monitor configuration.
 *
 * The application configures the SPI peripheral, the TCPWM counters, the DMA channel
 * that fills \c cdm_sample, and the frame-end and SPI interrupt sources before calling
 * this function: the RX FIFO trigger level \c rx_element_count minus one, the RX trigger
 * as the only SPI RX interrupt source (\c CY_SCB_RX_INTR_LEVEL), and the completion
 * interrupt of the DMA channel (\c CY_DMA_INTR_MASK). It must register
 * \ref mtb_biss_c_input_isr_handler after this function returns successfully
 * and before starting capture. This function does not configure SPI, TCPWM, or DMA
 * and does not register the interrupt; it only reads back the trigger level and the two
 * interrupt masks. It disables \c nvic_number until
 * mtb_biss_c_monitor_start() and discards the frames stored in the ring buffer.
 *
 * \param config Customer-provided hardware and buffer configuration. It must
 *               not be \c NULL. Its buffer, spi_base, tcpwm_base, cdm_sample, and
 *               cdm_dma_base members must be valid, \c ma_pin and \c sl_pin must be pin
 *               numbers 0 to 7, \c nvic_number must be the CPU interrupt of the
 *               frame-end and SPI interrupts, the three counters must be different,
 *               and its capture geometry must match the SPI capture window.
 *
 * \return \c CY_RSLT_SUCCESS when the monitor is initialized, or
 *         \ref MTB_BISS_C_RSLT_BAD_PARAM when \p config is invalid or the RX FIFO
 *         trigger level or an interrupt mask differs from the values above. On an
 *         error result the monitor must not be started.
 *
 * \note Call only from foreground context. This API is not reentrant.
 */
cy_rslt_t mtb_biss_c_monitor_init(const mtb_biss_c_config_t* config);

/**
 * Handles the frame-end interrupt of the CDM DMA channel and the window-end interrupt of
 * the SPI.
 *
 * At the frame end the handler reads the CDM sample that the DMA copied at the terminal
 * count of \c ma_end_cnt and the MA measurement, and clears the interrupts of the DMA
 * channel and of \c ma_end_cnt. A sample that the DMA has not written since the previous
 * frame end reports \ref MTB_BISS_C_STATUS_CDM_INVALID. At the window
 * end, when the RX FIFO holds \c rx_element_count elements, it reads the oldest
 * \c rx_element_count elements as one capture window; later elements stay for the next
 * window end. Whichever part of a frame comes second stores the frame with one ring-buffer
 * write; neither part waits for the other. When both are pending, the frame end is served
 * first.
 *
 * A window that closes while MA edges are not consumed by a frame end belongs to that
 * burst; a later window of the same burst is discarded. A window without such edges
 * belongs to the frame end that waits for it, or, when none waits, is discarded, for
 * example a window started by an SL edge that was not an Ack. A burst of up to two edges,
 * for example an isolated CDM return edge, is not a frame. The MA part of a burst without
 * a capture window is replaced by the next burst.
 *
 * The application registers this function for both interrupt sources after calling
 * \ref mtb_biss_c_monitor_init.
 *
 * \note This function is intended to be called only from interrupt context.
 * \note The application must not invoke this function directly. It must only
 *       be registered for the configured frame-end (CDM DMA) and SPI interrupt sources.
 * \note The RX FIFO holds whole capture windows only from the start of capture. If it
 *       overflows because the interrupt is blocked for longer than the FIFO depth in
 *       windows, the frames report \ref MTB_BISS_C_STATUS_CRC_ERROR until capture is
 *       restarted.
 */
void mtb_biss_c_input_isr_handler(void);

/**
 * Starts BiSS-C frame capture once the SPI bus is idle.
 *
 * The function waits for an idle SPI bus and then, in one critical section with
 * the last idle check, clears the RX FIFO. One microsecond later it checks that
 * the bus is still idle and the RX FIFO still empty; otherwise a frame started
 * around the clear, and the wait and the clear are repeated. It then resets the
 * MA rising-edge count \c ma_count_cnt, clears the terminal-count interrupt of
 * \c ma_end_cnt, marks \c cdm_sample as consumed, clears the RX trigger interrupt of the
 * SPI and the interrupt of the CDM DMA channel, enables the one-shot CDM DMA channel
 * again, clears the pending NVIC state, and enables the configured NVIC
 * interrupt, so the first capture starts on a frame boundary. It writes no interrupt
 * mask and no RX FIFO trigger level. Stored frames
 * are not cleared.
 *
 * \pre mtb_biss_c_monitor_init() completed successfully and the application
 *      registered mtb_biss_c_input_isr_handler() for both interrupt sources with
 *      Cy_SysInt_Init().
 *
 * \return \c CY_RSLT_SUCCESS when capture is started,
 *         \ref MTB_BISS_C_RSLT_BAD_PARAM when the last
 *         mtb_biss_c_monitor_init() call did not succeed, or
 *         \ref MTB_BISS_C_RSLT_TIMEOUT when the bus stayed busy for
 *         \ref MTB_BISS_C_START_TIMEOUT_US. On an error result the interrupt
 *         is not enabled.
 *
 * \note Blocks for up to \ref MTB_BISS_C_START_TIMEOUT_US microseconds plus one
 *       microsecond for the final check.
 * \note Call only from foreground context. This API is not reentrant.
 */
cy_rslt_t mtb_biss_c_monitor_start(void);

/**
 * Stops BiSS-C frame capture by disabling the configured NVIC interrupt.
 *
 * Stored frames remain available to the read APIs after capture stops.
 *
 * \note Call only from foreground context. This API is not reentrant.
 */
void mtb_biss_c_monitor_stop(void);

/**
 * Returns the oldest unread frame and advances the read position.
 *
 * The CRC is checked, and the MA frequency is calculated and compared with the
 * expected frequency \c freq_period plus or minus \c ma_tol_ticks. Frame-level
 * statuses are stored in mtb_biss_c_frame_info_t::status.
 *
 * \param frame_info Output structure that receives the frame information.
 *                   It must not be \c NULL.
 *
 * \return \c CY_RSLT_SUCCESS, \ref MTB_BISS_C_RSLT_BUFFER_EMPTY when no
 *         frame is available, \ref MTB_BISS_C_RSLT_BAD_PARAM when
 *         \p frame_info is \c NULL, or cumulative capture and decode statuses.
 *         The output structure is valid when frame-level statuses are
 *         included in the result and is not modified for a buffer-empty
 *         result.
 */
cy_rslt_t mtb_biss_c_monitor_get_frame(mtb_biss_c_frame_info_t* frame_info);

/**
 * Returns the most recent frames without advancing the read position.
 *
 * The frames are returned in reverse chronological order, starting with the
 * newest one.
 *
 * \param frames_info Output array that receives the frame information. It
 *                    must not be \c NULL.
 * \param num         Requested most-recent frame count. It is updated with
 *                    the number of frames actually returned, which never
 *                    exceeds the unread frame count.
 *
 * \return \c CY_RSLT_SUCCESS, \ref MTB_BISS_C_RSLT_BUFFER_EMPTY when no
 *         frame is available, \ref MTB_BISS_C_RSLT_BAD_PARAM when
 *         \p frames_info or \p num is \c NULL, or cumulative capture and
 *         decode statuses.
 *
 * \note This API provides a best-effort snapshot while the ISR remains active.
 * \note The function copies the slots into a stack buffer of
 *       \ref MTB_BISS_C_RING_SLOT_COUNT x \ref MTB_BISS_C_RING_SLOT_BYTES bytes
 *       (512 bytes by default, 4080 bytes with 255 slots). Size the caller
 *       stack accordingly.
 */
cy_rslt_t mtb_biss_c_monitor_get_recent_frames(
    mtb_biss_c_frame_info_t* frames_info,
    uint16_t* num);

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* MTB_BISS_C_H */
