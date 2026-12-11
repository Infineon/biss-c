# Quick Start Guide — BiSS-C Monitor CE

Step-by-step guide for turning the stock ModusToolbox **Hello World** example into a BiSS-C
monitor Code Example on **KIT_XMC52_EVK**.

The monitor only *observes* the BiSS-C lines driven by an external master and slave: the SLO
data line and the MA clock line. For every frame it captures the data channel, the CDS and CDM
bits, and measures the MA frequency. The middleware never configures hardware — all peripheral
setup is an application-level responsibility, split into two parts:

| № | Part | Owner | Where it is described |
|---|---|---|---|
| 1 | Static hardware topology: blocks, pins, routing, modes | Device Configurator | section 4 |
| 2 | Frame-geometry values: FIFO width, timer periods | application code at run time | section 5 |

---

## 1. Prerequisites

| № | Item | Version / model |
|---|---|---|
| 1 | ModusToolbox | 3.9 |
| 2 | Board | KIT_XMC52_EVK (`XMC5200-F100K1088AA`, die TVIIBE1M) |
| 3 | Toolchain | GCC_ARM 11.3.1 or newer (verified with 14.2.1) |
| 4 | PDL | `mtb-pdl-cat1` 3.24.0 or newer |
| 5 | Signal source | BiSS-C master and slave (encoder), or a frame generator that drives MA and SLO |
| 6 | Serial terminal | any terminal at 115200 8N1, or Python + `pyserial` |

---

## 2. Base project

1. **Project Creator** → BSP **KIT_XMC52_EVK**.
2. Select the **Hello World** example (`mtb-example-ce240757-hello-world`).
3. Verify that the unmodified application builds and programs successfully.

The base example already provides UART retarget-io and `cybsp_init()`, which everything else
relies on.

---

## 3. Add the middleware to the project

Create the following structure:

```
Hello_World/
  biss-c/
    include/  mtb_biss_c.h, mtb_biss_c_buf.h, mtb_biss_c_parser.h
    source/   mtb_biss_c.c, mtb_biss_c_buf.c, mtb_biss_c_parser.c
```

The `Makefile` needs no change: ModusToolbox auto-discovery compiles every source file and
adds every include folder below the application folder.

---

## 4. Static hardware setup — Device Configurator

Open `bsps/TARGET_APP_KIT_XMC52_EVK/config/design.modus` with the **Device Configurator**
(**Tools → Device Configurator** in the Quick Panel) and enter the values listed below.
Every table row is a field of the corresponding personality; the name in parentheses is the
parameter ID stored in `design.modus`, so the tables can also be used to review the XML
directly.

Values printed **bold** are placeholders — the application overwrites them at run time with
the frame-specific values computed in [section 5](#5-frame-specific-setup--application-code).

### 4.1 Concept

```mermaid
flowchart LR
    SLO["SLO (P13.1)"] --> SIO["Smart I/O PRT13"]
    SIO -->|LUT0, SLO level| DLY["TCPWM Delay<br/>cnt43, one-shot"]
    SIO -->|LUT4, SLO falling edge| ACK["TCPWM SL_ACK<br/>cnt45, capture"]
    ACK -->|CC0 match: Ack| DLY
    SIO -->|LUT1| MOSI["SCB3 SPI MOSI"]
    DLY -->|CC0 match| PWM["TCPWM PWM<br/>cnt46, continuous"]
    DLY -->|CC0 match| CS["TCPWM CS<br/>cnt47, one-shot"]
    PWM -->|line| SIO
    CS -->|line| SIO
    SIO -->|LUT5 to LUT2| SCLK["SCB3 SPI SCLK"]
    SIO -->|LUT6 to LUT3| SSEL["SCB3 SPI SS0"]
    CS -->|CC0 match| PWMK["kill PWM"]
    CS -->|CC0 match: window end| ACK
    MOSI --> FIFO["RX FIFO"]
    MA["MA (P14.1)"] --> EDGE["TCPWM MA_EDGE<br/>cnt49, capture"]
    EDGE -->|every MA edge| CNT["TCPWM MA_COUNT<br/>group2 cnt3, edge counter"]
    EDGE -->|every MA edge| END["TCPWM MA_END<br/>group2 cnt1, one-shot"]
    CNT -->|2nd MA edge| EDGE
    END -->|TC trigger| DMA["DW0 ch8<br/>CDM DMA"]
    DMA -->|frame-end interrupt| ISR["mtb_biss_c_input_isr_handler()"]
    FIFO -->|window-end interrupt| ISR
```

Flow, **data path**: the end of every capture window starts `SL_ACK`, which captures the next
SLO falling edge, the Ack of the next frame. The capture reloads `Delay` and stops `SL_ACK`,
so later falling edges of that frame are ignored. `Delay` counts only while SLO is high: it
waits through the Ack and, one bit after the start bit, starts the `PWM` clock generator (a
local replica of MA) and the `CS` window timer. `PWM` clocks the SPI slave, `CS` drives the
slave select, kills `PWM` after the configured number of clocks, and starts `SL_ACK` again.
The SLO edge that ends the slave timeout is rising and is not captured, so the capture does
not depend on the slave timeout. The SPI block accumulates the frame in its RX FIFO; its RX
trigger is the **window-end interrupt**.

Flow, **MA path**: every MA rising edge is captured by `MA_EDGE`, a free-running 16-bit time
base. Its capture event is repeated on `tr_out0` and drives the other two counters:
`MA_COUNT` counts the edges of the burst and triggers capture 1 of `MA_EDGE` on the second
edge, `MA_END` is reloaded by every edge and expires 1.25 µs after the last one. Its terminal
count triggers the **CDM DMA**, which copies the MA and SLO pin levels at that moment; its
completion raises the **frame-end interrupt**. The frame-end interrupt reads this CDM sample and the MA
measurement; the **window-end interrupt** of the SPI reads the capture window from the RX FIFO,
and the second of the two stores one frame.

### 4.2 Peripheral clocks — **Peripheral-Clocks** tab

![Clocks tab of the Device Configurator](images/clocks.png)

![16-bit dividers of the Device Configurator](images/clock_div16.png)

Add four 8-bit dividers and one 16-bit divider and assign them in the **Clock** field of each
peripheral.

| № | Divider (`Block location`) | Field | Value | Consumer |
|---|---|---|---|---|
| 1 | `peri[0].div_8[0]` | Divider (`intDivider`) | 1 | `sSPI` (SCB3) |
| 2 | `peri[0].div_8[2]` | Divider (`intDivider`) | 1 | `CS` (TCPWM0 cnt47) |
| 3 | `peri[0].div_8[3]` | Divider (`intDivider`) | 1 | `PWM` (TCPWM0 cnt46) |
| 4 | `peri[0].div_8[4]` | Divider (`intDivider`) | 1 | `Delay` (TCPWM0 cnt43), `SL_ACK` (TCPWM0 cnt45) |
| 5 | `peri[0].div_16[1]` | Divider (`intDivider`) | 1 | `MA_EDGE` (group0 cnt49), `MA_END` (group2 cnt1), `MA_COUNT` (group2 cnt3) |

All dividers are 1, so the peripherals run directly at `CLK_PERI`. Leave **Start on Reset**
(`startOnReset`) enabled and **Fractional Divider** (`fracDivider`) at 0.

> The MA counters **must** run at `CLK_PERI` with divider 1: the middleware converts the
> measured ticks to Hz with `Cy_SysClk_ClkPeriGetFrequency()`. Do not reuse
> `peri[0].div_16[0]`: in the Hello World example it clocks `TCPWM_TIMER` (cnt0) with
> divider 8000, and both would break.

`CLK_PERI` is 80 MHz with the stock BSP clock tree (`pll[0]` 160 MHz → `hfclk[0]` →
`periclk` divider 2 in the **System Clocks** tab). The application reads it with
`Cy_SysClk_ClkPeriGetFrequency()`, so the timer values of section 5.4 follow it.

### 4.3 Pins — **Pins** tab

![Pins tab of the Device Configurator](images/pins.png)

| № | Pin | Alias | `DriveModes` | `vtrip` | Role |
|---|---|---|---|---|---|
| 1 | `P13.0` | — | `CY_GPIO_DM_HIGHZ` | `CY_GPIO_VTRIP_CMOS` | Smart I/O io0 line |
| 2 | `P13.1` | — | `CY_GPIO_DM_HIGHZ` | `CY_GPIO_VTRIP_CMOS` | **SLO input** from the slave |
| 3 | `P13.2` | `CYBSP_A5` | `CY_GPIO_DM_ANALOG` | `CY_GPIO_VTRIP_CMOS` | Smart I/O io2 line |
| 4 | `P13.3` | `CYBSP_D6` | `CY_GPIO_DM_ANALOG` | `CY_GPIO_VTRIP_CMOS` | Smart I/O io3 line |
| 5 | `P13.4` | — | `CY_GPIO_DM_ANALOG` | `CY_GPIO_VTRIP_CMOS` | Smart I/O io4 line |
| 6 | `P13.5` | `CYBSP_D7` | `CY_GPIO_DM_ANALOG` | `CY_GPIO_VTRIP_CMOS` | Smart I/O io5 line |
| 7 | `P13.6` | — | `CY_GPIO_DM_ANALOG` | `CY_GPIO_VTRIP_CMOS` | Smart I/O io6 line |
| 8 | `P13.7` | — | `CY_GPIO_DM_ANALOG` | `CY_GPIO_VTRIP_CMOS` | Smart I/O io7 line |
| 9 | `P14.1` | `MA_IN` | `CY_GPIO_DM_HIGHZ` | `CY_GPIO_VTRIP_TTL` | **MA input** from the master |

Smart I/O PRT13 requires all eight `P13` pins to be enabled.

For every pin above keep `initialState` 1 and the remaining personality defaults:
**Drive Strength** (`driveStrength`) `CY_GPIO_DRIVE_1_2`, **Slew Rate** (`slewRate`)
`CY_GPIO_SLEW_FAST`, **Interrupt Trigger Type** (`isrTrigger`) `CY_GPIO_INTR_DISABLE`,
**Pull-up Resistor** (`pullUpRes`) `CY_GPIO_PULLUP_RES_DISABLE`. The TTL threshold of `P14.1`
accepts both 3.3 V and 5 V MA levels.

Pin 13.1:
![Pin 13.1 tab of the Device Configurator](images/p13.1.png)

Pin 14.1:
![Pin 14.1 tab of the Device Configurator](images/p14.1.png)

> Connect SLO to `P13.1` and MA to `P14.1`. Tie the master/encoder ground to the board GND.
> `P14.1` reaches `TCPWM0` one-to-one trigger inputs 145 (counter 48) and 147 (counter 49).
> `MA_EDGE` uses counter 49 through input 147.

### 4.4 Smart I/O — `ioss[0].port[13].smartio[0]`, alias `smart_io`

Enable **Smart I/O PRT13** and start the "Launch Smart I/O Configurator:

![Smart I/O 13](images/smartIO.png)


In Smart I/O Configurator line direction fields:

![Smart I/O matrix](images/smartIO_matrix.png)

| № | Field (`Param id`) | Value | Meaning |
|---|---|---|---|
| 1 | `chipMode0` … `chipMode4` | `CY_SMARTIO_OUTPUT` | chip-side signals driven by the LUTs |
| 2 | `chipMode5`, `chipMode7` | `CY_SMARTIO_ASYNC_INPUT` | TCPWM `line` outputs entering the fabric |
| 3 | `chipMode6` | `CY_SMARTIO_NONE` | unused |
| 4 | `ioMode1` | `CY_SMARTIO_ASYNC_INPUT` | P13.1 SLO pin entering the fabric |
| 5 | `ioMode0`, `ioMode2` … `ioMode7` | `CY_SMARTIO_NONE` | unused |

LUT fields. All enabled LUTs use **Opcode** (`lutXOpcode`) `CY_SMARTIO_LUTOPC_COMB` and
**LUT Map** (`lutXMap`) `128` with all three inputs tied to the same source, which turns the
LUT into a plain buffer:

| № | LUT | `lutEnX` | `lutXTr0/1/2` | Routed to | Purpose |
|---|---|---|---|---|---|
| 1 | LUT0 | `true` | `CY_SMARTIO_LUTTR_IO1` | `chip_in[0]` | SLO level, count input of `Delay` |
| 2 | LUT1 | `true` | `CY_SMARTIO_LUTTR_IO1` | `chip_inout[1]` | SLO data into the SPI slave |
| 3 | LUT2 | `true` | `CY_SMARTIO_LUTTR_LUT5_OUT` | `chip_inout[2]` | SPI clock |
| 4 | LUT3 | `true` | `CY_SMARTIO_LUTTR_LUT6_OUT` | `chip_inout[3]` | SPI slave select |
| 5 | LUT4 | `true` | `CY_SMARTIO_LUTTR_LUT1_OUT` | `chip_in[4]` | SLO, capture input of `SL_ACK` (Ack falling edge) |
| 6 | LUT5 | `true` | `CY_SMARTIO_LUTTR_CHIP5` | LUT2 | `PWM.line` into the fabric |
| 7 | LUT6 | `true` | `CY_SMARTIO_LUTTR_CHIP7` | LUT3 | `CS.line` into the fabric |
| 8 | LUT7 | `false` | `CY_SMARTIO_LUTTR_INVALID` | — | unused |

> An SPI slave receives data on **MOSI**, which is why SLO is routed into `spi_mosi` rather
> than `spi_miso`.

### 4.5 TCPWM Overview

![TCPWM overview, part 1](images/tcpwm_1.png)

![TCPWM overview, part 2](images/tcpwm_2.png)

| № | Block | Alias | Personality | Role |
|---|---|---|---|---|
| 1 | `tcpwm[0].group[0].cnt[49]` | `MA_EDGE` | Timer-Counter | MA edge time base (`ma_edge_cnt`) |
| 2 | `tcpwm[0].group[0].cnt[43]` | `Delay` | Timer-Counter | start delay of the capture window |
| 3 | `tcpwm[0].group[0].cnt[45]` | `SL_ACK` | Timer-Counter | Ack detection after the capture window |
| 4 | `tcpwm[0].group[0].cnt[46]` | `PWM` | PWM | local replica of the MA clock |
| 5 | `tcpwm[0].group[0].cnt[47]` | `CS` | PWM | SPI slave select window |
| 6 | `tcpwm[0].group[2].cnt[1]` (cnt 513) | `MA_END` | Timer-Counter | end of the MA burst, trigger of the CDM DMA (`ma_end_cnt`) |
| 7 | `tcpwm[0].group[2].cnt[3]` (cnt 515) | `MA_COUNT` | Timer-Counter | MA rising-edge counter (`ma_count_cnt`) |

All seven counters belong to `TCPWM0`; the middleware requires the three MA counters it uses to
be different counters of one instance. `TCPWM_TIMER` (cnt0) of the Hello World example stays
unchanged and is not used by the monitor.

### 4.6 TCPWM `Delay` — `tcpwm[0].group[0].cnt[43]`, personality **Timer-Counter**

![Delay timer](images/delay_timer.png)

| № | Field (`Param id`) | Value |
|---|---|---|
| 1 | Run Mode (`RunMode`) | `CY_TCPWM_COUNTER_ONESHOT` |
| 2 | Count Direction (`CountDirection`) | `CY_TCPWM_COUNTER_COUNT_UP` |
| 3 | Compare or Capture (`CompareOrCapture`) | `CY_TCPWM_COUNTER_MODE_COMPARE` |
| 4 | Clock Prescaler (`ClockPrescaler`) | `CY_TCPWM_COUNTER_PRESCALER_DIVBY_1` |
| 5 | Period (`Period`) | **9** — `Compare0` + 1 |
| 6 | Compare 0 (`Compare0`) | **8** |
| 7 | Count Input (`CountInput`) | `CY_TCPWM_INPUT_LEVEL` — SLO from Smart I/O LUT0: counts only while SLO is high |
| 8 | Reload Input (`ReloadInput`) | `CY_TCPWM_INPUT_RISINGEDGE` — from `SL_ACK` CC0 (Ack captured) |
| 9 | Start / Stop / Capture 1 Input | `CY_TCPWM_INPUT_DISABLED` |
| 10 | Trigger 0 Event (`trigger0Event`) | `CY_TCPWM_CNT_TRIGGER_ON_CC0_MATCH` |
| 11 | Trigger 1 Event (`trigger1Event`) | `CY_TCPWM_CNT_TRIGGER_ON_DISABLED` |
| 12 | Interrupts (`InterruptCC0` / `InterruptCC1` / `InterruptTC`) | `false` |

`SL_ACK` reloads `Delay` at the Ack. `Delay` does not count during the Ack, because SLO is
low, and starts counting at the start bit. `Compare0` defines the gap between the start bit
and the first SPI clock, so that the capture window begins at the CDS bit. With `Period` =
`Compare0` + 1 the one-shot timer stops right after the compare match and ignores SLO until
the next reload.

The SLO level for the CDM check is not read from `Delay`: the CDM DMA of section 5.4 copies
the GPIO input of P13_1 at the end of the MA burst. A high SLO means that the slave timeout
is over and the CDM sample is not valid (`MTB_BISS_C_STATUS_CDM_INVALID`).

### 4.7 TCPWM `SL_ACK` — `tcpwm[0].group[0].cnt[45]`, personality **Timer-Counter**

![SL_ACK timer](images/sl_ack_timer.png)

| № | Field (`Param id`) | Value |
|---|---|---|
| 1 | Run Mode (`RunMode`) | `CY_TCPWM_COUNTER_CONTINUOUS` |
| 2 | Count Direction (`CountDirection`) | `CY_TCPWM_COUNTER_COUNT_UP` |
| 3 | Compare or Capture (`CompareOrCapture`) | `CY_TCPWM_COUNTER_MODE_CAPTURE` |
| 4 | Clock Prescaler (`ClockPrescaler`) | `CY_TCPWM_COUNTER_PRESCALER_DIVBY_1` |
| 5 | Period (`Period`) | 65535 |
| 6 | Capture 0 Input (`Capture0Input`) | `CY_TCPWM_INPUT_FALLINGEDGE` — SLO from Smart I/O LUT4 |
| 7 | Start Input (`StartInput`) | `CY_TCPWM_INPUT_RISINGEDGE` — from `CS` CC0 (end of the capture window) |
| 8 | Stop Input (`StopInput`) | `CY_TCPWM_INPUT_RISINGEDGE` — from its own `tr_out0` |
| 9 | Reload / Count / Capture 1 Input | `CY_TCPWM_INPUT_DISABLED` |
| 10 | Trigger 0 Event (`trigger0Event`) | `CY_TCPWM_CNT_TRIGGER_ON_CC0_MATCH` — the capture, reloads `Delay` |
| 11 | Trigger 1 Event (`trigger1Event`) | `CY_TCPWM_CNT_TRIGGER_ON_DISABLED` |
| 12 | Interrupts (`InterruptCC0` / `InterruptCC1` / `InterruptTC`) | `false` |

`SL_ACK` runs from the end of a capture window to the next SLO falling edge, the Ack of the
next frame. Its capture reloads `Delay` and stops `SL_ACK`, so the falling edges inside the
frame are ignored. The application starts it once at initialization, so the first Ack is
captured without a preceding window end. `SL_ACK` counts the peripheral clock and not SLO
edges: with an SLO count input, TCPWM would apply the start only on the next SLO edge, the Ack
itself, and miss it. Its count value is not used.

### 4.8 TCPWM `PWM` — `tcpwm[0].group[0].cnt[46]`, personality **PWM**

![PWM timer](images/pwm_timer.png)

| № | Field (`Param id`) | Value |
|---|---|---|
| 1 | PWM Mode (`PwmMode`) | `CY_TCPWM_PWM_MODE_PWM` |
| 2 | Run Mode (`RunMode`) | `CY_TCPWM_PWM_CONTINUOUS` |
| 3 | Alignment (`PwmAlignment`) | `CY_TCPWM_PWM_LEFT_ALIGN` |
| 4 | Clock Prescaler (`ClockPrescaler`) | `CY_TCPWM_PWM_PRESCALER_DIVBY_1` |
| 5 | Period 0 (`Period0`) | **15** — `MTB_BISS_C_USER_FREQ_PERIOD`, 80 MHz / 16 = 5 MHz |
| 6 | Compare 0 (`Compare0`) | **8** — about 50 % duty cycle |
| 7 | Reload Input (`ReloadInput`) | `CY_TCPWM_INPUT_RISINGEDGE` — from `Delay` CC0 |
| 8 | Kill 0 Input (`Kill0Input`) | `CY_TCPWM_INPUT_RISINGEDGE` — from `CS` CC0 |
| 9 | Stop on Kill (`pwmstoponkill`) | `true` |
| 10 | Disabled Output (`PwmDisabledOutput`) | `CY_TCPWM_PWM_OUTPUT_HIGHZ` |
| 11 | Invert PWM (`InvertPwm`) | `false` |
| 12 | Start / Count / Swap Input | `CY_TCPWM_INPUT_DISABLED` |
| 13 | Trigger 0/1 Event | `CY_TCPWM_CNT_TRIGGER_ON_DISABLED` |

This is a local replica of the master clock. Its period must match the real MA clock,
otherwise sampling drifts across the frame.

### 4.9 TCPWM `CS` — `tcpwm[0].group[0].cnt[47]`, personality **PWM**

![CS timer](images/cs_timer.png)

| № | Field (`Param id`) | Value |
|---|---|---|
| 1 | PWM Mode (`PwmMode`) | `CY_TCPWM_PWM_MODE_PWM` |
| 2 | Run Mode (`RunMode`) | `CY_TCPWM_PWM_ONESHOT` |
| 3 | Clock Prescaler (`ClockPrescaler`) | `CY_TCPWM_PWM_PRESCALER_DIVBY_1` |
| 4 | Period 0 (`Period0`) | **1055** |
| 5 | Compare 0 (`Compare0`) | **1055** |
| 6 | Invert PWM (`InvertPwm`) | `true` — slave select is active low |
| 7 | Start Input (`StartInput`) | `CY_TCPWM_INPUT_RISINGEDGE` — from `Delay` CC0 |
| 8 | Kill 0/1, Reload, Count, Swap Input | `CY_TCPWM_INPUT_DISABLED` |
| 9 | Trigger 0 Event (`trigger0Event`) | `CY_TCPWM_CNT_TRIGGER_ON_CC0_MATCH` — kills the `PWM` and starts `SL_ACK` |
| 10 | Disabled Output (`PwmDisabledOutput`) | `CY_TCPWM_PWM_OUTPUT_HIGHZ` |

The period defines the length of the capture window in MA clocks. `Compare1` is not used and
stays at its default.

### 4.10 SCB3 as an SPI slave — `scb[3]`, alias `sSPI`, personality **SPI**

![sSPI](images/sSPI.png)

| № | Field (`Param id`) | Value |
|---|---|---|
| 1 | Mode (`ModeUser`) | `CY_SCB_SPI_SLAVE` |
| 2 | Sub Mode (`SubModeUser`) | `CY_SCB_SPI_MOTOROLA` |
| 3 | SCLK Mode (`SclkModeUser`) | `CY_SCB_SPI_CPHA0_CPOL1` |
| 4 | Bit Order (`BitsOrder`) | `MSB_FIRST` |
| 5 | Late MISO Sample (`EnableLateMisoSample`) | `true` |
| 6 | API Mode (`ApiMode`) | `LOW_LEVEL` |
| 7 | Data Rate, kbps (`DataRate`) | 5000 |
| 8 | Oversample (`OvsFactor`) | 16 |
| 9 | RX Data Width (`RxDataWidth`) | **22** |
| 10 | TX Data Width (`TxDataWidth`) | **22** |
| 11 | RX FIFO Level (`RxTriggerLevel`) | **2** |
| 12 | TX FIFO Level (`TxTriggerLevel`) | **2** |
| 13 | All `Intr*` sources, including RX FIFO Trigger (`IntrRxTrigger`) | `false`; `bissc_hardware_init()` enables the RX FIFO Trigger (section 5.4) |
| 14 | SS0 Polarity (`Ss0Polarity`) | `CY_SCB_SPI_ACTIVE_LOW` |
| 15 | Deassert Select Line (`DeassertSelectLine`) | `false` |

Critical points:

- `CPHA0_CPOL1` matches the BiSS-C clock edges.
- `EnableLateMisoSample` compensates for line delay.
- `MSB_FIRST` — BiSS-C transmits MSB first.
- The SPI interrupt is the **window-end interrupt**: the RX trigger at `rx_element_count`
  elements reads one capture window. `bissc_hardware_init()` sets the trigger level and enables
  the RX trigger as the only SPI RX interrupt source; `mtb_biss_c_monitor_init()` checks both.
  Route the SPI interrupt to the same CPU interrupt as `MA_END` (section 5.3).

### 4.11 TCPWM `MA_EDGE` — `tcpwm[0].group[0].cnt[49]`, personality **Timer-Counter**

![MA_EDGE timer](images/ma_edge_timer.png)

| № | Field (`Param id`) | Value |
|---|---|---|
| 1 | Run Mode (`RunMode`) | `CY_TCPWM_COUNTER_CONTINUOUS` |
| 2 | Count Direction (`CountDirection`) | `CY_TCPWM_COUNTER_COUNT_UP` |
| 3 | Compare or Capture (`CompareOrCapture`) | `CY_TCPWM_COUNTER_MODE_CAPTURE` |
| 4 | Clock Prescaler (`ClockPrescaler`) | `CY_TCPWM_COUNTER_PRESCALER_DIVBY_1` |
| 5 | Period (`Period`) | 65535 — 16-bit time base |
| 6 | Capture 0 Input (`Capture0Input`) | `CY_TCPWM_INPUT_RISINGEDGE` — from `P14.1` (MA) |
| 7 | Capture 1 Input (`Capture1Input`) | `CY_TCPWM_INPUT_RISINGEDGE` — from `MA_COUNT` `tr_out0` |
| 8 | Start / Reload / Stop / Count Input | `CY_TCPWM_INPUT_DISABLED` |
| 9 | Trigger 0 Event (`trigger0Event`) | `CY_TCPWM_CNT_TRIGGER_ON_CC0_MATCH` — repeats every MA edge |
| 10 | Trigger 1 Event (`trigger1Event`) | `CY_TCPWM_CNT_TRIGGER_ON_DISABLED` |
| 11 | Interrupts (`InterruptCC0` / `InterruptCC1` / `InterruptTC`) | `false` |

Capture 0 holds the time of the last MA edge and its buffer the time of the edge before it;
capture 1 holds the time of the second edge of the burst. The middleware measures from the
second to the last edge, so a CDM return edge merged into the start of the burst does not
distort the result.

### 4.12 TCPWM `MA_COUNT` — `tcpwm[0].group[2].cnt[3]`, personality **Timer-Counter**

![MA_COUNT timer](images/ma_count_timer.png)

| № | Field (`Param id`) | Value |
|---|---|---|
| 1 | Run Mode (`RunMode`) | `CY_TCPWM_COUNTER_CONTINUOUS` |
| 2 | Count Direction (`CountDirection`) | `CY_TCPWM_COUNTER_COUNT_UP` |
| 3 | Compare or Capture (`CompareOrCapture`) | `CY_TCPWM_COUNTER_MODE_COMPARE` |
| 4 | Clock Prescaler (`ClockPrescaler`) | `CY_TCPWM_COUNTER_PRESCALER_DIVBY_1` |
| 5 | Period (`Period`) | 4294967295 |
| 6 | Compare 0 (`Compare0`) | 1 — the event fires when the counter leaves 1, on the second MA edge |
| 7 | Count Input (`CountInput`) | `CY_TCPWM_INPUT_RISINGEDGE` — from `MA_EDGE` `tr_out0` |
| 8 | Start / Reload / Stop / Capture Input | `CY_TCPWM_INPUT_DISABLED` |
| 9 | Trigger 0 Event (`trigger0Event`) | `CY_TCPWM_CNT_TRIGGER_ON_CC0_MATCH` — to capture 1 of `MA_EDGE` |
| 10 | Trigger 1 Event (`trigger1Event`) | `CY_TCPWM_CNT_TRIGGER_ON_DISABLED` |
| 11 | Interrupts | `false` |

After the burst the counter value is the number of MA edges. The frame-end interrupt reads
it and resets it to 0 for the next frame.

### 4.13 TCPWM `MA_END` — `tcpwm[0].group[2].cnt[1]`, personality **Timer-Counter**

![MA_END timer](images/ma_end_timer.png)

| № | Field (`Param id`) | Value |
|---|---|---|
| 1 | Run Mode (`RunMode`) | `CY_TCPWM_COUNTER_ONESHOT` |
| 2 | Count Direction (`CountDirection`) | `CY_TCPWM_COUNTER_COUNT_UP` |
| 3 | Compare or Capture (`CompareOrCapture`) | `CY_TCPWM_COUNTER_MODE_COMPARE` |
| 4 | Clock Prescaler (`ClockPrescaler`) | `CY_TCPWM_COUNTER_PRESCALER_DIVBY_1` |
| 5 | Period (`Period`) | 99 — 1.25 µs at 80 MHz |
| 6 | Reload Input (`ReloadInput`) | `CY_TCPWM_INPUT_RISINGEDGE` — from `MA_EDGE` `tr_out0` |
| 7 | Start / Stop / Count / Capture Input | `CY_TCPWM_INPUT_DISABLED` |
| 8 | Trigger 0/1 Event | `CY_TCPWM_CNT_TRIGGER_ON_DISABLED`; `bissc_hardware_init()` sets trigger 0 to `CY_TCPWM_CNT_TRIGGER_ON_TC` for the CDM DMA (section 5.4) |
| 9 | Interrupt on Terminal Count (`InterruptTC`) | `true` — the terminal-count status that the handler clears; its interrupt is not routed to the CPU |
| 10 | Interrupts on CC0 / CC1 | `false` |

Every MA edge restarts the counter, so it expires only 1.25 µs after the last edge of the
burst. Its terminal count triggers the CDM DMA of section 5.4. The completion interrupt of
that DMA channel, `cpuss_interrupts_dw0_8_IRQn`, is the frame-end interrupt source of
`mtb_biss_c_input_isr_handler()`; it reaches the CPU through the NVIC multiplexer
`NvicMux5_IRQn`. `MA_END_IRQ` is not used.

### 4.14 Trigger routing

The Device Configurator creates the trigger multiplexer connections in
`cycfg_routing.c` from the inputs selected above. The only `Cy_TrigMux_Connect()` call in
the application is the CDM DMA trigger of section 5.4.

| № | Source | Destination | Purpose |
|---|---|---|---|
| 1 | `P14.1` | `MA_EDGE` capture 0 | MA edge time stamp |
| 2 | `MA_EDGE` `tr_out0` | `MA_COUNT` count, `MA_END` reload | every MA edge |
| 3 | `MA_COUNT` `tr_out0` | `MA_EDGE` capture 1 | second MA edge of the burst |
| 4 | Smart I/O `chip_in[0]` | `Delay` count | SLO level: `Delay` counts while SLO is high |
| 5 | Smart I/O `chip_in[4]` | `SL_ACK` capture 0 | SLO falling edge: Ack of the next frame |
| 6 | `SL_ACK` `tr_out0` | `Delay` reload, `SL_ACK` stop | Ack captured |
| 7 | `Delay` `tr_out0` | `PWM` reload, `CS` start | start of the capture window |
| 8 | `CS` `tr_out0` | `PWM` stop/kill, `SL_ACK` start | end of the capture window |
| 9 | `MA_END` `tr_out0` (`TRIG_IN_MUX_3_TCPWM_32_TR_OUT01`) | DW0 channel 8 (`TRIG_OUT_MUX_3_PDMA0_TR_IN8`) | CDM sample; connected by `bissc_cdm_dma_init()` |

---

## 5. Frame-specific setup — application code

The blocks configured above are generic. Everything that depends on the actual BiSS-C frame
length and clock frequency is computed at run time and written over the generated
configuration. This keeps `design.modus` unchanged when the encoder is replaced. The MA
counters do not depend on the frame and are used as configured.

Replace the whole content of the Hello World `main.c` with the code blocks of sections
5.0 … 5.4 and 8, in this order. Sections 5.5 and 5.6 explain the call order and are not
copied.

### 5.0 Includes and application state

```c
#include <stdbool.h>
#include <stdio.h>
#include "cybsp.h"
#include "mtb_hal.h"
#include "cy_retarget_io.h"
#include "mtb_biss_c.h"

static cy_stc_scb_spi_context_t bissc_spi_context;
static cy_stc_scb_uart_context_t UART_context;
static mtb_hal_uart_t UART_hal_obj;
```

### 5.1 Frame geometry

```c
#define BISS_USER_DEFINED_BITS          (56UL)                       /* payload bits */
#define BISS_CHANNEL_BITS               (BISS_USER_DEFINED_BITS + \
                                         MTB_BISS_C_FRAME_ERR_WARN_BITS + \
                                         MTB_BISS_C_CRC_BITS)        /* = 64 */
#define BISS_FRAME_BITS                 (BISS_CHANNEL_BITS + \
                                         MTB_BISS_C_FRAME_SERVICE_BITS) /* = 66 */
#define BISS_CLOCKS_PER_PERIOD          (MTB_BISS_C_USER_FREQ_PERIOD + 1UL)
#define BISS_SMARTIO_DELAY_NS           (100UL)
```

Contract:

$$\text{channel } C = \text{DATA} + \underbrace{2}_{nE,nW} + \text{CRC}, \qquad
W = \underbrace{1}_{CDS} + C + \underbrace{1}_{STOP}$$

Limits: `C` in `[9, 64]`, `crc_bits` in `[6, 16]`, capture window `W` up to 66 clocks.
The MA frequency must be in the range 1 MHz to 10 MHz, and the gap between the last MA clock
of a frame and the first MA clock of the next frame must be at least 12.5 µs.
`BISS_SMARTIO_DELAY_NS` is the Smart I/O plus trigger-path latency that the start delay has to
compensate.

### 5.2 RX FIFO geometry

The capture window is split into the smallest number of equally sized RX FIFO elements, as
described in *Capture geometry* of the middleware `README.md`. When the window does not split
evenly, the trailing padding bits are discarded by the middleware.

```c
/* 32 bits is the widest SCB RX FIFO element. */
#define BISS_RX_ELEMENT_COUNT           ((BISS_FRAME_BITS + 31UL) / 32UL)
#define BISS_RX_ELEMENT_BITS            ((BISS_FRAME_BITS + BISS_RX_ELEMENT_COUNT - 1UL) / \
                                         BISS_RX_ELEMENT_COUNT)
/* Capture window, including the padding bits after the frame */
#define BISS_CAPTURE_BITS               (BISS_RX_ELEMENT_BITS * BISS_RX_ELEMENT_COUNT)
```

| № | Window `W` | Elements | Width | Padding |
|---|---|---|---|---|
| 1 | 11 … 32 | 1 | `W` | 0 |
| 2 | 33 … 64 | 2 | `ceil(W / 2)` | 0…1 |
| 3 | 65 … 66 | 3 | 22 | 0…1 |

For this example: **66 = 3 x 22**, so `RxDataWidth = 22` and `RxTriggerLevel = 2`.

### 5.3 Middleware configuration

```c
static mtb_biss_c_buf_slot_t bissc_frame_buffer[MTB_BISS_C_RING_SLOT_COUNT];

/* SLO enters on P13_1 through Smart I/O and has no pin alias. */
#define BISS_SL_PORT    (GPIO_PRT13)
#define BISS_SL_PIN     (1U)

/* DMA destination of the CDM sample, written at every terminal count of MA_END. */
static volatile mtb_biss_c_cdm_sample_t bissc_cdm_sample;

/* The frame-end interrupt: the completion of the CDM DMA (DW0 channel 8). */
static const cy_stc_sysint_t bissc_frame_interrupt =
{
    .intrSrc      = ((uint32_t)NvicMux5_IRQn << CY_SYSINT_INTRSRC_MUXIRQ_SHIFT) |
                    (uint32_t)cpuss_interrupts_dw0_8_IRQn,
    .intrPriority = 2UL
};

/* The window-end interrupt of the SPI shares the CPU interrupt of the frame end. */
static const cy_stc_sysint_t bissc_window_interrupt =
{
    .intrSrc      = ((uint32_t)NvicMux5_IRQn << CY_SYSINT_INTRSRC_MUXIRQ_SHIFT) |
                    (uint32_t)sSPI_IRQ,
    .intrPriority = 2UL
};

static const mtb_biss_c_config_t bissc_config =
{
    .buffer           = bissc_frame_buffer,
    .spi_base         = sSPI_HW,
    .rx_element_bits  = (uint8_t)BISS_RX_ELEMENT_BITS,
    .rx_element_count = (uint8_t)BISS_RX_ELEMENT_COUNT,
    .nvic_number      = NvicMux5_IRQn,
    .freq_period      = MTB_BISS_C_USER_FREQ_PERIOD,
    .channel_bits     = BISS_CHANNEL_BITS,
    .crc_bits         = MTB_BISS_C_CRC_BITS,
    .crc_poly         = 0UL,  /* 0 selects MTB_BISS_C_CRC_POLY */
    .tcpwm_base       = TCPWM0,
    .ma_edge_cnt      = MA_EDGE_NUM,
    .ma_count_cnt     = MA_COUNT_NUM,
    .ma_end_cnt       = MA_END_NUM,
    .cdm_sample       = &bissc_cdm_sample,
    .cdm_dma_base     = DW0,
    .cdm_dma_channel  = 8UL,                 /* channel of bissc_cdm_dma_init() */
    .ma_pin           = (uint8_t)MA_IN_PIN,  /* P14_1 */
    .sl_pin           = BISS_SL_PIN,         /* P13_1 */
    .ma_tol_ticks     = 0U    /* 0 selects +/-0.5 MA pulse */
};
```

| № | Field | Meaning |
|---|---|---|
| 1 | `rx_element_bits`, `rx_element_count` | RX FIFO geometry of section 5.2; must match `RxDataWidth` and `RxTriggerLevel` + 1 of the SPI. `mtb_biss_c_monitor_init()` returns `MTB_BISS_C_RSLT_BAD_PARAM` when the trigger level differs or the RX trigger and the CDM DMA completion interrupts are not enabled (section 5.4) |
| 2 | `nvic_number` | CPU interrupt shared by the frame-end interrupt of the CDM DMA and the window-end interrupt of the SPI; the middleware enables and disables it. The interrupt sources and priority stay in the application (`bissc_frame_interrupt`, `bissc_window_interrupt`, `Cy_SysInt_Init()`) |
| 3 | `freq_period` | expected MA period in `CLK_PERI` ticks minus one; also the reference of the MA frequency check |
| 4 | `crc_poly` | CRC polynomial mask; 0 selects `MTB_BISS_C_CRC_POLY` |
| 5 | `tcpwm_base` | the TCPWM instance of the three MA counters |
| 6 | `ma_edge_cnt`, `ma_count_cnt`, `ma_end_cnt` | the MA counters of sections 4.11 … 4.13 |
| 7 | `cdm_sample`, `cdm_dma_base`, `cdm_dma_channel`, `ma_pin`, `sl_pin` | destination and channel of the CDM DMA of section 5.4, and the pin numbers of MA and SLO within their ports |
| 8 | `ma_tol_ticks` | MA frequency tolerance in ticks over the measured periods |

### 5.4 Applying the settings to the hardware

`bissc_hardware_init()` writes the frame-dependent values into **copies** of the
configurator-generated structures and then initializes the peripherals from the copies, so
the placeholder values from [section 4](#4-static-hardware-setup--device-configurator) are
never used and the generated constants stay untouched. All arithmetic is integer and derived
from $P + 1$, so no rounding is introduced between the period and the timer registers.
`CLK_PERI` is read at run time, so the values follow the **System Clocks** tab.

```c
static void bissc_counter_init(TCPWM_Type* base, uint32_t num,
                               const cy_stc_tcpwm_counter_config_t* config)
{
    if (CY_TCPWM_SUCCESS != Cy_TCPWM_Counter_Init(base, num, config))
    {
        CY_ASSERT(0);
    }
    Cy_TCPWM_Counter_Enable(base, num);
}

static void bissc_pwm_init(TCPWM_Type* base, uint32_t num,
                           const cy_stc_tcpwm_pwm_config_t* config)
{
    if (CY_TCPWM_SUCCESS != Cy_TCPWM_PWM_Init(base, num, config))
    {
        CY_ASSERT(0);
    }
    Cy_TCPWM_PWM_Enable(base, num);
}

/* DW0 channel 8 copies the GPIO inputs of the MA port, then of the SLO port, into
 * bissc_cdm_sample at every terminal count of MA_END, 1.25 us after the last MA edge. */
static cy_stc_dma_descriptor_t bissc_cdm_descriptor;

static void bissc_cdm_dma_init(void)
{
    const cy_stc_dma_descriptor_config_t descriptor_config =
    {
        .retrigger       = CY_DMA_RETRIG_IM,
        .interruptType   = CY_DMA_DESCR,
        .triggerOutType  = CY_DMA_DESCR,
        .channelState    = CY_DMA_CHANNEL_DISABLED, /* one sample per frame end */
        .triggerInType   = CY_DMA_DESCR,
        .dataSize        = CY_DMA_WORD,
        .srcTransferSize = CY_DMA_TRANSFER_SIZE_WORD,
        .dstTransferSize = CY_DMA_TRANSFER_SIZE_WORD,
        .descriptorType  = CY_DMA_1D_TRANSFER,
        .srcAddress      = (void*)&MA_IN_PORT->IN,
        .dstAddress      = (void*)&bissc_cdm_sample.ma_port,
        .srcXincrement   = (int32_t)(((int32_t)(uint32_t)&BISS_SL_PORT->IN -
                                      (int32_t)(uint32_t)&MA_IN_PORT->IN) / 4),
        .dstXincrement   = 1,
        .xCount          = 2UL,
        .srcYincrement   = 0,
        .dstYincrement   = 0,
        .yCount          = 1UL,
        .nextDescriptor  = &bissc_cdm_descriptor  /* the descriptor repeats */
    };
    const cy_stc_dma_channel_config_t channel_config =
    {
        .descriptor  = &bissc_cdm_descriptor,
        .preemptable = false,
        .priority    = 0UL,
        .enable      = false,
        .bufferable  = false
    };

    if ((CY_DMA_SUCCESS != Cy_DMA_Descriptor_Init(&bissc_cdm_descriptor, &descriptor_config)) ||
        (CY_DMA_SUCCESS != Cy_DMA_Channel_Init(DW0, 8UL, &channel_config)) ||
        /* tcpwm[0].tr_out0[513] is the output trigger 0 of MA_END. */
        (CY_TRIGMUX_SUCCESS != Cy_TrigMux_Connect(TRIG_IN_MUX_3_TCPWM_32_TR_OUT01,
                                                  TRIG_OUT_MUX_3_PDMA0_TR_IN8, false,
                                                  TRIGGER_TYPE_EDGE)))
    {
        CY_ASSERT(0);
    }
    /* The completion interrupt is the frame-end interrupt; monitor_init() checks it. */
    Cy_DMA_Channel_SetInterruptMask(DW0, 8UL, CY_DMA_INTR_MASK);
    Cy_DMA_Channel_Enable(DW0, 8UL);
    Cy_DMA_Enable(DW0);
}

static void bissc_hardware_init(void)
{
    uint32_t clk_peri_mhz = Cy_SysClk_ClkPeriGetFrequency() / 1000000UL;
    cy_stc_scb_spi_config_t spi_config = sSPI_config;
    cy_stc_tcpwm_pwm_config_t pwm_config = PWM_config;
    cy_stc_tcpwm_pwm_config_t cs_config = CS_config;
    cy_stc_tcpwm_counter_config_t delay_config = Delay_config;
    cy_stc_tcpwm_counter_config_t ma_end_config = MA_END_config;

    /* One SPI bit is one PWM period: the local replica of the MA clock. */
    pwm_config.period0 = MTB_BISS_C_USER_FREQ_PERIOD;
    pwm_config.compare0 = (MTB_BISS_C_USER_FREQ_PERIOD / 2UL) + 1UL;
    /* CS stays active for the whole capture window, padding included. */
    cs_config.period0 = (BISS_CLOCKS_PER_PERIOD * BISS_CAPTURE_BITS) - 1UL;
    cs_config.compare0 = cs_config.period0;
    /* The first SPI clock follows the start bit by one period minus the Smart I/O latency. */
    delay_config.compare0 = BISS_CLOCKS_PER_PERIOD -
                            ((BISS_SMARTIO_DELAY_NS * clk_peri_mhz) / 1000UL);
    /* The one-shot Delay stops right after the compare match until SL_ACK reloads it. */
    delay_config.period = delay_config.compare0 + 1UL;
    spi_config.rxDataWidth = BISS_RX_ELEMENT_BITS;
    spi_config.txDataWidth = BISS_RX_ELEMENT_BITS;
    spi_config.rxFifoTriggerLevel = BISS_RX_ELEMENT_COUNT - 1UL;
    spi_config.txFifoTriggerLevel = BISS_RX_ELEMENT_COUNT - 1UL;
    /* The RX trigger is the window-end interrupt and the only SPI RX source. */
    spi_config.rxFifoIntEnableMask = CY_SCB_RX_INTR_LEVEL;

    if (CY_SMARTIO_SUCCESS != Cy_SmartIO_Init(smart_io_HW, &smart_io_config))
    {
        CY_ASSERT(0);
    }
    Cy_SmartIO_Enable(smart_io_HW);

    /* Data path: the end of the capture window starts SL_ACK, which captures the next SLO
     * falling edge (Ack); that capture reloads Delay and stops SL_ACK. Delay counts while SLO
     * is high, so the start bit starts PWM (SPI clock) and CS. The SLO edge that ends the
     * slave timeout is rising and is not captured. */
    bissc_pwm_init(PWM_HW, PWM_NUM, &pwm_config);
    Cy_TCPWM_TriggerStart_Single(PWM_HW, PWM_NUM);
    bissc_pwm_init(CS_HW, CS_NUM, &cs_config);
    Cy_TCPWM_TriggerStart_Single(CS_HW, CS_NUM);
    bissc_counter_init(Delay_HW, Delay_NUM, &delay_config);
    /* Started here, SL_ACK captures the first Ack without a window end. */
    bissc_counter_init(SL_ACK_HW, SL_ACK_NUM, &SL_ACK_config);
    Cy_TCPWM_TriggerStart_Single(SL_ACK_HW, SL_ACK_NUM);

    /* MA path: MA_EDGE and MA_COUNT run freely, every MA edge reloads MA_END. The terminal
     * count of MA_END also triggers the CDM DMA. */
    bissc_cdm_dma_init();
    ma_end_config.trigger0Event = CY_TCPWM_CNT_TRIGGER_ON_TC;
    bissc_counter_init(MA_EDGE_HW, MA_EDGE_NUM, &MA_EDGE_config);
    bissc_counter_init(MA_COUNT_HW, MA_COUNT_NUM, &MA_COUNT_config);
    bissc_counter_init(MA_END_HW, MA_END_NUM, &ma_end_config);
    Cy_TCPWM_TriggerStart_Single(MA_COUNT_HW, MA_COUNT_NUM);
    Cy_TCPWM_TriggerStart_Single(MA_EDGE_HW, MA_EDGE_NUM);

    /* The trigger level and the RX interrupt mask are checked by mtb_biss_c_monitor_init(). */
    if (CY_SCB_SPI_SUCCESS != Cy_SCB_SPI_Init(sSPI_HW, &spi_config, &bissc_spi_context))
    {
        CY_ASSERT(0);
    }
    Cy_SCB_SPI_SetActiveSlaveSelect(sSPI_HW, CY_SCB_SPI_SLAVE_SELECT0);
    Cy_SCB_SPI_Enable(sSPI_HW);
}
```

| № | Configurator placeholder | Formula | Run-time value, `P` = 15, `W` = 66 |
|---|---|---|---|
| 1 | `Delay.Compare0` = 8 | $(P+1) - \dfrac{100\ \text{ns} \cdot f_{CLK\_PERI}}{1000}$ | 8 |
| 2 | `Delay.Period` = 9 | `Delay.Compare0` $+ 1$ | 9 |
| 3 | `CS.Period0` / `CS.Compare0` = 1055 | $(P+1) \cdot$ `BISS_CAPTURE_BITS` $- 1$ | 1055 |
| 4 | `PWM.Period0` = 15 | $P$ = `MTB_BISS_C_USER_FREQ_PERIOD` | 15 |
| 5 | `PWM.Compare0` = 8 | $P/2 + 1$ | 8 |
| 6 | `sSPI.RxDataWidth` / `TxDataWidth` = 22 | `BISS_RX_ELEMENT_BITS` | 22 |
| 7 | `sSPI.RxTriggerLevel` / `TxTriggerLevel` = 2 | `BISS_RX_ELEMENT_COUNT - 1` | 2 |

> The `CS` period is derived from `BISS_CAPTURE_BITS`, i.e. the **padded** window, not from
> `BISS_FRAME_BITS`. The middleware discards the trailing padding bits while normalizing the
> logical frame.

The capture does not depend on the slave timeout. `SL_ACK` waits from the end of every
capture window for the next SLO falling edge, the Ack of the next frame, and `Delay` starts
the window one bit after the start bit. The SLO edge that ends the slave timeout is rising
and is not captured. The falling edge into the slave timeout comes before the end of the
window, which includes the stop bit, so it is not captured either. The Ack of the next frame
comes after the end of the window: the window ends at most the padding bits after the stop
bit, well within the 12.5 µs minimum gap of section 5.1.

### 5.5 BiSS-C MW initialization order

```c
cybsp_init();
/* UART and retarget-io */
bissc_hardware_init();        /* Smart I/O, seven TCPWMs, CDM DMA, SCB SPI */
mtb_biss_c_monitor_init(&bissc_config);
Cy_SysInt_Init(&bissc_frame_interrupt, mtb_biss_c_input_isr_handler);
Cy_SysInt_Init(&bissc_window_interrupt, mtb_biss_c_input_isr_handler);
__enable_irq();
```

> `mtb_biss_c_monitor_init()` does **not** configure SPI, TCPWM, or DMA — it validates and copies
> the configuration, checks the RX FIFO trigger level and the SPI RX and DMA interrupt masks set
> by `bissc_hardware_init()`, discards stored frames, and disables the NVIC line of the frame-end
> interrupt. Register the interrupt handler after a successful
> `mtb_biss_c_monitor_init()` and before `mtb_biss_c_monitor_start()`; the NVIC line stays
> disabled until the start.

### 5.6 Run loop

```c
for (;;)
{
    if (CY_RSLT_SUCCESS == mtb_biss_c_monitor_start())
    {
        Cy_SysLib_DelayUs(100UL);
        mtb_biss_c_monitor_stop();
    }

    do {
        result = mtb_biss_c_monitor_get_frame(&frame_info);
    } while ((CY_RSLT_GET_CODE(result) & MTB_BISS_C_STATUS_BUFFER_EMPTY) == 0U);
    /* print the last frame that was read */
}
```

`mtb_biss_c_monitor_start()` returns `MTB_BISS_C_RSLT_TIMEOUT` when the bus stays busy for
`MTB_BISS_C_START_TIMEOUT_US`; the loop then simply retries.

Any result without `MTB_BISS_C_STATUS_BUFFER_EMPTY` carries a decoded frame. The faults of
that frame alone — CRC, MA frequency, invalid MA or CDM — are in `frame_info.status`.

---

## 6. Emulator stimulus and expected results

Build and program the application, then feed the SLO and MA lines from a BiSS-C frame
generator and read the debug UART at 115200 8N1 (the port enumerated as `KitProg3 USB-UART`).

### 6.1 Emulator stimulus

The reference output below is produced by a BiSS-C slave emulator, for example a second
KIT_XMC52_EVK. It clocks MA at 5 MHz on `P19.2` and drives
the following byte sequence on SLO (`P14.1` on the emulator board), MSB first, at the MA clock rate:

```
0xC0, 0x00, 0x28, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F, 0x70, 0x00, 0x00, 0x00, 0x3F
```

| № | Bits | Value | Meaning |
|---|---|---|---|
| 1 | 1 … 2 | `11` | idle, line high |
| 2 | 3 … 18 | `0` x 16 | acknowledge, line pulled low |
| 3 | 19 | `1` | start bit |
| 4 | 20 | `0` | CDS |
| 5 | 21 … 76 | `0x80_0000_0000_0001` | 56 payload bits |
| 6 | 77 … 78 | `11` | `nE`, `nW` |
| 7 | 79 … 84 | `110111` | 6-bit CRC = `0x37` |
| 8 | 85 … 114 | `0` | stop bit and timeout, line low for 30 bits = 6 µs |
| 9 | 115 … 120 | `1` | line returns to idle |

Wiring between the boards: emulator `P14.1` (SLO) → monitor `P13.1`, emulator `P19.2` (MA)
→ monitor `P14.1`, common GND. On the emulator board, connect `P14.3` to `P13.7` with a
jumper wire.

The capture window opens at bit 20 (CDS) and spans 66 clocks, so bits 20 … 85 end up in the
RX FIFO. 1.25 µs after the last MA clock, while SLO is still low in the timeout, the
terminal count of `MA_END` triggers the CDM DMA, whose completion raises the frame-end interrupt.

> The timeout must be longer than 1.25 µs plus the DMA latency; the interrupt latency does
> not count, because the DMA samples the CDM.

### 6.2 Expected output

The field values below were recorded on KIT_XMC52_EVK with this emulator and are
shown in the print format of section 8:

```
BiSS-C middleware monitor started
CDS: 0x0 POS: 0x0080000000000001 E/W: 0x03 CRC: 0x0037 CRC_DATA: 0x0200000000000007 CRC_BITS: 58 CDM: 0 MA: 5026820 Hz FRAME: 0 STATUS: 0x0000
```

The measured MA frequency differs from 5 MHz by the clock tolerance of the two boards
(+0.5 % in the reference setup) and stays within the default `ma_tol_ticks`.

| № | Field | Meaning |
|---|---|---|
| 1 | `CDS` | control-data select bit |
| 2 | `POS` | payload data (56 bits) |
| 3 | `E/W` | `nE`, `nW` flags |
| 4 | `CRC` | CRC taken from the frame |
| 5 | `CRC_DATA` / `CRC_BITS` | data the CRC was computed over and its length (`DATA + 2`) |
| 6 | `CDM` | CDM bit sent by the master; depends on the master |
| 7 | `MA` | measured MA frequency, 0 with `MTB_BISS_C_STATUS_MA_INVALID` |
| 8 | `FRAME` | ring-buffer slot index, 0…31 |
| 9 | `STATUS` | frame-level `MTB_BISS_C_STATUS_*` flags; `0x0000` means no errors |

| № | `STATUS` bit | Meaning |
|---|---|---|
| 1 | `0x0001` `MTB_BISS_C_STATUS_CRC_ERROR` | CRC mismatch |
| 2 | `0x0040` `MTB_BISS_C_STATUS_MA_FREQ_HIGH` | MA faster than `freq_period` allows |
| 3 | `0x0080` `MTB_BISS_C_STATUS_MA_FREQ_LOW` | MA slower than `freq_period` allows |
| 4 | `0x0100` `MTB_BISS_C_STATUS_MA_INVALID` | MA not measured, for example a too short burst |
| 5 | `0x0200` `MTB_BISS_C_STATUS_CDM_INVALID` | SLO was already high, the CDM was sampled after the timeout |

---

## 7. Adapting to a different encoder

| № | Change | Where | Effect |
|---|---|---|---|
| 1 | Payload length | `BISS_USER_DEFINED_BITS` | changes `C` and the capture window |
| 2 | CRC length | `MTB_BISS_C_CRC_BITS` (6 … 16) | redistributes bits inside the channel, window unchanged |
| 3 | CRC polynomial | `crc_poly` at run time, or `MTB_BISS_C_CRC_POLY` (overridable via `#ifndef`) | — |
| 4 | MA frequency | `MTB_BISS_C_USER_FREQ_PERIOD` (1 … 10 MHz) | `PWM` period and the expected MA frequency; 80 MHz / (period + 1) |
| 5 | MA tolerance | `ma_tol_ticks` | width of the `MA_FREQ_HIGH` / `MA_FREQ_LOW` window |
| 6 | Buffer depth | `MTB_BISS_C_RING_SLOT_COUNT` (up to 255) | RAM = count x 16 bytes |
| 7 | Overflow policy | `MTB_BISS_C_RING_WRITE_MODE` | `..._RING_DROP` or `..._RING_OVERRUN` |
| 8 | `CLK_PERI` | **System Clocks** tab | timer values follow it at run time; set `MA_END.Period` to 1.25 µs again |

Nothing in `design.modus` has to change for items 1…7 — `bissc_hardware_init()` recomputes
`RxDataWidth`, `RxTriggerLevel` and all timer values on the next reset.

### 7.1 Selecting the expected clock frequency

The clock is controlled through the **TCPWM period value**, not through a frequency value.
The resulting frequency is

$$f = \frac{f_{CLK\_PERI}}{P + 1}, \qquad P = \texttt{MTB\_BISS\_C\_USER\_FREQ\_PERIOD}$$

Only frequencies for which $80\ \text{MHz} / f$ is an integer can be reproduced exactly with
`CLK_PERI = 80 MHz`:

| № | Target, MHz | $80 / f$ | `MTB_BISS_C_USER_FREQ_PERIOD` | Actual, MHz | Error |
|---|---|---|---|---|---|
| 1 | 10.0 | 8 | 7 | 10.000 | 0 % |
| 2 | 9.5 | 8.421 | — | 8.889 (`P` = 8) or 10.000 (`P` = 7) | −6.4 % / +5.3 % |
| 3 | 9.0 | 8.889 | — | 8.889 (`P` = 8) | −1.2 % |
| 4 | 8.5 | 9.412 | — | 8.889 (`P` = 8) or 8.000 (`P` = 9) | +4.6 % / −5.9 % |
| 5 | 8.0 | 10 | 9 | 8.000 | 0 % |
| 6 | 5.0 | 16 | 15 | 5.000 | 0 % |
| 7 | 4.0 | 20 | 19 | 4.000 | 0 % |
| 8 | 2.5 | 32 | 31 | 2.500 | 0 % |
| 9 | 2.0 | 40 | 39 | 2.000 | 0 % |
| 10 | 1.0 | 80 | 79 | 1.000 | 0 % |

To hit 9.5, 9.0 or 8.5 MHz exactly, change `CLK_PERI` in the **System Clocks** tab instead of
the period. For example, with `P = 7` (divide by 8) a `CLK_PERI` of 76, 72 or 68 MHz yields
exactly 9.5, 9.0 or 8.5 MHz. The timer values of section 5.4 and the MA frequency reported
by the middleware follow `CLK_PERI` automatically.

---

## 8. Main

```
int main(void)
{
    cy_rslt_t result;
    cy_rslt_t bissc_frame_result;
    cy_en_sysint_status_t sysint_status;
    mtb_biss_c_frame_info_t bissc_frame_info;
    bool bissc_frame_available;

    __disable_irq();

    /* Initialize the device and board peripherals */
    result = cybsp_init();

    /* Board init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    /* Debug UART init */
    result = (cy_rslt_t)Cy_SCB_UART_Init(UART_HW, &UART_config, &UART_context);

    /* UART init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    Cy_SCB_UART_Enable(UART_HW);

    /* Setup the HAL UART */
    result = mtb_hal_uart_setup(&UART_hal_obj, &UART_hal_config, &UART_context, NULL);

    /* HAL UART init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    Cy_SysLib_Delay(1000UL);

    result = cy_retarget_io_init(&UART_hal_obj);

    /* HAL retarget_io init failed. Stop program execution */
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    bissc_hardware_init();

    result = mtb_biss_c_monitor_init(&bissc_config);
    if (result != CY_RSLT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    sysint_status = Cy_SysInt_Init(&bissc_frame_interrupt,
                                   mtb_biss_c_input_isr_handler);
    if (sysint_status == CY_SYSINT_SUCCESS)
    {
        sysint_status = Cy_SysInt_Init(&bissc_window_interrupt,
                                       mtb_biss_c_input_isr_handler);
    }
    if (sysint_status != CY_SYSINT_SUCCESS)
    {
        CY_ASSERT(0);
    }

    /* Enable global interrupts */
    __enable_irq();

    printf("BiSS-C middleware monitor started\r\n");

    for (;;)
    {
        bissc_frame_available = false;

        if (CY_RSLT_SUCCESS == mtb_biss_c_monitor_start())
        {
            Cy_SysLib_DelayUs(100UL);
            mtb_biss_c_monitor_stop();
        }

        do
        {
            bissc_frame_result = mtb_biss_c_monitor_get_frame(&bissc_frame_info);
            if ((CY_RSLT_GET_CODE(bissc_frame_result) & MTB_BISS_C_STATUS_BUFFER_EMPTY) == 0U)
            {
                bissc_frame_available = true;
            }
        } while ((CY_RSLT_GET_CODE(bissc_frame_result) & MTB_BISS_C_STATUS_BUFFER_EMPTY) == 0U);

        if (bissc_frame_available)
        {
            printf("CDS: 0x%01X POS: 0x%08lX%08lX E/W: 0x%02X "
                   "CRC: 0x%04X CRC_DATA: 0x%08lX%08lX CRC_BITS: %u "
                   "CDM: %u MA: %lu Hz FRAME: %u STATUS: 0x%04X\r\n",
                   (unsigned int)bissc_frame_info.cds,
                   (unsigned long)bissc_frame_info.high,
                   (unsigned long)bissc_frame_info.low,
                   (unsigned int)bissc_frame_info.error_warning,
                   (unsigned int)bissc_frame_info.crc,
                   (unsigned long)(bissc_frame_info.crc_data >> 32U),
                   (unsigned long)bissc_frame_info.crc_data,
                   (unsigned int)bissc_frame_info.crc_data_length,
                   (unsigned int)bissc_frame_info.cdm,
                   (unsigned long)bissc_frame_info.ma_freq_hz,
                   (unsigned int)bissc_frame_info.index,
                   (unsigned int)bissc_frame_info.status);
        }

        Cy_SysLib_Delay(2UL);
    }
}
```
