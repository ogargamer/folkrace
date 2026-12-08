# STM32G474CBT6 Solder Reference & Color-Coded Pinout

> **Board:** WeAct Studio **STM32G474CBT6** Core Board (Front Axle & Rear Axle MCUs use identical pinouts)  
> **Firmware Source of Truth:** [`4_stm32/src/config_pins.h`](src/config_pins.h) · [`4_stm32/src/main.cpp`](src/main.cpp) · [`3_esp32/ESP32_Main/include/config.h`](../3_esp32/ESP32_Main/include/config.h)

---

## 1. Color Scheme (Component + Dual-Color Wire Standard)

Each subsystem has a **Base Wire Color** so you can tell which harness a wire belongs to at a glance, plus an optional **Tip / Heatshrink Band** (dual-color) to identify the exact signal inside that harness.

> **Note vs [`drawio/folkrace_wiring.drawio`](../drawio/folkrace_wiring.drawio):** This solder guide groups physical harness wire colors by **subsystem** (Orange=M1, Blue=M2, Purple=Enc1, Green=Enc2, Yellow=UART), whereas the Draw.io schematic colors lines by **signal function** (Blue=IN1/MOSI, Orange=IN2/CSN, Green=IN3/SCK, Purple=EN/UART_RX, Magenta=MISO/UART_TX) for cross-board readability.

| Badge | Subsystem | Base Wire Color | Dual-Color / Tip Band Convention |
| :---: | :--- | :--- | :--- |
| 🟥 | **3.3V Logic Power** | **Red** | Solid Red (`3V3` to encoders) |
| ⬛ | **Ground** | **Black** | Solid Black (`GND` to encoders, drivers, ESP32) |
| 🟧 | **Motor 1 Driver (`TIM2`)** | **Orange** | Orange + `[A: Yellow · B: Blue · C: Green · EN: White]` |
| 🟦 | **Motor 2 Driver (`TIM3`)** | **Blue** | Blue + `[A: Yellow · B: Orange · C: Green · EN: White]` |
| 🟪 | **Encoder 1 (`MT6816 #1 / SPI1`)** | **Purple** | Purple + `[SCK: White · MISO: Yellow · MOSI: Blue · CS: Black]` |
| 🟩 | **Encoder 2 (`MT6816 #2 / SPI2`)** | **Green** | Green + `[SCK: White · MISO: Yellow · MOSI: Blue · CS: Black]` |
| 🟨 | **ESP32 UART Link (`USART1`)** | **Yellow** | Yellow + `[TX->ESP: White · RX<-ESP: Black]` |
| ⬜ | **Reserved / Onboard / Unused** | — | Do **not** solder external signals |

---

## 2. Physical Board Map (Top-Down, USB-C on Left)

Hold the board **component-side up** with the **USB-C port on the LEFT** and the **4-pin SWD header on the RIGHT** (matching the WeAct silkscreen).

### Top Header (`2 x 12` — `NRST` button left, `KEY` button right)

| Row | Col 1 | Col 2 | Col 3 | Col 4 | Col 5 | Col 6 | Col 7 | Col 8 | Col 9 | Col 10 | Col 11 | Col 12 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Outer** | 🟥<br>**3V3**<br>`3.3V` | ⬛<br>**GND**<br>`GND` | 🟩<br>**B11**<br>`ENC2_CS` | ⬜<br>**V+**<br>*Power* | ⬜<br>**B1**<br>*Spare* | ⬜<br>**NC**<br>— | 🟦<br>**A6**<br>`M2_C` | 🟦<br>**A4**<br>`M2_B` | 🟧<br>**A2**<br>`M1_C` | ⬜<br>**A0**<br>*Diag* | ⬜<br>**C15**<br>*Spare* | ⬜<br>**C13**<br>*KEY* |
| **Inner** | 🟥<br>**3V3**<br>`3.3V` | ⬛<br>**GND**<br>`GND` | ⬜<br>**B10**<br>*Spare* | ⬜<br>**B2**<br>*Spare* | 🟦<br>**B0**<br>`M2_A` | 🟦<br>**A7**<br>`M2_EN` | 🟧<br>**A5**<br>`M1_A` | 🟧<br>**A3**<br>`M1_EN` | 🟧<br>**A1**<br>`M1_B` | ⬜<br>**NRST**<br>*Reset* | ⬜<br>**C14**<br>*Spare* | ⬜<br>**VB**<br>*VBAT* |

### Bottom Header (`2 x 12` — `BOOT0` button left)

| Row | Col 1 | Col 2 | Col 3 | Col 4 | Col 5 | Col 6 | Col 7 | Col 8 | Col 9 | Col 10 | Col 11 | Col 12 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Inner** | ⬜<br>**VCC**<br>*Power* | ⬛<br>**GND**<br>`GND` | 🟩<br>**B13**<br>`E2_SCK` | 🟩<br>**B15**<br>`E2_MOSI` | ⬜<br>**A8**<br>*LED* | 🟨<br>**A10**<br>`UART_RX` | ⬜<br>**A12**<br>*USB D+* | ⬜<br>**NC**<br>— | 🟪<br>**B3**<br>`E1_SCK` | 🟪<br>**B5**<br>`E1_MOSI` | ⬜<br>**B7**<br>*Spare* | ⬜<br>**B9**<br>*Spare* |
| **Outer** | ⬜<br>**VCC**<br>*Power* | ⬛<br>**GND**<br>`GND` | ⬜<br>**B12**<br>*Spare* | 🟩<br>**B14**<br>`E2_MISO` | ⬜<br>**NC**<br>— | 🟨<br>**A9**<br>`UART_TX` | ⬜<br>**A11**<br>*USB D-* | 🟪<br>**A15**<br>`E1_CS` | ⬜<br>**NC**<br>— | 🟪<br>**B4**<br>`E1_MISO` | ⬜<br>**B6**<br>*Spare* | ⬜<br>**B8**<br>*BOOT0* |

### Right Edge SWD Header (`1 x 4`, Top to Bottom)

| Pin 1 (Top) | Pin 2 | Pin 3 | Pin 4 (Bottom) |
| :---: | :---: | :---: | :---: |
| ⬛ **GND** | ⬜ **CLK** (`PA14`) | ⬜ **DIO** (`PA13`) | 🟥 **3V3** |

---

## 3. Color-Coded Wiring Overview

```mermaid
flowchart LR
    classDef m1 fill:#fff3e0,stroke:#e65100,stroke-width:2px,color:#bf360c
    classDef m2 fill:#e3f2fd,stroke:#1565c0,stroke-width:2px,color:#0d47a1
    classDef e1 fill:#f3e5f5,stroke:#6a1b9a,stroke-width:2px,color:#4a148c
    classDef e2 fill:#e8f5e9,stroke:#2e7d32,stroke-width:2px,color:#1b5e20
    classDef uart fill:#fffde7,stroke:#f9a825,stroke-width:2px,color:#f57f17
    classDef pwr fill:#ffebee,stroke:#c62828,stroke-width:2px,color:#b71c1c
    classDef gnd fill:#eceff1,stroke:#263238,stroke-width:2px,color:#111111
    classDef mcu fill:#212121,stroke:#616161,stroke-width:2px,color:#ffffff

    STM["STM32G474CBT6<br/>WeAct Core Board"]:::mcu

    subgraph TOP["Top Header (Motors + Enc2 CS + Power)"]
        direction TB
        M1_PINS["M1 TIM2 @ 25kHz<br/>PA5: M1_A | PA1: M1_B<br/>PA2: M1_C | PA3: M1_EN"]:::m1
        M2_PINS["M2 TIM3 @ 25kHz<br/>PB0: M2_A | PA4: M2_B<br/>PA6: M2_C | PA7: M2_EN"]:::m2
        E2_CS["PB11: ENC2_CS"]:::e2
        PWR_T["3V3 (Col 1) | GND (Col 2)"]:::pwr
    end

    subgraph BOT["Bottom Header (SPI1 + SPI2 + ESP32 UART)"]
        direction TB
        E1_PINS["ENC1 SPI1<br/>PB3: SCK | PB4: MISO<br/>PB5: MOSI | PA15: CS"]:::e1
        E2_PINS["ENC2 SPI2 (AF5)<br/>PB13: SCK | PB14: MISO<br/>PB15: MOSI"]:::e2
        U_PINS["USART1 @ 921,600<br/>PA9: TX -> ESP RX<br/>PA10: RX <- ESP TX"]:::uart
        GND_B["GND (Col 2)"]:::gnd
    end

    DRV1["BLDC Driver 1 (M1)"]:::m1
    DRV2["BLDC Driver 2 (M2)"]:::m2
    ENC1["MT6816 #1 (M1)"]:::e1
    ENC2["MT6816 #2 (M2)"]:::e2
    ESP["ESP32-S3 Main<br/>Front: 18/17 | Rear: 16/15"]:::uart

    STM --- TOP
    STM --- BOT
    M1_PINS --> DRV1
    M2_PINS --> DRV2
    E1_PINS <--> ENC1
    E2_PINS <--> ENC2
    E2_CS --> ENC2
    PWR_T --> ENC1 & ENC2
    U_PINS <--> ESP
    GND_B --- DRV1 & DRV2 & ENC1 & ENC2 & ESP
```

---

## 4. Solder Tables by Component (Recommended Solder Order)

> **Tip:** Solder **inner-row pins before outer-row pins** if soldering directly into header holes without pin headers, so adjacent wires don't block your iron tip.

### Step 1 — 🟧 Motor 1 Driver (`TIM2` @ 25 kHz, Top Header Cols 7–9)

| STM32 Pin | Silkscreen | Header Position | Signal Macro | Dual-Color Wire | Connect To |
| :--- | :---: | :--- | :--- | :--- | :--- |
| **`PA5`** | `A5` | Top Col 7, **Inner** | `M1_PWM_A` (`TIM2_CH1`) | 🟧+🟨 Orange / Yellow | Driver 1 `IN1` / Phase A |
| **`PA1`** | `A1` | Top Col 9, **Inner** | `M1_PWM_B` (`TIM2_CH2`) | 🟧+🟦 Orange / Blue | Driver 1 `IN2` / Phase B |
| **`PA2`** | `A2` | Top Col 9, **Outer** | `M1_PWM_C` (`TIM2_CH3`) | 🟧+🟩 Orange / Green | Driver 1 `IN3` / Phase C |
| **`PA3`** | `A3` | Top Col 8, **Inner** | `M1_EN` (GPIO Out) | 🟧+⬜ Orange / White | Driver 1 `EN` (Active High) |
| **`GND`** | `GND` | Top Col 2 | Common Ground | ⬛ Black | Driver 1 Logic `GND` |

### Step 2 — 🟦 Motor 2 Driver (`TIM3` @ 25 kHz, Top Header Cols 5–8)

| STM32 Pin | Silkscreen | Header Position | Signal Macro | Dual-Color Wire | Connect To |
| :--- | :---: | :--- | :--- | :--- | :--- |
| **`PB0`** | `B0` | Top Col 5, **Inner** | `M2_PWM_A` (`TIM3_CH3`) | 🟦+🟨 Blue / Yellow | Driver 2 `IN1` / Phase A |
| **`PA4`** | `A4` | Top Col 8, **Outer** | `M2_PWM_B` (`TIM3_CH2`) | 🟦+🟧 Blue / Orange | Driver 2 `IN2` / Phase B |
| **`PA6`** | `A6` | Top Col 7, **Outer** | `M2_PWM_C` (`TIM3_CH1`) | 🟦+🟩 Blue / Green | Driver 2 `IN3` / Phase C |
| **`PA7`** | `A7` | Top Col 6, **Inner** | `M2_EN` (GPIO Out) | 🟦+⬜ Blue / White | Driver 2 `EN` (Active High) |
| **`GND`** | `GND` | Top Col 2 | Common Ground | ⬛ Black | Driver 2 Logic `GND` |

> **Important vs [`4_stm32/README.md`](README.md):** The older README table swaps `PA6` and `PB0`. In active firmware ([`config_pins.h`](src/config_pins.h#L101-L111) and [`main.cpp`](src/main.cpp#L691-L696)), **`PB0` is `M2_PWM_A` (`CCR3`)** and **`PA6` is `M2_PWM_C` (`CCR1`)**.

### Step 3 — 🟪 Encoder 1 (`MT6816 #1` on `SPI1`, Bottom Header Cols 8–10)

| STM32 Pin | Silkscreen | Header Position | Signal Macro | Dual-Color Wire | MT6816 #1 Pin |
| :--- | :---: | :--- | :--- | :--- | :--- |
| **`PB3`** | `B3` | Bottom Col 9, **Inner** | `PIN_SPI1_SCK` | 🟪+⬜ Purple / White | `CLK` |
| **`PB4`** | `B4` | Bottom Col 10, **Outer** | `PIN_SPI1_MISO` | 🟪+🟨 Purple / Yellow | `DO` (`MISO`) |
| **`PB5`** | `B5` | Bottom Col 10, **Inner** | `PIN_SPI1_MOSI` | 🟪+🟦 Purple / Blue | `DI` (`MOSI`) |
| **`PA15`** | `A15` | Bottom Col 8, **Outer** | `PIN_M1_CS` | 🟪+⬛ Purple / Black | `CSN` |
| **`3V3`** | `3V3` | Top Col 1 | `3.3V` | 🟥 Red | `3V3` / `VCC` |
| **`GND`** | `GND` | Bottom Col 2 | `GND` | ⬛ Black | `GND` |

### Step 4 — 🟩 Encoder 2 (`MT6816 #2` on `SPI2`, Bottom Cols 3–4 + Top Col 3)

| STM32 Pin | Silkscreen | Header Position | Signal Macro | Dual-Color Wire | MT6816 #2 Pin |
| :--- | :---: | :--- | :--- | :--- | :--- |
| **`PB13`** | `B13` | Bottom Col 3, **Inner** | `PIN_SPI2_SCK` | 🟩+⬜ Green / White | `CLK` |
| **`PB14`** | `B14` | Bottom Col 4, **Outer** | `PIN_SPI2_MISO` | 🟩+🟨 Green / Yellow | `DO` (`MISO`) |
| **`PB15`** | `B15` | Bottom Col 4, **Inner** | `PIN_SPI2_MOSI` | 🟩+🟦 Green / Blue | `DI` (`MOSI`) |
| **`PB11`** | `B11` | **Top Col 3, Outer** | `PIN_M2_CS` | 🟩+⬛ Green / Black | `CSN` |
| **`3V3`** | `3V3` | Top Col 1 | `3.3V` | 🟥 Red | `3V3` / `VCC` |
| **`GND`** | `GND` | Bottom Col 2 | `GND` | ⬛ Black | `GND` |

> **Note:** `PIN_M2_CS` is **`PB11`** (on the Top Header near `3V3`/`GND`), not `PB12`.

### Step 5 — 🟨 ESP32-S3 Main UART (`USART1` @ 921,600 baud, Bottom Header Col 6)

| STM32 Pin | Silkscreen | Header Position | Direction | Dual-Color Wire | Front Axle -> ESP32 | Rear Axle -> ESP32 |
| :--- | :---: | :--- | :---: | :--- | :--- | :--- |
| **`PA9`** | `A9` | Bottom Col 6, **Outer** | STM32 TX -> ESP32 RX | 🟨+⬜ Yellow / White | **`GPIO 18`** | **`GPIO 16`** |
| **`PA10`** | `A10` | Bottom Col 6, **Inner** | STM32 RX <- ESP32 TX | 🟨+⬛ Yellow / Black | **`GPIO 17`** | **`GPIO 15`** |
| **`GND`** | `GND` | Bottom Col 2 | Common Reference | ⬛ Black | **`GND`** | **`GND`** |

---

## 5. Reserved, Onboard & Unused Pins (Leave Unconnected)

| Pin(s) | Silkscreen | Header Location | Reason Reserved / Status |
| :--- | :---: | :--- | :--- |
| **`PA11` / `PA12`** | `A11` / `A12` | Bottom Col 7 (Outer / Inner) | Native USB `D-` / `D+` (USB CDC telemetry & DFU flashing) |
| **`PA13` / `PA14`** | `DIO` / `CLK` | Right SWD Header | Hardware SWD debug interface |
| **`PA8`** | `A8` | Bottom Col 5, Inner | Onboard status LED (`STATUS_LED`, driven `LOW` in `main.cpp`) |
| **`PC13`** | `C13` | Top Col 12, Outer | Onboard `KEY` pushbutton (`USER_BUTTON`) |
| **`PB8`** | `B8` | Bottom Col 12, Outer | `BOOT0` hardware boot pin & button |
| **`PA0`** | `A0` | Top Col 10, Outer | Defined as optional `PIN_PWM_DIAG` in `config_pins.h`; unused in `main.cpp` |
| **`PB1`, `PB2`, `PB6`, `PB7`, `PB9`, `PB10`, `PB12`, `PC14`, `PC15`** | — | Spare GPIOs | Unused in current firmware |

---

## 6. Pre-Power-On Bench Continuity Checklist

- [ ] **No `3V3` to `GND` short** (multimeter diode/continuity check between Top Col 1 and Top Col 2).
- [ ] **No adjacent-pin bridges** on Top Cols 5–9 (`M1`/`M2` PWM & `EN` sit side-by-side across both rows).
- [ ] **No adjacent-pin bridges** on Bottom Cols 3–4 (`SPI2`), Col 6 (`UART`), and Cols 8–10 (`SPI1`).
- [ ] **`PA9` -> ESP RX (`18` / `16`)** and **`PA10` <- ESP TX (`17` / `15`)** are crossed over (TX to RX), not straight-through.
- [ ] **`PB11` (`ENC2_CS`)** is wired from **Top Col 3 Outer** (not `PB12` on Bottom Col 3).
- [ ] **`M1_EN` (`PA3`)** and **`M2_EN` (`PA7`)** are not shorted to `3V3` (firmware pulls both `LOW` at boot before enabling FOC).
