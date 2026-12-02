<div align="center">



\# 18-DOF Hexapod Robot (`Hexapod\_F411`)



\*\*Six-legged walking robot featuring modular Object-Oriented C++ firmware on STM32F411 (Cortex-M4F), 3D analytical inverse kinematics with foot-radius compensation, 50 Hz synchronized tripod gait, dual-PCB hardware architecture (dedicated Control Board \& 6-channel XL4015 Power Distribution Board), and bearing-supported SolidWorks mechanics.\*\*



!\[MCU](https://img.shields.io/badge/MCU-STM32F411CEU6%20(100MHz)-03234B?style=flat-square\&logo=stmicroelectronics)

!\[Language](https://img.shields.io/badge/Firmware-C%2B%2B%20OOP%20%2F%20STM32%20HAL-00599C?style=flat-square)

!\[IDE](https://img.shields.io/badge/Toolchain-STM32CubeIDE%20(ARM%20GCC)-blue?style=flat-square)

!\[PCB](https://img.shields.io/badge/PCB-Altium%20Designer%20(Dual%20PCB)-A5915F?style=flat-square)

!\[CAD](https://img.shields.io/badge/CAD-SolidWorks-DA291C?style=flat-square)

!\[License](https://img.shields.io/badge/License-MIT-green?style=flat-square)



</div>



\---



\## Demo \& Prototype



<div align="center">

&#x20; <img src="docs/images/demo.gif" alt="18-DOF Hexapod Robot Demo" width="540"/>

&#x20; <p><em>50 Hz Tripod Gait locomotion and 9-direction Bluetooth control — <a href="https://youtu.be/GDTyAEo\_L-E">Watch Full Video on YouTube</a></em></p>

</div>



<p align="center">

&#x20; <img src="docs/images/robot\_prototype\_1.jpg" alt="Hexapod Hardware Prototype" width="46%"/>

&#x20; <img src="docs/images/cad\_assembly.jpg" alt="SolidWorks 3D Assembly" width="46%"/>

</p>



\---



\## Key Engineering Highlights



\* \*\*Modular C++ OOP Architecture over STM32 HAL:\*\* Decouples low-level drivers (`PCA9685`, `Servo`, `HC05`) from kinematics and gait planning (`RobotTypes`, `Leg`, `Gait`), bridged cleanly to CubeMX C interrupts via `extern "C"` (`app\_main.h`) and compiled with hardware FPU (`fpv4-sp-d16`, hard-float ABI).

\* \*\*Synchronized 64-Byte I2C Burst Updates:\*\* `PCA9685` caches all 16 channels in a local 64-byte shadow RAM buffer and pushes updates in a single I2C Auto-Increment (`MODE1\_AI`) transaction per driver (`flushBoth()`), ensuring simultaneous 18-servo motion at `50 Hz`.

\* \*\*Analytical 3-DOF Inverse Kinematics (FLU Frame):\*\* Precomputes leg mounting trig terms (`cos γ`, `sin γ`) at boot, compensates for the `10 mm` spherical foot tip and `63.43°` mechanical tibia zero-angle, and clamps reach to `\[78.5, 151.5] mm` to prevent kinematic singularities.

\* \*\*Square-Root Speed Scaling \& Dual-Layer Servo Protection:\*\* Splits Bluetooth speed scaling evenly via $\\sqrt{\\text{scale}}$ across both stride length and gait cadence for smooth velocity control without overloading MG996R servos (`T\_min = 1.0 s`). Each servo enforces logical joint limits and hardware pulse clamps (`600–2400 µs`), applying direction inversion \*before\* assembly trim offsets.

\* \*\*Dual-PCB Isolated Hardware Architecture:\*\* Separates sensitive logic from high-current servo loads using two custom 2-layer Altium PCBs: an \*\*`82 × 90 mm` Control Board\*\* (`STM32F411`, dual `PCA9685`, `LM2596S-5.0` with `1.1 A` PTC fuse, HC-05 \& PS2 headers) and a \*\*`100 × 100 mm` Power Distribution Board\*\* (6 independent `XL4015` buck rails, 1 per leg).



\---



\## System Architecture \& Motion Control



\### Real-Time Control Pipeline



```text

Bluetooth RC Controller App (Android)

&#x20;  │  USART2 RX Interrupt (9600 bps, non-blocking 1-byte IT)

&#x20;  ▼

HC05 Driver ──► Decoupled Direction (F, B, L, R, G, I, H, J, S) \& Speed (0–9, q)

&#x20;  │             Square-root scaling: step = MAX \* √scale, cycle = MIN / √scale

&#x20;  ▼

TIM3 Hardware Interrupt (50 Hz / 20 ms Tick)

&#x20;  ├── Gait::update(0.02s) \& computeLegOffset(): Tripod phase + cosine/sine swing + 2D yaw

&#x20;  ├── Leg::setBodyOffset(): Body Frame (P\_home + ΔP) ──► Leg Frame (-R\_body, rotate γ)

&#x20;  ├── Leg::solveIK(): Elbow-up 3-DOF IK + foot-radius \& singularity clamping

&#x20;  ├── Servo::setAngle(): Joint clamp ──► invert + trim offset ──► 600–2400 µs RAM cache

&#x20;  └── flushBoth(): 2× 64-byte I2C1 Fast Mode (400 kHz) burst writes

&#x20;         │

&#x20;         ▼

&#x20;  PCA9685 Left (0x40, ch 0–8) \& PCA9685 Right (0x41, ch 7–15) ──► 18× MG996R Servos

```



\### Coordinate Pipeline \& Analytical Inverse Kinematics

Each leg is mounted radially on a body of radius $R\_{\\text{body}} = 100\\text{ mm}$ at azimuth $\\gamma \\in \\{\\pm 30^\\circ, \\pm 90^\\circ, \\pm 150^\\circ\\}$ in the \*\*Forward–Left–Up (FLU)\*\* frame, with neutral stance reach $110\\text{ mm}$ ($R\_{\\text{total}} = 210\\text{ mm}$) and body height $H\_{\\text{body}} = 90\\text{ mm}$.



1\. \*\*Body-to-Leg Frame Transform:\*\*

&#x20;  $$x\_l = x\_b \\cos\\gamma + y\_b \\sin\\gamma - R\_{\\text{body}}, \\qquad y\_l = -x\_b \\sin\\gamma + y\_b \\cos\\gamma, \\qquad z\_l = z\_b$$



2\. \*\*Spherical Foot Compensation \& Reach Clamping ($R\_{\\text{foot}} = 10\\text{ mm}$):\*\*

&#x20;  $$z\_c = z\_l + R\_{\\text{foot}}, \\qquad \\theta\_{\\text{coxa}} = \\mathrm{atan2}(y\_l, x\_l), \\qquad r = \\sqrt{x\_l^2 + y\_l^2} - L\_1$$

&#x20;  $$D = \\mathrm{clamp}\\!\\left(\\sqrt{r^2 + z\_c^2},\\ 78.5\\text{ mm},\\ L\_2 + L\_3 - 0.5\\text{ mm}\\right)$$



3\. \*\*Elbow-Up Planar 2-Link Solution ($\\beta\_0 = 63.43^\\circ$ mechanical tibia offset):\*\*

&#x20;  $$\\theta\_{\\text{femur}} = \\mathrm{atan2}(z\_c, r) + \\arccos\\!\\left(\\frac{L\_2^2 + D^2 - L\_3^2}{2 L\_2 D}\\right)$$

&#x20;  $$\\theta\_{\\text{tibia}} = \\arccos\\!\\left(\\frac{L\_2^2 + L\_3^2 - D^2}{2 L\_2 L\_3}\\right) - \\beta\_0$$



\### Tripod Gait Trajectory (`Gait.cpp`)

Legs alternate in two statically stable tripods (\*\*Group A:\*\* `FL, RL, MR` at phase `0.0`; \*\*Group B:\*\* `ML, FR, RR` at phase `0.5`) with duty factor $\\beta = 0.50$:

\* \*\*Swing Phase ($u < 0.5$, $s = u / 0.5$):\*\* Smooth cosine horizontal sweep $k(s) = -0.5\\cos(\\pi s)$ and sinusoidal foot clearance $z(s) = H\_{\\text{step}}\\sin(\\pi s)$ ($H\_{\\text{step}} = 28\\text{ mm}$).

\* \*\*Stance Phase ($u \\ge 0.5$, $s = (u - 0.5)/0.5$):\*\* Constant-velocity ground propulsion $k(s) = 0.5 - s$, $z(s) = 0$.

\* \*\*Omnidirectional \& Arc Motion:\*\* Superimposes linear stride $(k \\cdot \\Delta x,\\ k \\cdot \\Delta y)$ with 2D yaw rotation around body origin on `homeBodyPos` (`MAX\_STEP\_X = 50 mm`, `MAX\_TURN = 16°/cycle`, `0.75×` blending on diagonal arc commands `G, I, H, J`).



\### Motion \& Calibration Parameters



| Parameter | Value | Source |

| :--- | :--- | :--- |

| Control Tick / PWM Frequency | `50 Hz` (`20 ms`) | `TIM3` (`PSC = 9999`, `ARR = 199` @ `100 MHz`) |

| Home Stance (`R\_body` / `Reach` / `Height`) | `100 mm` / `110 mm` / `90 mm` | `Leg.cpp`, `app\_main.cpp` |

| Link Lengths (`L1` / `L2` / `L3`) | `\[40] / \[62] / \[90] mm` (`L2 + L3 = 152 mm`) | `RobotTypes.hpp` / `Leg.hpp` |

| Step Height / Max Stride / Max Yaw | `28 mm` / `50 mm` / `16°` | `app\_main.cpp` |

| Min Safe Cycle Period | `1.0 s` (`100%` speed `'q'`) | `app\_main.cpp` |

| Joint Angle Limits (Coxa / Femur / Tibia) | `\[-45°, +45°]` / `\[-60°, +60°]` / `\[-5°, +60°]` | `app\_main.cpp` |

| Servo Hardware Pulse Clamps | `600 – 2400 µs` (`1500 µs` neutral) | `Servo.cpp` |



\### Bluetooth Control Mapping (`HC-05`, 9600 bps)



| Command | Action | Command | Action |

| :--- | :--- | :--- | :--- |

| `F` / `B` | Walk Forward / Backward | `L` / `R` | Rotate Left (`+Yaw`) / Right (`-Yaw`) |

| `G` / `I` | Forward-Left / Forward-Right Arc (`0.75×`) | `H` / `J` | Backward-Left / Backward-Right Arc (`0.75×`) |

| `S` | Stop \& Hold Neutral Stance | `0`–`9`, `q` | 11 Speed Levels (`0%`–`100%`, default `50%`) |



\---



\## Hardware \& Dual-PCB Design (Altium Designer)



To prevent high-current servo transients (`15–20 A` peak stall) from causing MCU brownouts or EMI issues, the electronics are split into \*\*two vertically stacked custom 2-layer PCBs\*\* designed in \*\*Altium Designer\*\* with full Gerbers, NC Drill files, and BOM spreadsheets (`altium/control/BOM.xlsx`):



\### 1. Control Board (`altium/control/hexapod.PrjPcb` — `82 mm × 90 mm`)

Designed with a 3-sheet hierarchical schematic (`MCU.SchDoc`, `driver.SchDoc`, `control\_power.SchDoc`) and verified with \*\*0 electrical DRC errors\*\* (0 clearance, short-circuit, or unrouted net violations):

\* \*\*MCU \& PWM Stage:\*\* Houses the `STM32F411CEU6` Black Pill and dual `PCA9685` I2C PWM drivers with `4.7 kΩ` bus pull-ups and clean breakout headers for all 18 servo signals (`S0`–`S17`).

\* \*\*Protected Logic Power Rail:\*\* Onboard `LM2596SX-5.0` step-down regulator (`33 µH` shielded inductor + `B550C` Schottky diode) protected by a `MF-MSMF110` (`1.1 A`) resettable PTC fuse.

\* \*\*Wireless Interfaces:\*\* Dedicated `HC-05` Bluetooth UART header plus a reserved \*\*SPI header (`ATTN`, `MOSI`, `MISO`, `SCK`)\*\* for PS2 wireless gamepad expansion.



> \*\*Control Schematic PDF:\*\* \[View / Download Control Board Schematics (`docs/control\_schematic.pdf`)](docs/control\_schematic.pdf)



<p align="center">

&#x20; <img src="docs/images/control\_pcb\_3d.png" alt="Control PCB 3D Render" width="46%"/>

&#x20; <img src="docs/images/control\_pcb\_2d.png" alt="Control PCB 2D Routing" width="46%"/>

</p>



\### 2. 6-Channel Power Distribution Board (`altium/power/main\_power.PrjPcb` — `100 mm × 100 mm`)

Designed with a 4-sheet hierarchical schematic (`power.SchDoc`, `main\_power.SchDoc`, `main\_power\_2.SchDoc`, `main\_power\_3.SchDoc`):

\* \*\*6× Independent XL4015 Buck Regulators (`Buck1`–`Buck6`):\*\* Steps `12 V` LiPo input down to `6.5 V` per leg (`47 µH / 5 A` toroidal inductors, SMC Schottky diodes, SMD electrolytic/0805 filtering, and per-rail `6.5 V` status LEDs `LED1`–`LED6`).

\* \*\*High-Current Power Routing:\*\* Dedicated `1.0–1.5 mm` power traces and `0.3–0.4 mm` PWM signal pass-through headers (`PWM\_0`–`PWM\_17`) feeding all 18 MG996R servos cleanly.



> \*\*Power Schematic PDF:\*\* \[View / Download Power Board Schematics (`docs/power\_schematic.pdf`)](docs/power\_schematic.pdf)



<p align="center">

&#x20; <img src="docs/images/power\_pcb\_3d.png" alt="Power PCB 3D Render" width="46%"/>

&#x20; <img src="docs/images/power\_pcb\_2d.png" alt="Power PCB 2D Routing" width="46%"/>

</p>



\### Bill of Materials (Key Components)



| Subsystem | Component | Specification / Notes |

| :--- | :--- | :--- |

| Microcontroller | \*\*STM32F411CEU6\*\* | Black Pill, Cortex-M4F @ 100 MHz (25 MHz HSE, 512 KB Flash, 128 KB RAM) |

| PWM Drivers | \*\*2× PCA9685\*\* | 16-ch 12-bit I2C PWM (`0x40` Left, `0x41` Right, 400 kHz Fast Mode) |

| Logic Power Stage | \*\*LM2596SX-5.0 + MF-MSMF110\*\* | 5 V logic buck regulator with `1.1 A` resettable PTC fuse (Control PCB) |

| Servo Power Stage | \*\*6× XL4015 Buck\*\* | 12 V → 6.5 V dedicated per-leg power rails, `47 µH / 5 A` inductors (Power PCB) |

| Actuators | \*\*18× MG996R\*\* | High-torque metal-gear servos (3-DOF × 6 legs, individually trimmed) |

| Wireless Control | \*\*HC-05 Bluetooth\*\* | Classic Bluetooth SPP (`USART2` @ 9600 bps) + reserved PS2 SPI header |

| Bearings | \*\*F624ZZ\*\* | Flanged miniature ball bearings for low-friction leg pivots |



\### STM32F411CEU6 Pinout \& 18-Servo Channel Mapping



| Peripheral | Signal | MCU Pin | Configuration |

| :--- | :--- | :--- | :--- |

| \*\*PWM Drivers (`I2C1`)\*\* | `SCL` / `SDA` | `PB6` / `PB7` | Fast Mode 400 kHz (`PCA9685` @ `0x40`, `0x41`) |

| \*\*Bluetooth (`USART2`)\*\* | `TX` / `RX` | `PA2` / `PA3` | Async 9600 bps, 8N1, RX Interrupt enabled |

| \*\*Gait Scheduler (`TIM3`)\*\* | Internal Clock | — | 100 MHz, `PSC = 9999`, `ARR = 199` → \*\*50 Hz ISR\*\* |

| \*\*Debug (`SWD`)\*\* | `SWDIO` / `SWCLK` | `PA13` / `PA14` | Serial Wire Debug (ST-Link V2) |

| \*\*HSE Clock / LED\*\* | `OSC` / `LED` | `PH0–PH1` / `PC13` | 25 MHz crystal → PLL 100 MHz; status output |



| Leg ID \& Position | Azimuth ($\\gamma$) | PCA9685 Board | Coxa / Femur / Tibia Channels |

| :--- | :---: | :---: | :---: |

| \*\*Leg 0\*\* — Front-Left (`FL`) | `+30°` | Left (`0x40`) | `CH 8` / `CH 7` / `CH 6` |

| \*\*Leg 1\*\* — Mid-Left (`ML`) | `+90°` | Left (`0x40`) | `CH 5` / `CH 4` / `CH 3` |

| \*\*Leg 2\*\* — Rear-Left (`RL`) | `+150°` | Left (`0x40`) | `CH 2` / `CH 1` / `CH 0` |

| \*\*Leg 3\*\* — Front-Right (`FR`) | `-30°` | Right (`0x41`) | `CH 7` / `CH 8` / `CH 9` |

| \*\*Leg 4\*\* — Mid-Right (`MR`) | `-90°` | Right (`0x41`) | `CH 10` / `CH 11` / `CH 12` |

| \*\*Leg 5\*\* — Rear-Right (`RR`) | `-150°` | Right (`0x41`) | `CH 13` / `CH 14` / `CH 15` |



\---



\## Mechanical Design (SolidWorks)



The full hexapod structure (`solidwork/robotnew1.SLDASM`) was modeled in \*\*SolidWorks\*\*:

\* \*\*Dual-Deck Chassis:\*\* Main plates (`de.SLDPRT`, `tanngtren.SLDPRT`, `banhtron.SLDPRT`) housing the stacked Control PCB, 6-channel XL4015 Power PCB, and 3S LiPo battery pack.

\* \*\*Bearing-Supported 3-DOF Legs:\*\* Modular leg sub-assemblies (`legnew.SLDASM`, `khop1.SLDPRT`, `khop2.SLDPRT`, `khop3new1.SLDPRT`) fitted for `MG996R` servos (`mg996R\_v2.SLDPRT`) with opposing \*\*F624ZZ flanged ball bearings\*\* (`F624ZZ.sldasm`) to carry radial loads and minimize joint backlash.



<div align="center">

&#x20; <img src="docs/images/cad\_leg.jpg" alt="3-DOF Hexapod Leg Assembly with F624ZZ Bearings" width="460"/>

&#x20; <p><em>Modular 3-DOF leg assembly featuring MG996R actuators and F624ZZ flanged support bearings.</em></p>

</div>



\---



\## Repository Structure



```text

hexapod\_robot/

├── HAL/                               # STM32CubeIDE C++ / HAL firmware project (Hexapod\_F411)

│   ├── App/

│   │   ├── Inc/                       # C++ headers (Gait, Leg, Servo, PCA9685, HC05, RobotTypes)

│   │   └── Src/                       # C++ implementation \& C/C++ HAL bridge (app\_main.cpp)

│   ├── Core/                          # STM32CubeMX peripheral init (I2C1, USART2, TIM3, GPIO)

│   ├── Drivers/                       # CMSIS \& STM32F4xx HAL drivers

│   └── Hexapod\_F411.ioc               # STM32CubeMX hardware configuration

├── altium/

│   ├── control/                       # 82×90 mm Control PCB (STM32F411, 2x PCA9685, LM2596S-5.0, BOM, Gerbers)

│   └── power/                         # 100×100 mm Power PCB (6x XL4015 per-leg rails, Gerbers)

├── solidwork/                         # SolidWorks 3D parts (.SLDPRT) \& assemblies (robotnew1.SLDASM)

├── docs/

│   ├── control\_schematic.pdf          # Control Board hierarchical schematics (Altium SmartPDF)

│   ├── power\_schematic.pdf            # Power Board hierarchical schematics (Altium SmartPDF)

│   └── images/                        # Demo GIF, prototype photo, CAD renders, Control \& Power PCB views

└── README.md

```



\---



\## Getting Started



\### Prerequisites

\* \*\*IDE / Toolchain:\*\* STM32CubeIDE (`arm-none-eabi-gcc` / `g++` with hardware FPU)

\* \*\*Debugger:\*\* ST-Link V2 (SWD)

\* \*\*Mobile App:\*\* \*Bluetooth RC Controller\* (Android) paired with HC-05

\* \*\*Hardware Tools (Optional):\*\* Altium Designer (PCBs), SolidWorks (3D CAD)



\### Build \& Flash

1\. Clone the repository:

&#x20;  ```bash

&#x20;  git clone \[https://github.com/TrungHieu188/hexapod\_robot.git](https://github.com/TrungHieu188/hexapod\_robot.git)

&#x20;  ```

2\. Open \*\*STM32CubeIDE\*\* → \*\*File → Open Projects from File System...\*\* → select the `HAL/` directory.

3\. Build the project (`Ctrl + B`) using `Debug` or `Release`.

4\. Connect ST-Link V2 to `SWDIO`/`SWCLK` (`PA13`/`PA14`) and flash (`F11`).

5\. Supply `12 V` to both boards, confirm all 6 `6.5 V` rail LEDs on the Power PCB and the `5 V` indicator on the Control PCB illuminate, wait `1.5 s` for neutral stance initialization, and connect via Bluetooth.



\---



\## Future Improvements



\- \[ ] Add \*\*Wave Gait\*\* and \*\*Ripple Gait\*\* patterns inside `Gait::setGait()` selectable at runtime.

\- \[ ] Implement SPI firmware driver for the \*\*PS2 wireless gamepad\*\* using the dedicated `ATTN/MOSI/MISO/SCK` header already routed on the Control PCB.

\- \[ ] Integrate a 6-DOF IMU (MPU-6050/BMI160) for active pitch/roll body stabilization on uneven terrain.

\- \[ ] Add 6-DOF body-pose control (body translation \& rotation while feet stay planted).



\---



\## License



This project is licensed under the MIT License. See the `LICENSE` file for details.

