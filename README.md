# DAC_SH_3072e Driver Board v1.2.8 — STM32CubeIDE Firmware

This repository contains the **STM32CubeIDE** firmware project for the **DAC_SH_3072e Driver Board (Hardware Version 1.2.8)**.  
The firmware drives a 3072-pixel DAC/S&H analog front-end through an FMC-style parallel interface and coordinates USB-C PD power, system power sequencing, and real-time pixel streaming.
---

## Project Scope
- Target: **DAC_SH_3072e Driver Board v1.2.8**
- IDE: **STM32CubeIDE**
- Codegen: **STM32CubeMX (.ioc)**
- Core feature: **time-critical pixel voltage streaming** to a **3072-pixel** array using a ping-pong S/H scheme (L/H regions), with strict timing windows.
---

## Repository Layout
The firmware follows a layered structure to keep CubeMX auto-generated code stable and isolate application logic.
  - USR/
	- BSP/
		- Inc/            # Board Support Package public headers
		- Src/            # BSP implementations (HAL backend, fast GPIO paths, FMC/DACSH primitives)
	- APP/
		- Inc/            # Application public headers (state machine, services)
		- Src/            # Application logic (system FSM, services, DACSH engine, tables)
	- PIX/	
		- Inc/            # pixel pubilc headers
		- Src/            # pixel mapping and voltage table (active/staging, commit)	
	- USB/	
		- Inc/            # USB V1.1 protocol pubilc headers
		- Src/            # USB Simple V1.1 protocol, framing + commands		
### Layer Responsibilities
- **CubeMX Generated Layer (`Appli/Core/Inc`, `Appli/Core/Src`)**
  - Peripheral initialization (GPIO, FMC, TIM, I2C, USB, etc.)
  - IRQ handlers and HAL IRQ entry points
  - Must remain stable to allow safe regeneration from `.ioc`
- **BSP Layer (`Appli/Core/USR/BSP`)**
  - Board pin mapping and hardware abstraction
  - Low-level drivers (PD GPIO/I2C wrappers, FMC write primitives)
  - **Fast paths** for timing-critical signals (e.g., BSRR/DWT-based toggling)
- **APP Layer (`Appli/Core/USR/APP`)**
  - System behavior: state machine, services, policy logic
  - Pixel streaming engine (step-run state machine)
  - Pixel baseline tables and future pixel mapping/remap tables
- **PIX Layer (`Appli/Core/USR/PIX`)**  
  - pixel mapping and voltage table (active/staging, commit)
- **USB Layer (`Appli/Core/USR/USB`)**  
  - USB Simple V1.1 protocol framing + commands
  - Protocol detail:  See `Docs/USB_Protocol_Simple_V1_1.md` 
	- Transport: USB CDC byte stream
	- Frame: SOF(0x55AA) + VER + CMD + SEQ + LEN + PAYLOAD + CRC16/CCITT-FALSE
	- Commands:
		- 0x10 SET_PIXELS_BY_ADDR16: [addr_u16][volt_u16] repeated
		- 0x12 SET_PIXELS_BY_INDEX : [index_u16][volt_u16] repeated
		- 0x30 GET_MAP_INFO        : mapping CRC/version
	- Address encoding: addr12 = (dacsel<<9) | muxword (low 12 bits)
---
  - Analog power ramp-up is gated by a user confirmation state (`SYS_ANALOG_CONFIRM`) before `SYS_ANALOG_PWR_UP`.

## Coding Rules / Hard Constraints
To keep the project maintainable and deterministic, the following rules apply.
### 1) Immutable Baselines
- The CubeMX configuration file (`.ioc`) is treated as the **baseline** for generated code.
- Regenerate only when required, and keep changes traceable (versioned baselines if needed).
### 2) Do Not Edit CubeMX Generated Files (Except USER CODE Regions)
- CubeMX output must not be modified directly.
- If an update is unavoidable:
  - Only edit within `/* USER CODE BEGIN */ ... /* USER CODE END */` blocks
  - Prefer adding new code in `USR/` instead of modifying generated code
### 3) All New/Changed Logic Lives in `USR/`
- New modules and all feature work must be implemented under:
  - `Appli/Core/USR/BSP`
  - `Appli/Core/USR/APP`
### 4) APP Must Not Access Hardware Directly
- **No direct HAL/GPIO/FMC calls from APP modules.**
- APP can only use the **BSP APIs** to interact with hardware.
### 5) BSP Owns the HAL Boundary
- BSP may call HAL as the backend.
- Time-critical control paths should use `bsp_fast` (BSRR + DWT) when required.
---

## Pixel Streaming Notes (High-Level)
The firmware streams pixel voltages using a time-sensitive ping-pong S/H architecture:
- The pixel array is partitioned into **L** and **H** regions (mutually exclusive charge windows).
- Address and region selection are latched through a muxword written via FMC.
- Each region uses DG4051 S/H channels (X0..X7, 220pF), with **multiple DAC groups** updated sequentially.
- After programming X0..X7, a short **charge window** is opened (L or H) to transfer charge to the pixel 1nF capacitors.
- Polarity is periodically toggled (positive / negative phase) and the process repeats continuously.
> Timing is critical. Avoid adding blocking operations (I2C/USB transfers, long loops, printf, etc.) inside the pixel streaming path.
---

## Pixel Baseline Table Format
`pixel_table_3072.c` stores the **baseline pixel voltages in millivolts (mV)**.
- Type: `const uint16_t`, Flash-resident baseline table
- Range: `0u` to `10000u` (mV), where `10000u` represents **10.000 V**
- Grouping: 48 pixels per block, 96 pixels per PIX_GROUP (L48 + H48), with comments showing the associated muxword.
- At runtime, the firmware converts each mV value into a **12-bit DAC code** (`0x000` to `0xFFF`) using a nominal linear mapping (placeholder until the final analog gain / calibration is fixed). The converted 12-bit codes are written to the DAC/S&H engine.
- Note: The mVcode conversion is a nominal mapping used for bring-up and validation. Final scaling and offset will be updated once the analog path calibration is finalized.
---

## Hardware Project
### Altium Palteform: 
- https://carillon-technologies.365.altium.com/designs/D38C25CA-3C50-4636-B327-7FF6A9944F08?variant=[No+Variations]&activeView=3D&location=[1,87.12,42.16,52.6]#design
---

## How to Build
1. Open the project in **STM32CubeIDE**.
2. Ensure the correct toolchain and STM32Cube firmware packages are installed.
3. Build the `Appli` target.
---

## Notes for Contributors
- Keep CubeMX regeneration safe: avoid manual edits in generated files.
- Prefer small, reviewable changes in `USR/`.
- For any timing-related changes, verify on hardware with a scope/logic analyzer.
---

## License
Carillon Technologies Copyright 2026
---


