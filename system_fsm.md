# System FSM Detailed Description (DAC_SH_3072e v1.2.8)

Appli Module:
- FSM: `Appli/Core/USR/APP/Src/sys_fsm.c`
- Indicators: `Appli/Core/USR/APP/Src/indicator.c` (`IND_Tick100us()`)

Tick:
- `SYS_Fsm_Tick1ms()` runs at 1 ms.
- `IND_Tick100us(dt)` runs at 100 us step (dt in us).

This document describes:
- State name and purpose
- Entry actions (from `enter()`)
- Tick actions (from `SYS_Fsm_Tick1ms()`)
- Entry / exit conditions
- Possible predecessor / successor states
- Single LED and RGB behavior (from `IND_Tick100us()`)

---

## 1) Global Rules and Behaviors

### 1.1 Single LED rule (Single_LED)
Single LED is driven by `digital_ok` and fault modes:

| Condition | Single LED |
|---|---|
| `!digital_ok` | OFF |
| `SYS_DEGRADED_ANALOG_FAULT` and `digital_ok` | 1 Hz heartbeat (blink) |
| `SYS_FAULT_LATCH` | OFF |
| otherwise (digital OK, not fault-latch) | ON |

Heartbeat waveform:
- `blink(t, 1000, 9000)` => 1 Hz with 10% duty (short ON pulse)

### 1.2 RGB rule (RGB)
RGB is a pure mapping of `s.sys` (system state) with a few conditional patterns:
- `SYS_DIGITAL_ONLY_READY`: cyan solid when USB configured; otherwise cyan slow blink.

Blink function usage patterns:
- Slow blink: `blink(t, 2000, 8000)` => 1 Hz, 20% ON
- Fast blink: `blink(t, 2500, 2500)` => 2 Hz, 50% ON

### 1.3 PD / VBUS debounce policy
The FSM never transitions on raw pin edges. It requires stable levels (debounced):
- `pd_att_hi()` / `pd_att_lo()`
- `pd_vbus_hi()` / `pd_vbus_lo()`

Debounce history is reset on:
- `SYS_RESET`
- `SYS_WAIT_ATTACH`

### 1.4 PD read policy (determinism)
To keep FMC/DACSH streaming deterministic:
- `PD_UpdateAll(false)` is used for pin-only refresh.
- `PD_UpdateAll(true)` is used only once after `VBUS_PG` becomes stable-high (RDO sampling).

`rdo_sampled` is cleared only on new attach cycles:
- `SYS_RESET`
- `SYS_WAIT_ATTACH`

---

## 2) FSM Overview Table

> Abbreviations:
> - ATT = USB-C attach detect (debounced)
> - VBUS = VBUS_PG (debounced)
> - PD = STUSB4500 subsystem
> - AN3V = analog 3.3V/3V rail used for analog domain
> - DACSH = time-critical DAC+S/H streaming engine

## FSM Summary (Compact)

### Table A — Overview
| State | Purpose | Successor(s) | RGB | Single LED |
|---|---|---|---|---|
| SYS_RESET | Safe baseline | SYS_WAIT_3V3 | OFF | OFF (until digital_ok) |
| SYS_WAIT_3V3 | wait digital rails | SYS_PD_BOOT / SYS_FAULT_LATCH | Blue slow blink | OFF if !digital_ok else ON |
| SYS_PD_BOOT | release PD reset & allow boot | SYS_PD_NVM_CHECK | Blue slow blink | ON |
| SYS_PD_NVM_CHECK | verify PD config | SYS_WAIT_ATTACH / SYS_PD_NVM_PROMPT | Purple slow blink | ON |
| SYS_PD_NVM_PROMPT | wait key decision | SYS_PD_NVM_PROGRAM / SYS_WAIT_ATTACH | Purple fast blink | ON |
| SYS_PD_NVM_PROGRAM | apply PD runtime | SYS_WAIT_ATTACH / SYS_FAULT_LATCH | Purple solid | ON |
| SYS_WAIT_ATTACH | wait attach | SYS_PD_STABILIZE | Yellow slow blink | ON |
| SYS_PD_STABILIZE | PD settle window | SYS_WAIT_VBUS / SYS_WAIT_ATTACH | Yellow slow blink | ON |
| SYS_WAIT_VBUS | wait VBUS_PG | SYS_DIGITAL_ONLY_READY / SYS_FAULT_LATCH / SYS_WAIT_ATTACH | Yellow fast blink | ON |
| SYS_DIGITAL_ONLY_READY | digital ready | SYS_WAIT_ATTACH | Cyan solid (usb_cfg) else cyan slow blink | ON |
| SYS_ANALOG_CONFIRM | user confirm before analog | SYS_ANALOG_PWR_UP / SYS_DIGITAL_ONLY_READY / SYS_WAIT_ATTACH | Cyan slow blink (confirm) | ON |
| SYS_ANALOG_PWR_UP | ramp analog | SYS_ANALOG_STABILIZE / SYS_DEGRADED_ANALOG_FAULT / SYS_WAIT_ATTACH | White slow blink | ON |
| SYS_ANALOG_STABILIZE | analog settle | SYS_ANALOG_ON_READY / SYS_WAIT_ATTACH | White slow blink | ON |
| SYS_ANALOG_ON_READY | analog on, DACSH enabled | SYS_WAIT_ATTACH / SYS_DEGRADED_ANALOG_FAULT | Green solid | ON |
| SYS_ANALOG_PWR_DOWN | shutdown analog | SYS_DIGITAL_ONLY_READY | White fast blink | ON |
| SYS_DEGRADED_ANALOG_FAULT | digital alive, analog off | SYS_FAULT_LATCH (if digital fails) | Red slow blink | 1Hz heartbeat |
| SYS_FAULT_LATCH | fault latched | SYS_RESET (long key) | Red fast blink | OFF |

### Table B — Actions and Exit Conditions
| State | Entry Actions | Tick Actions | Exit Conditions |
|---|---|---|---|
| SYS_RESET | DACSH off; Power_OffAll; USB off; PD resets asserted; `rdo_sampled=false`; `pd_db_reset()` | wait 10ms | t>=10ms |
| SYS_WAIT_3V3 | — | if `digital_ok()`→boot PD; else timeout | `digital_ok()` / t>=500ms |
| SYS_PD_BOOT | deassert both PD resets | wait 30ms | t>=30ms |
| SYS_PD_NVM_CHECK | — | `PdCfg_CheckAll()` | match / mismatch |
| SYS_PD_NVM_PROMPT | — | wait key | key action |
| SYS_PD_NVM_PROGRAM | — | require both detached; apply config | apply OK / fail |
| SYS_WAIT_ATTACH | `rdo_sampled=false`; `pd_db_reset()` | `PD_UpdateAll(false)` + debounce; choose port | p1_att || p2_att |
| SYS_PD_STABILIZE | — | pin refresh; detach switch; wait | detach / t>=500ms |
| SYS_WAIT_VBUS | — | pin refresh; one-shot RDO; port fallback | vbus_hi / detach / timeout |
| SYS_DIGITAL_ONLY_READY | — | monitor attach/vbus/digital_ok | drop → power off |
| SYS_ANALOG_CONFIRM | — | monitor digital_ok + attach/vbus; timeout 5s back to digital-only | short key→PWR_UP; long key/timeout→digital-only; detach→WAIT_ATTACH |
| SYS_ANALOG_PWR_UP | — | enable AN3V once; wait AN3V_OK; enable ±12V + DAC mux | AN3V_OK / t>=500ms / drop |
| SYS_ANALOG_STABILIZE | — | wait `ANALOG_STABILIZE_MS` | t>=ANALOG_STABILIZE_MS |
| SYS_ANALOG_ON_READY | DACSH enable | monitor attach/vbus; monitor AN3V good | drop / AN3V drop |
| SYS_ANALOG_PWR_DOWN | DACSH off | power off; wait 50ms | t>=50ms |
| SYS_DEGRADED_ANALOG_FAULT | DACSH off | monitor digital_ok | digital bad |
| SYS_FAULT_LATCH | DACSH off | wait long key | key long |

---

## 3) Detailed State Descriptions

### SYS_RESET
**Intent**
- Force system into a safe baseline.

**Entry actions (enter())**
- `f->warn = NONE; f->fault = NONE;`
- Defaults: `active_pd=PORT1`, `usb_path=A`
- `DACSH_SetEnable(false)`
- `Power_OffAll()`
- `UsbData_Apply(A, false)`
- Hold PD controllers in reset (RST active-high):
  - `BSP_PD_Reset(PORT1, true)`
  - `BSP_PD_Reset(PORT2, true)`
- Start clean detection:
  - `f->rdo_sampled=false`
  - `pd_db_reset(f)`

**Exit**
- After 10 ms → `SYS_WAIT_3V3`

**Indicators**
- RGB: OFF
- Single LED: depends on `digital_ok` (normally OFF at reset)

**Possible transitions**
- Prev: any (on reset event)
- Next: SYS_WAIT_3V3

---

### SYS_WAIT_3V3
**Intent**
- Wait until `digital_ok()` is true.

**Tick actions**
- If `digital_ok()` → `SYS_PD_BOOT`
- Else if `t_in_ms >= 500` → `fault(F_PWR_3V3_TIMEOUT)`

**Indicators**
- RGB: Blue slow blink
- Single LED: OFF if digital not OK, ON once digital OK

**Prev / Next**
- Prev: SYS_RESET
- Next: SYS_PD_BOOT or SYS_FAULT_LATCH

---

### SYS_PD_BOOT
**Intent**
- Release both STUSB4500 from reset and allow internal boot.

**Entry actions**
- `BSP_PD_Reset(PORT1, false)`
- `BSP_PD_Reset(PORT2, false)`

**Exit**
- After 30 ms → `SYS_PD_NVM_CHECK`

**Indicators**
- RGB: Blue slow blink
- Single LED: ON (assuming digital_ok is true)

**Prev / Next**
- Prev: SYS_WAIT_3V3
- Next: SYS_PD_NVM_CHECK

---

### SYS_PD_NVM_CHECK
**Intent**
- Validate PD configuration consistency for both ports.

**Tick actions**
- `PdCfg_CheckAll(&m1,&m2)`
- If both match → `SYS_WAIT_ATTACH`
- Else:
  - `f->warn = SYS_WARN_PD_CFG_MISMATCH`
  - → `SYS_PD_NVM_PROMPT`

**Indicators**
- RGB: Purple slow blink
- Single LED: ON

**Prev / Next**
- Prev: SYS_PD_BOOT
- Next: SYS_WAIT_ATTACH or SYS_PD_NVM_PROMPT

---

### SYS_PD_NVM_PROMPT
**Intent**
- Wait for key input to decide whether to program PD NVM/runtime config.

**Tick actions**
- No internal action (key handled externally).

**Indicators**
- RGB: Purple fast blink
- Single LED: ON

**Prev / Next**
- Prev: SYS_PD_NVM_CHECK
- Next: SYS_PD_NVM_PROGRAM or SYS_WAIT_ATTACH (by external event)

---

### SYS_PD_NVM_PROGRAM
**Intent**
- Apply runtime PD configuration safely.

**Tick actions**
- Read both ports status:
  - If either attached → stay here (requires both detached)
- Apply: `PdCfg_ApplyRuntimeAll()`
  - OK → `SYS_WAIT_ATTACH`
  - Fail → `fault(F_PD_CFG_APPLY_FAIL)`

**Indicators**
- RGB: Purple solid
- Single LED: ON

**Prev / Next**
- Prev: SYS_PD_NVM_PROMPT
- Next: SYS_WAIT_ATTACH or SYS_FAULT_LATCH

---

### SYS_WAIT_ATTACH
**Intent**
- Wait for cable attach on either port with stable-high debounce.

**Entry actions**
- `f->rdo_sampled=false`
- `pd_db_reset(f)`

**Tick actions**
- `PD_UpdateAll(false)`
- `pd_db_update(f)`
- If PORT1 attached stable-high OR PORT2 attached stable-high:
  - choose `active_pd` (PORT1 has priority if both)
  - → `SYS_PD_STABILIZE`

**Indicators**
- RGB: Yellow slow blink
- Single LED: ON

**Prev / Next**
- Prev: SYS_PD_NVM_CHECK / SYS_PD_NVM_PROGRAM / detach fallback states
- Next: SYS_PD_STABILIZE

---

### SYS_PD_STABILIZE
**Intent**
- Provide a fixed negotiation window after attach (~500ms).
- Avoid reading RDO during transient negotiation.

**Tick actions**
- `PD_UpdateAll(false)` + debounce update
- If active port detached:
  - if other port attached stable-high → switch `active_pd` and re-enter SYS_PD_STABILIZE
  - else → `SYS_WAIT_ATTACH`
- If `t_in_ms >= 500` → `SYS_WAIT_VBUS`

**Indicators**
- RGB: Yellow slow blink
- Single LED: ON

**Prev / Next**
- Prev: SYS_WAIT_ATTACH
- Next: SYS_WAIT_VBUS or SYS_WAIT_ATTACH (detach)

---

### SYS_WAIT_VBUS
**Intent**
- Wait stable VBUS_PG (debounced) on active port.
- If VBUS appears, sample RDO once and then proceed.

**Tick actions**
- `PD_UpdateAll(false)` + debounce update
- Dual-port fallback:
  - if active port has no stable VBUS but other port is attached AND has stable VBUS → switch and restart SYS_WAIT_VBUS
- If detach → `SYS_WAIT_ATTACH`
- If VBUS stable-high and `!rdo_sampled`:
  - `PD_UpdateAll(true)` (one-shot I2C)
  - `rdo_sampled=true`
- If VBUS stable-high:
  - set `usb_path` based on active port:
    - PORT2 -> USB_PATH_B; else USB_PATH_A
  - `UsbData_Apply(path, true)`
  - → `SYS_DIGITAL_ONLY_READY`
- If timeout: `t_in_ms >= PD_WAIT_VBUS_TIMEOUT_MS` → `fault(F_PD_VBUS_TIMEOUT)`

**Indicators**
- RGB: Yellow fast blink
- Single LED: ON

**Prev / Next**
- Prev: SYS_PD_STABILIZE
- Next: SYS_DIGITAL_ONLY_READY / SYS_WAIT_ATTACH / SYS_FAULT_LATCH

---

### SYS_DIGITAL_ONLY_READY
**Intent**
- Digital rail is OK; USB data path is connected.
- Analog domain is still OFF.

**Tick actions**
- If `!digital_ok()` → `fault(F_PWR_3V3_TIMEOUT)`
- Pin-only PD update + debounce update
- If detach or VBUS drop:
  - `Power_OffAll()`
  - `UsbData_Apply(usb_path, false)`
  - → `SYS_WAIT_ATTACH`

**Indicators**
- RGB:
  - USB configured (`s.usb_cfg`) -> Cyan solid (0,1,1)
  - else -> Cyan slow blink
- Single LED: ON

**Prev / Next**
- Prev: SYS_WAIT_VBUS
- Next: SYS_WAIT_ATTACH (on drop)

---


### SYS_ANALOG_CONFIRM
**Intent**: Gate analog power ramp-up behind an explicit user confirmation step.

- **Entry**: From `SYS_DIGITAL_ONLY_READY` on **KEY_LONG** (operator intent).
- **Tick actions**:
  - If `!digital_ok()` → `SYS_FAULT_LATCH` (same digital safety policy as other active states).
  - If active PD detaches or `VBUS_PG` drops → `Power_OffAll()` + `UsbData_Apply(false)` + `SYS_WAIT_ATTACH`.
  - Timeout: after **5000 ms** without confirmation → return to `SYS_DIGITAL_ONLY_READY`.
- **Exit**:
  - **KEY_SHORT** → `SYS_ANALOG_PWR_UP`
  - **KEY_LONG** → cancel → `SYS_DIGITAL_ONLY_READY`
- **Indicators**: Cyan slow blink (confirm).


### SYS_ANALOG_PWR_UP
**Intent**
- Enable AN3V and then bring up ±12V and DAC mux gate.

**Tick actions**
- Monitor detach/VBUS drop; abort cleanly to SYS_WAIT_ATTACH if drop
- Step0 (one-time):
  - `Power_AnalogApply(true)` (opens AN3V)
- Read `Power_ReadStatus()`:
  - If `pw.an3v_ok`:
    - `BSP_PWR_SetAn12v(true)`
    - `BSP_PWR_SetAp12v(true)`
    - `BSP_PWR_SetDacMux(true)`
    - → `SYS_ANALOG_STABILIZE`
  - Else if timeout 500ms:
    - `Power_OffAll()`
    - `f->fault = F_PWR_ANALOG_UP_FAIL`
    - → `SYS_DEGRADED_ANALOG_FAULT`

**Indicators**
- RGB: White slow blink
- Single LED: ON (heartbeat only in degraded)

**Prev / Next**
- Prev: typically SYS_DIGITAL_ONLY_READY (when analog is requested by application)
- Next: SYS_ANALOG_STABILIZE / SYS_DEGRADED_ANALOG_FAULT / SYS_WAIT_ATTACH

---

### SYS_ANALOG_STABILIZE
**Intent**
- Allow ±12V rails and op-amp output nodes to settle before enabling DACSH.

**Tick actions**
- Monitor digital_ok, attach, vbus; abort cleanly on drop
- Wait `ANALOG_STABILIZE_MS`
- Exit to `SYS_ANALOG_ON_READY`

**Indicators**
- RGB: White slow blink
- Single LED: ON

**Prev / Next**
- Prev: SYS_ANALOG_PWR_UP
- Next: SYS_ANALOG_ON_READY or SYS_WAIT_ATTACH (on drop)

---

### SYS_ANALOG_ON_READY
**Intent**
- Analog rails are on; enable time-critical DACSH streaming.

**Entry actions**
- `DACSH_SetEnable(true)`

**Tick actions**
- Monitor digital_ok, attach, vbus; abort cleanly on drop
- If `!BSP_PWR_An3vGood()`:
  - `Power_OffAll()`
  - `f->fault = F_PWR_ANALOG_DROP`
  - → `SYS_DEGRADED_ANALOG_FAULT`

**Indicators**
- RGB: Green solid
- Single LED: ON

**Prev / Next**
- Prev: SYS_ANALOG_STABILIZE
- Next: SYS_WAIT_ATTACH / SYS_DEGRADED_ANALOG_FAULT

---

### SYS_ANALOG_PWR_DOWN
**Intent**
- Controlled shutdown for analog domain.

**Entry actions**
- `DACSH_SetEnable(false)`

**Tick actions**
- `Power_OffAll()`
- wait 50 ms -> `SYS_DIGITAL_ONLY_READY`

**Indicators**
- RGB: White fast blink
- Single LED: ON

---

### SYS_DEGRADED_ANALOG_FAULT
**Intent**
- Keep digital system (and possibly USB) alive while forcing analog OFF.

**Entry actions**
- `DACSH_SetEnable(false)` (entry disables streaming)
- Transition path already calls `Power_OffAll()` in current implementation.

**Tick actions**
- If `!digital_ok()` -> `fault(F_PWR_3V3_TIMEOUT)`

**Indicators**
- RGB: Red slow blink
- Single LED: 1 Hz heartbeat (10% duty)

---

### SYS_FAULT_LATCH
**Intent**
- Latched fault. Wait for user long-key to reset.

**Entry actions**
- `DACSH_SetEnable(false)`

**Tick actions**
- No internal action; reset is handled by external key logic.

**Indicators**
- RGB: Red fast blink
- Single LED: OFF

---

## 4) State Transition Graph (Text Form)

Typical path (happy path):
SYS_RESET
 -> SYS_WAIT_3V3
 -> SYS_PD_BOOT
 -> SYS_PD_NVM_CHECK
 -> SYS_WAIT_ATTACH
 -> SYS_PD_STABILIZE
 -> SYS_WAIT_VBUS
 -> SYS_DIGITAL_ONLY_READY
 -> SYS_ANALOG_PWR_UP
 -> SYS_ANALOG_STABILIZE
 -> SYS_ANALOG_ON_READY

Detach / VBUS drop recovery:
(any state from SYS_PD_STABILIZE and beyond)
 -> SYS_WAIT_ATTACH (with Power_OffAll + USB path off as needed)

Degraded analog fault path:
SYS_ANALOG_PWR_UP timeout OR SYS_ANALOG_ON_READY AN3V drop
 -> SYS_DEGRADED_ANALOG_FAULT

Latched faults:
- 3V3 timeout
- PD config apply fail
- PD VBUS timeout
- etc.
 -> SYS_FAULT_LATCH

---

## 5) Notes for Debug and Maintenance

1) Recommended log fields on every state entry:
- `ms`, `prev_state`, `new_state`, `warn`, `fault`,
- `active_pd`, `usb_path`, `rdo_sampled`

2) When diagnosing PD behavior:
- Verify ATTACH stable-high timing in SYS_WAIT_ATTACH / SYS_PD_STABILIZE
- Verify VBUS_PG stable-high timing in SYS_WAIT_VBUS
- Confirm `PD_UpdateAll(true)` runs only once per attach cycle

3) Analog stability:
- `SYS_ANALOG_STABILIZE` provides deterministic settle window
- `SYS_ANALOG_ON_READY` enables DACSH only after the settle time

4) Single LED is a quick health indicator:
- ON: digital OK and not latched fault
- OFF: digital not OK OR latched fault
- heartbeat: degraded analog mode with digital alive

---

stateDiagram-v2
    direction LR

    [*] --> SYS_RESET

    %% Digital bring-up & PD/NVM
    SYS_RESET --> SYS_WAIT_3V3 : t>=10ms

    SYS_WAIT_3V3 --> SYS_PD_NVM_CHECK : digital_ok
    SYS_WAIT_3V3 --> SYS_FAULT_LATCH : t>=500ms / F_PWR_3V3_TIMEOUT

    SYS_PD_NVM_CHECK --> SYS_WAIT_ATTACH : PD match (both)
    SYS_PD_NVM_CHECK --> SYS_PD_NVM_PROMPT : mismatch && need_program
    SYS_PD_NVM_CHECK --> SYS_WAIT_ATTACH : mismatch && !need_program

    SYS_PD_NVM_PROMPT --> SYS_PD_NVM_PROGRAM : KEY_LONG (confirm write)
    SYS_PD_NVM_PROMPT --> SYS_WAIT_ATTACH : KEY_SHORT (skip)

    SYS_PD_NVM_PROGRAM --> SYS_WAIT_ATTACH : program ok (then PD reset)
    SYS_PD_NVM_PROGRAM --> SYS_FAULT_LATCH : program fail / F_PD_CFG_APPLY_FAIL

    %% Attach/VBUS selection
    SYS_WAIT_ATTACH --> SYS_WAIT_VBUS : p1_att || p2_att (select active_pd)
    SYS_WAIT_ATTACH --> SYS_WAIT_ATTACH : none attached (stay)

    SYS_WAIT_VBUS --> SYS_DIGITAL_ONLY_READY : vbus_pg (active_pd)
    SYS_WAIT_VBUS --> SYS_WAIT_ATTACH : detach (active_pd lost)
    SYS_WAIT_VBUS --> SYS_FAULT_LATCH : t>=3000ms / F_PD_VBUS_TIMEOUT

    %% Digital ready
    SYS_DIGITAL_ONLY_READY --> SYS_WAIT_ATTACH : detach or !vbus_pg
    SYS_DIGITAL_ONLY_READY --> SYS_FAULT_LATCH : !digital_ok / F_PWR_3V3_TIMEOUT

    SYS_DIGITAL_ONLY_READY --> SYS_ANALOG_CONFIRM : KEY_LONG

    %% Analog confirm + ramp-up
    SYS_ANALOG_CONFIRM --> SYS_ANALOG_PWR_UP : KEY_SHORT
    SYS_ANALOG_CONFIRM --> SYS_DIGITAL_ONLY_READY : KEY_LONG (cancel)
    SYS_ANALOG_CONFIRM --> SYS_DIGITAL_ONLY_READY : t>=5000ms (timeout)
    SYS_ANALOG_CONFIRM --> SYS_WAIT_ATTACH : detach or !vbus_pg
    SYS_ANALOG_CONFIRM --> SYS_FAULT_LATCH : !digital_ok / F_PWR_3V3_TIMEOUT

    SYS_ANALOG_PWR_UP --> SYS_ANALOG_ON_READY : an3v_ok (enable ±12V + DAC mux)
    SYS_ANALOG_PWR_UP --> SYS_DEGRADED_ANALOG_FAULT : t>=500ms / F_PWR_ANALOG_UP_FAIL
    SYS_ANALOG_PWR_UP --> SYS_WAIT_ATTACH : detach or !vbus_pg

    %% Analog on / streaming
    SYS_ANALOG_ON_READY --> SYS_ANALOG_PWR_DOWN : KEY_ANY (>=0.5s)
    SYS_ANALOG_ON_READY --> SYS_WAIT_ATTACH : detach or !vbus_pg
    SYS_ANALOG_ON_READY --> SYS_DEGRADED_ANALOG_FAULT : !AN3V_OK / F_PWR_ANALOG_DROP
    SYS_ANALOG_ON_READY --> SYS_FAULT_LATCH : !digital_ok / F_PWR_3V3_TIMEOUT

    SYS_ANALOG_PWR_DOWN --> SYS_DIGITAL_ONLY_READY : t>=50ms

    %% Degraded + fault latch
    SYS_DEGRADED_ANALOG_FAULT --> SYS_FAULT_LATCH : !digital_ok / F_PWR_3V3_TIMEOUT
    SYS_DEGRADED_ANALOG_FAULT --> SYS_WAIT_ATTACH : detach or !vbus_pg

    SYS_FAULT_LATCH --> SYS_RESET : KEY_LONG (>=2s reset)

