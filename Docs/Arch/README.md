# Software Architecture — BldcMtrDrv

This section presents the three synchronized architectural views of **BldcMtrDrv**, rendered offline via `Tools/ArchRender/render_arch.cmd` from the Mermaid sources in `Docs/Arch/`.

- For revision history and code-to-diagram alignment notes, see [Architecture Changelog](architecture_changelog.md).

---

## 1. Static Layered Architecture

Planar bus-routed view of the AUTOSAR Application layer (`App/`), Runtime Environment (`Rte/`), Periodic OS Scheduler (`Os/`), Complex Device Driver (`CplxDrv/BldcMtrDrv/`), pluggable Gate Drivers, BSPs, and MCU BSW ports.

- [Open interactive pan/zoom viewer (`static_architecture.html`)](static_architecture.html)

![Static Architecture](static_architecture.png)

---

## 2. Dynamic Real-Time Architecture

End-to-end runtime sequence covering boot initialization (`Rte_Start`, synchronous TLE956x init), sensorless startup (`STANDSTILL → IPD → [ALIGN] → OPEN_LOOP → RUNNING`), hard real-time closed-loop BEMF ZC commutation, and periodic OS/RTE scheduling (`50 µs` fast step + async SPI drain, `1 ms` FSM, `5 ms` Q15 speed PI, `10 ms` TLE956x cyclic).

- [Open interactive viewer (`dynamic_architecture.html`)](dynamic_architecture.html)

![Dynamic Architecture](dynamic_architecture.png)

---

## 3. Portability & Migration Map

Color-coded hardware-coupling guide showing which folders copy as-is (Green), tune (Amber), swap for a new SBC (Blue), rewrite for a new MCU/PCB (Red), or remain optional for host SIL/CI (Slate).

- [Open interactive pan/zoom viewer (`portability_map.html`)](portability_map.html)

![Portability Map](portability_map.png)
