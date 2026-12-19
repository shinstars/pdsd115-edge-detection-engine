# Edge Detection Engine — Ultra-Low AT-Cost ASIC Architecture

**Process:** TSMC 130 nm (`slow.db`) · **Clock:** `1.05 ns` (`0.00 MET`) · **AT Cost:** `27.46×` Better (`-96.36%`) · **MAX-SDF GLS:** `9/9 PASS` (`0` Warnings) · **License:** [MIT](LICENSE)

> **NSYSU EE PDSD115-1 Final Project — Group 1 (`嗚嗚好累傻分摩`)**  
> **Authors:** [Jhen-Kai Lin (林楨凱, Team Leader)](https://github.com/shinstars), [Ren-Ci Jiang (江仁麒)](https://github.com/RC-C-crazy), [Hong-Sheng Li (李泓昇)](https://github.com/kuromo0364)

A streaming 128×128 RGB-to-Sobel hardware accelerator (`edge_detection_engine`) supporting selectable **3×3 Mean** (`mode=0`) and **3×3 Median** (`mode=1`) denoising. Across 6 architectural generations, we reduced the Area-Time (AT) Cost by **27.46× (-96.36%)** over the initial baseline while passing **100% MAX-SDF Gate-Level Simulation** with zero timing violations and **98.21% IMC code coverage**.

---

## Quick Links

- **Public Final Report (PDF, 19 pages):** [`raw/reports/PDSD115_Group1_Final_Report_Public.pdf`](raw/reports/PDSD115_Group1_Final_Report_Public.pdf)
- **Interactive Web Report (GitHub Pages v1):** [https://shinstars.github.io/pdsd115-edge-detection-engine/](https://shinstars.github.io/pdsd115-edge-detection-engine/)
- **Mainline RTL (`v6.9_icg6` @ 1.05 ns):** [`raw/rtl/v6p9_icg6_mainline/edge_detection_engine.v`](raw/rtl/v6p9_icg6_mainline/edge_detection_engine.v)
- **Pure-DFF Backup RTL (`v6.2_dff` @ 0.98 ns):** [`raw/rtl/v6p2_dff_backup/edge_detection_engine.v`](raw/rtl/v6p2_dff_backup/edge_detection_engine.v)
- **Presentation Slides:** [Proposal Deck (6-min)](raw/slides/PDSD115_Proposal_6min_Deck.pdf) · [Progress Deck (11 Slides)](raw/slides/PDSD115_Progress_11Slides.pdf)

---

## Key Results

All metrics are measured on TSMC 130 nm (`slow.db`, worst-case corner) using Design Compiler under locked synthesis constraints and verified with MAX-SDF Gate-Level Simulation across all 4 official patterns (`66,672` cycles) plus 5 custom corner-case stress tests.

| Design Milestone | Architecture Summary | Clock (ns) | Total Area (µm²) | Power (mW) | Total Cycles | AT Cost (`Area × T × Cycles`) | Improvement vs. Baseline |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Baseline (`v0.8`)** | 3-stage naive RTL, DFF line buffers | 4.00 | 1,034,768 | — | 66,676 | `2.760 × 10¹¹` | 1.00× |
| **Mid-Gen (`v5.0`)** | 1-GHz DFF pipeline, MSB-first arithmetic | 1.00 | 161,511 | 147.82 | 66,668 | `1.077 × 10¹⁰` | 25.63× (-96.10%) |
| **Backup (`v6.2_dff`)** | Pure-DFF (`0` latches), shared counter & LSB Horner/Octal | **0.98** | 155,248 | 127.70 | 66,672 | `1.0144 × 10¹⁰` | 27.20× (-96.32%) |
| **Mainline (`v6.9_icg6`)** | **Two-Phase Ping-Pong 24×12 Latch LB + `TLATNCAX6` ICG** | **1.05** | **143,530** | **47.61** | **66,672** | **`1.0048 × 10¹⁰`** | **27.46× (-96.36%)** |

### Why `v6.9_icg6` Wins
- **-67.8% Dynamic Power vs. `v5.0` (-62.7% vs. `v6.2_dff`)**: Replacing 4,608 continuously clocked DFFs in the two 128-pixel line buffers with **4,608 gated latches** driven by **96 dedicated `TLATNCAX6` ICG cells** cuts total power from `127.70 mW` down to `47.61 mW`.
- **Zero-Violation Latch Timing**: A **Ping-Pong input staging (`d1_ev` / `d1_od`)** holds every incoming pixel static for **2 full clock cycles**, while a **24-lane × 12-stage** staggered two-phase schedule guarantees a full **1.0 T hold margin** between adjacent latch pairs.
- **Exact Multiplier-Free Arithmetic**:
  - **Grayscale (`0.299R + 0.587G + 0.114B`)**: LSB-first Horner shift-add (`≤ 6` logic layers, bit-exact across all `16,777,216` RGB combinations).
  - **Mean Filter (`/ 9`)**: Exact octal casting-out-nines (`57·d₃ + 7·d₂ + d₁`) eliminating wide dividers/multipliers.
  - **Median Filter (3×3)**: 3-column pre-sorting network with shared comparators (`F1–F4`), cutting 19-comparator latency down to a compact streaming pipeline.

---

## Verification Highlights

- **Official RTL & MAX-SDF GLS**: `4 / 4` patterns PASS (`66,672` cycles, **0 timing violations**).
- **Custom Corner-Case RTL & MAX-SDF GLS** ([`tb_extra.v`](raw/verification/tb_extra.v) · [`tb_extra_post.v`](raw/verification/tb_extra_post.v)): `5 / 5` stress tests PASS (All-Zero, All-White, 1 px Checkerboard, Step Edge + Salt-and-Pepper Spikes, Mid-Frame Reset recovery) with **0 X/Z or protocol errors**.
- **Independent Python Golden Model** ([`golden_model.py`](raw/verification/golden_model.py)): Exhaustive bit-exact verification of grayscale (`16.77M` inputs) and averaging (`449M` combinations).
- **Automated Latch & ICG Policy Audit** ([`audit_latch_policy.py`](raw/verification/audit_latch_policy.py)): Verifies `4,608` latches, `96 × TLATNCAX6` ICG cells, `8 × CLKINVX8` clock inverters, and zero combinational clock-gating violations.
- **Static & Coverage Sign-off**: SpyGlass RTL Lint (`0` Errors, `0` W528, `288` justified waivers, `1` benign W415a); Cadence IMC Coverage (**98.21%** overall, **100%** on `u_lb1` and `u_lb2`, **99.12%** toggle).

---

## Repository Structure

```text
.
├── README.md                                  # Project overview & benchmark summary
├── LICENSE                                    # MIT License (Group 1 original work only)
├── docs/                                      # GitHub Pages root (v1 web report)
│   ├── index.html                             # Sanitized public web report (HTML/SVG)
│   ├── PDSD115_Group1_Final_Report_Public.pdf # Sanitized 19-page public report PDF
│   └── screenshots/                           # 12 sanitized EDA / waveform screenshots
└── raw/                                       # Clean original sources & deliverables
    ├── rtl/
    │   ├── v6p9_icg6_mainline/
    │   │   └── edge_detection_engine.v        # Mainline 1.05 ns ICG-latch RTL
    │   └── v6p2_dff_backup/
    │       └── edge_detection_engine.v        # Backup 0.98 ns Pure-DFF RTL
    ├── verification/
    │   ├── golden_model.py                    # Independent Python reference model
    │   ├── audit_latch_policy.py              # Netlist latch / ICG compliance auditor
    │   ├── tb_extra.v                         # Custom RTL corner-case testbench
    │   └── tb_extra_post.v                    # Custom MAX-SDF GLS corner-case testbench
    ├── reports/
    │   └── PDSD115_Group1_Final_Report_Public.pdf
    └── slides/
        ├── PDSD115_Proposal_6min_Deck.pdf
        └── PDSD115_Progress_11Slides.pdf
```

---

## Academic Integrity & Proprietary Asset Exclusion

To comply with foundry NDA terms and course academic integrity policies, the following files are **intentionally excluded** from this public repository:
- **Foundry PDK & Gate-Level Netlists**: `tsmc13*.v`, `slow.db`, `.ddc`, `.sdf`, and synthesized `*_syn.v` netlists.
- **Course-Locked Files**: Official `DC_syn.tcl`, `.sdc` timing constraints, official `tb.v`, official testbench `pattern/` vectors, and course rubric/assignment materials.
- **Personal / Infrastructure Details**: Workstation hostnames, user accounts, absolute lab paths, and signed submission forms have been sanitized or removed.

Standalone RTL simulation of `v6.9_icg6` works out-of-the-box using the built-in behavioral ICG models guarded by `` `ifndef SYNTHESIS `` at the bottom of `edge_detection_engine.v`.
