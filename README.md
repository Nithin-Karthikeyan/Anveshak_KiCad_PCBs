# Team Anveshak PCB Repository

Centralized repository for all Team Anveshak KiCad PCB schematics, board layouts, fabrication outputs, and simulation data.

> **Shared Libraries:** All custom symbols, footprints, and 3D models live in [`Anveshak-Kicad-Libraries`](https://github.com/TeamAnveshak/Anveshak-Kicad-Libraries). **Do not** store `.kicad_sym`, `.kicad_mod`, `.step`/`.stp`, `fp-lib-table`, or `sym-lib-table` files inside PCB project folders.

---

## Repository Contents

| Project Folder | Description |
|---|---|
| `CAN_Module/` | CAN transceiver plug-in module |
| `Integrator/` | ESP32-based integrator board |
| `GD_test_itr_3/` | Gate driver test board (iteration 3) |
| `PSDB_Board/` | Power Supply & Distribution Board |
| `STM32DevBoard/` | STM32F4 development board |

---

## Standard Project Directory Structure

Every PCB project must live **directly at the repository root** (no nested wrapper folders like `Board/Board/`) with **no spaces** in folder or file names, and matching project filenames (`<Project_Name>.kicad_{pro,sch,pcb}`):

```text
<Project_Name>/
├── <Project_Name>.kicad_pro
├── <Project_Name>.kicad_sch
├── <Project_Name>.kicad_pcb
├── <Project_Name>.kicad_dru     # Optional custom design rules
├── fabrication_outputs/
│   ├── gerbers/                 # Gerbers (.gtl, .gbl, ...), drill files (.drl), .gbrjob, gerber zip
│   └── bom/                     # BOM CSV, interactive BOM (ibom.html), pick-and-place CSV
├── assets/                      # Optional silkscreen logos or reference images
└── SIwave/                      # Optional SIwave / simulation outputs
```

### Rules
- **One Branch per Board / Task:** Never commit directly to `main`. Use branches like `PCB/<board-name>`, `feature/<board>/<change>`, or `chore/<task>`.
- **No Local Libraries:** Add custom parts to `Anveshak-Kicad-Libraries` using `<COMPNAME>_sch`, `<COMPNAME>_pcb`, and `<COMPNAME>_3d`, then reference them via `Anveshak_Symbols` and `Anveshak_Footprints`.
- **No Backups or Temp Files:** Never commit `*-backups/`, `_restore_backup_*/`, `*.kicad_prl`, `*.lck`, `.xdp-*`, or `.DS_Store` (these are ignored in `.gitignore`).
- **Pull Requests:** Merge into `main` only after ERC/DRC passes and peer review.

---

## Setup & Project Creation (Linux CLI)

### 1. Clone & Switch Branch
```bash
git clone git@github.com:TeamAnveshak/Anveshak-Kicad-PCBs.git
cd Anveshak-Kicad-PCBs

git switch main
git pull origin main
git switch -c PCB/<project-name>
```

### 2. Create Project Directory
```bash
mkdir -p <Project_Name>/fabrication_outputs/gerbers <Project_Name>/fabrication_outputs/bom
```
Open KiCad, go to **File → New Project**, and save inside `<repo-root>/<Project_Name>/<Project_Name>.kicad_pro`.

### 3. Commit & Push
```bash
git status
git add <Project_Name>
git commit -m "feat(<subsystem>): initialize <Project_Name> KiCad project"
git push -u origin PCB/<project-name>
```

---

## License

Copyright © 2026 Team Anveshak, IIT Madras.

The hardware designs in this repository are licensed under the
[CERN Open Hardware Licence Version 2 – Strongly Reciprocal (CERN-OHL-S v2)](LICENSE).

SPDX-License-Identifier: CERN-OHL-S-2.0

If you distribute modified versions of these designs, or products made from them,
you must release the modified design files under CERN-OHL-S v2 and retain all
copyright and licence notices.

Source location: https://github.com/TeamAnveshak/Anveshak-Kicad-PCBs
