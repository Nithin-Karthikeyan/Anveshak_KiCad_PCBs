# Team Anveshak PCB Repository

Centralized repository for all KiCad PCB schematics, board layouts, simulation data, and manufacturing outputs.

## Setup & Project Creation (Linux CLI)

Git tracks files based on the branch checked out locally on disk. KiCad directly reads/writes local files, so creating a branch via Git automatically scopes your KiCad files to that branch.

### 1. Clone & Switch Branch

```bash
# Clone the repository (if not already cloned)
git clone <repo-url>
cd <repo-folder>

# Ensure main is clean and up to date
git switch main
git pull origin main

# Create and switch to your PCB project branch
git switch -c <branch-name>
```

### 2. Create Project Directory

```bash
# Create and enter your PCB folder
mkdir -p <project-name>
cd <project-name>
```

### 3. Initialize KiCad Files

Generate the base project files directly:

```bash
touch <project-name>.kicad_pro <project-name>.kicad_sch <project-name>.kicad_pcb
```

Alternatively, open KiCad from the CLI:

```bash
kicad & # Ampersand opens kicad process in terminal's background
```
Go to **File -> New Project**, browse to `<repo-folder>/<project-name>/`, and save.

### 4. Commit and Push

```bash
# Return to the repo root
git status
git add <project-name>
git commit -m "feat(<subsystem>): initialize <project-name> KiCad project"
git push -u origin <branch-name>
```

---

## Workflow Guidelines

* **One Branch per Board:** Never commit directly to `main`. Create an isolated PCB branch for each specific PCB project (e.g., `PCB/can-module`, `PCB/Lunabotics-26-PDB`). For features in the same PCB, if needed create a new branch like so `feature/can-module/sn65`. A feature could be anything from adding new components to improving routing or adding silkscreen.
* **Root Project Folders:** Place every board project directly in the repository root folder.
* **Organized Subfolders:** Keep all manufacturing outputs and simulation files strictly inside dedicated subfolders within the project folder.
* **Pull Requests:** Merge into `main` only after design rule checks (DRC), peer review, and revision sign-off.



## Standard Project Directory Structure

Every PCB project must adhere to this folder layout (example shown for `CAN_Module`):

```text
CAN_Module/
├── CAN_Module.kicad_pro
├── CAN_Module.kicad_sch
├── CAN_Module.kicad_pcb
├── fabrication outputs/      # Gerbers, drill files, ODB++, BOM, pick-and-place
└── SIwave/                   # SIwave analysis, impedance, & simulation outputs
```

## License

Copyright © 2026 Team Anveshak, IIT Madras.

The hardware designs in this repository are licensed under the
[CERN Open Hardware Licence Version 2 – Strongly Reciprocal (CERN-OHL-S v2)](LICENSE).

SPDX-License-Identifier: CERN-OHL-S-2.0

If you distribute modified versions of these designs, or products made from them,
you must release the modified design files under CERN-OHL-S v2 and retain all
copyright and licence notices.

Source location: https://github.com/TeamAnveshak/Anveshak-Kicad-PCBs
