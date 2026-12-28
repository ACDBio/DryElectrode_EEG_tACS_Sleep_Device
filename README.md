# DryElectrode_EEG_tACS_Sleep_Device

> **⚠️ Work in Progress — Not Ready for Production or General Use**
>
> This project is currently **under active development** and is **not finished**. Hardware revisions, firmware, documentation, and companion apps are still evolving. Files are published as an open research prototype only.

A **1-channel dry-electrode EEG** (active electrodes + Driven Right Leg circuit) and **adjustable-frequency tACS** research device designed for sleep logging and closed-loop workflows.

The repository includes:
- **KiCad 10.0** PCB design projects and Bills of Materials (BOMs)
- **FreeCAD** projects for 3D-printed enclosures and electrode housings
- **ESP32** firmware (`eeg_logger`, BLE & stimulation/neural-synthesis experiments, plus archived bundles)
- **Cross-platform Flutter apps** (referenced in the project overview for device control and a desktop app with local LLM integration)
- Sample recordings, notebooks, and prototype images

---

## ⛔ Safety Warning — DO NOT Test tACS on Humans

**This is a research prototype, NOT a medical device.**

- **DO NOT test, apply, or connect the tACS (transcranial alternating current stimulation) circuit to yourself or to any other person.**
- The tACS subsystem is an unfinished, uncertified experimental circuit without medical-grade isolation, regulatory approval, or validated safety limits.
- Testing electrical stimulation on a human body carries serious risks, including skin burns, cardiac/neural hazards, and electric shock.
- Any bench testing of the tACS hardware must be performed strictly on **passive dummy loads** (e.g., resistors/test rigs) with proper lab equipment and isolation.

---

## 📸 Gallery & Prototype Results

### Device Views & Assembly

| Front View | Back View |
| :---: | :---: |
| ![Front view of the device](pics/front_view.png) | ![Back view of the device](pics/back_view.png) |

| Assembly Guide | Dry Electrodes (Iteration 1) |
| :---: | :---: |
| ![Assembly guide](pics/assembly_guide.png) | ![Dry electrodes iteration 1 view](pics/electrodes_iter_1_view.png) |

### EEG Signal Samples

| Alpha Waves | Sleep Elements |
| :---: | :---: |
| ![Alpha wave recording](pics/alpha.png) | ![Sleep elements recording](pics/sleep_elements.png) |

*Note on **Sleep Elements** (`pics/sleep_elements.png`): sleep stages were classified from logs recorded by the device using a pipeline based on [YASA](https://github.com/raphaelvallat/yasa).*

| Eye Blinks | Eye Blinks (AU) |
| :---: | :---: |
| ![Eye blinks recording](pics/eye_blinks.png) | ![Eye blinks amplitude/units plot](pics/eye_blinks_au.png) |

---

## 🛠 Hardware & Tools

- **PCB Design:** Designed in **KiCad 10.0** — **all PCBs are complete/ready** (assembled hardware shown in the photos above)
  - `kicad_ActiveElectrodeSimple/` — Active dry-electrode PCB
  - `kicad_DRL/` — Driven Right Leg (DRL) circuit PCB
  - `kicad_MOPPLATE/` — MOP plate PCB
  - `kicad_SingletACSModuleWideTracks_RDY/` — Single tACS module (wide tracks)
  - `kicad_lm2733stepup/` — LM2733 step-up converter module
  - `kicad_tACSModule_MOPESP/` — tACS module for MOP/ESP
- **BOMs (`BOMS/`):**
  - `ESPModule.csv`
  - `MOPPLATE.csv`
  - `tACSModule.csv`
- **3D-Printed Parts (`eegsys3DP/`):** FreeCAD `.FCStd` sources
  - `ElectrodesEnclosures.FCStd`
  - `MainEnclosure.FCStd`

---

## 💻 Firmware & Software Structure

- `eeg_logger/` — Arduino/ESP32 EEG logging sketch (`eeg_logger.ino`)
- `integratedstim_ble_nsynt/` — Integrated stimulation, BLE, neural-synthesis / modeling notebooks (`Modeling.ipynb`, `NNinfer.ipynb`), `esp32_model/`, logs, and headers
- `esp32_ble_latest.zip` — Archived bundle containing the ESP32 BLE firmware and buildable **Flutter app source code**
- `esp32_neuronal_lst.zip` — Archived bundle containing the ESP32 neural/stimulation firmware and buildable **Flutter app source code**
- `apps/` *(planned)* — Prebuilt desktop and Android application binaries *(currently with a Russian UI)*
- `pics/` — Device photos, assembly guide, and example EEG plots

---

## 🤖 AI-Assisted Development (Pair Programming)

This project is being developed with the assistance of Large Language Models (LLMs) in **pair-programming mode** (iterative Q&A, brainstorming, code/hardware review, and documentation support). Tools used include:

- **Claude**
- **Gemini**
- **DeepSeek**
- **Arena.ai Agent** (used for repository documentation)

All hardware designs, firmware, and safety decisions remain the responsibility of the human author and should be independently verified.

---
## Citation
[![DOI](https://zenodo.org/badge/github/1514505746.svg)](https://doi.org/10.5281/zenodo.25708782)

## 📄 License

Copyright (c) 2026 ACDbio. All rights reserved.

This project — including both source code and hardware design files — is source-available under the **PolyForm Noncommercial License 1.0.0**.

- ✅ Noncommercial use, modification, and sharing are permitted.
- ❌ **Commercial use is not permitted** without a separate license from the author. This includes selling devices, integrating the design into a commercial product, or using it in a paid service.
- 📌 Redistribution of copies or modified versions must preserve the license text and the `Required Notice` below.

**Required Notice:**

```text
Copyright (c) 2026 ACDbio
Project: DryElectrode_EEG_tACS_Sleep_Device
Source: https://github.com/ACDbio/DryElectrode_EEG_tACS_Sleep_Device
DOI: https://doi.org/10.5281/zenodo.25708782
Licensed under the PolyForm Noncommercial License 1.0.0.
```
