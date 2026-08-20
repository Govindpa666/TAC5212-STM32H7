# TAC5212 on STM32H7

Driving a **TI TAC5212** audio codec from an **STM32H757IIT6** (dual-core
Cortex-M7 + Cortex-M4, LQFP176) on a custom PCB — firmware for an ABR
(Auditory Brainstem Response) audio device.

The M7 core does all the work; the M4 core is present but idle.

## What it does

Plays a WAV stimulus file out of external QSPI flash through a TI TAC5212
audio codec, cycling the output between **both ears → left only → right only**
on each full pass through the file.

The file is provisioned onto the QSPI flash once from an SD card. After that
the SD card can be removed permanently — every later boot detects the existing
flash content and plays straight from it.

## Hardware

| Peripheral | Part / interface | Notes |
|---|---|---|
| Audio codec | TI **TAC5212** | Control via I2C1, audio via SAI4 (I2S, 48 kHz, 32-bit stereo, BDMA) |
| External SRAM | ISSI **IS61WV102416BLL** (1M × 16) | FMC Bank1 / NE1, mapped at `0x60000000` |
| External flash | Winbond **W25Q128JVFIM** (16 MB) | QUADSPI Bank1, memory-mapped at `0x90000000` |
| SD card | 4-bit SD bus | SDMMC1 + FatFs (used only for initial provisioning) |
| Debug | SWD | ST-LINK |

### Pin mapping

**QUADSPI** — `PF8`=IO0, `PF9`=IO1, `PF7`=IO2, `PA1`=IO3, `PF10`=CLK, `PG6`=NCS
(note IO3 uses the alternate `PA1` pin, not the more common `PF6`)

**SDMMC1** — `PC8`=D0, `PC9`=D1, `PC10`=D2, `PC11`=D3, `PC12`=CK, `PD2`=CMD,
`PD3`=card detect

## Audio signal path

```
QSPI flash (0x90000000, memory-mapped XIP)
  → fill_qspi_wav_half()  reads 16-bit PCM samples
  → dbl_buffer            double buffer in .sram4_data (RAM_D3 @ 0x38000000)
  → BDMA                  D3-domain DMA
  → SAI4                  I2S master + MCLK
  → TAC5212               DAC, differential OUT1/OUT2
  → earphone jacks
```

`dbl_buffer` **must** live in `RAM_D3` (via the custom `.sram4_data` linker
section). SAI4's DMA is BDMA, which sits in the D3 power domain and has no bus
path to the default `RAM_D1` placement — without it `HAL_SAI_Transmit_DMA()`
fails outright.

## Building

Built with **STM32CubeIDE 2.1.1** (GNU Tools for STM32 14.3.rel1). Import the
project and build the `CM7` subproject, or build from the command line:

```bash
cd CM7/Debug && make -j4 all
```

Flash with STM32CubeProgrammer:

```bash
STM32_Programmer_CLI -c port=SWD -w CM7/Debug/EASESCAN_PJCT_CM7.elf -rst
```

## ⚠ CubeMX / CubeIDE regeneration gotchas

Several fixes in this project live **outside** CubeMX's protected
`/* USER CODE */` markers. Regenerating code from the `.ioc` **silently reverts
them**, which usually shows up as a mysterious regression. Re-apply these after
any regen:

1. **`main.c` → `MX_SDMMC1_SD_Init()`**: `hsd1.Init.HardwareFlowControl` must be
   `SDMMC_HARDWARE_FLOW_CONTROL_ENABLE`. With CubeMX's default (`DISABLE`) every
   SD block read fails with `HAL_SD_ERROR_RX_OVERRUN`.

2. **`main.c` → init block**: `MX_SDMMC1_SD_Init()` and `MX_FATFS_Init()` are
   deliberately moved *out* of the fixed peripheral-init block into `USER CODE 2`,
   and called only when the QSPI flash doesn't already hold a valid file.
   `HAL_SD_Init()` **hangs indefinitely** (confirmed 2.5+ minutes) when no SD card
   is physically present, so calling it unconditionally blocks boot forever once
   the card is removed.

3. **`FATFS/Target/fatfs_platform.c` → `BSP_PlatformIsDetected()`**: the card-detect
   check is bypassed (always reports "present"). `PD3` behaviour proved unreliable
   on this board.

4. **`sai.c` / SAI4 config**: CubeMX resets `hsai_BlockA4.Init.NoDivider` and
   `FIFOThreshold` to wrong values on every regen. Re-check after each one.

5. **Linker scripts** (`STM32H757IITX_FLASH.ld` / `_RAM.ld`): the custom
   `.sram4_data` section mapped to `RAM_D3` must be present.

6. **`Debug/**/subdir.mk`, `Makefile`, `objects.list`**: CubeIDE frequently fails
   to wire newly added HAL drivers or whole new source directories (FATFS,
   Middlewares) into the generated makefiles, producing `undefined reference` or
   `fatal error: <header>.h: No such file or directory`. These files are tracked in
   git *on purpose* — check them first when a fresh build breaks after a regen.

## Hardware quirks worth knowing

- **Power supply**: must use `PWR_LDO_SUPPLY`, not `PWR_DIRECT_SMPS_SUPPLY` —
  this board has no SMPS inductor. Getting this wrong latches a bad `PWR_CR3`
  value that only a true power cycle clears, and locks out SWD entirely.
- **QSPI Quad Enable**: the W25Q128JV ships with the QE bit (SR2 bit 1) **clear**.
  Until it's set, quad-data commands return a repeating `0x99999999` pattern while
  reporting `HAL_OK`, because the flash never drives IO2/IO3.
- **QSPI memory-mapped access width**: single-byte (`uint8_t*`) reads of the
  `0x90000000` region return **all zeros**. Only naturally-aligned 32-bit word
  reads work — hence the `qspi_mmap_read_u8/u16le/u32le()` helpers.
- **JEDEC ID**: this part reports `EF 70 18`. The `0x70` memory-type byte is the
  JV series; older W25Q128 BV/FV parts report `0x40`.

## Known limitations

- **Playback pitch is ~9 % high.** The stimulus file is 44.1 kHz but the SAI runs
  at a fixed 48 kHz with no resampling.
- The QSPI clock prescaler is left at CubeMX's most conservative value (255).
