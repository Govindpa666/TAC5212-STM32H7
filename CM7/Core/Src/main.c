/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "tac5212.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* DUAL_CORE_BOOT_SYNC_SEQUENCE: Define for dual core boot synchronization    */
/*                             demonstration code based on hardware semaphore */
/* This define is present in both CM7/CM4 projects                            */
/* To comment when developping/debugging on a single core                     */
/* Disabled: CM4's HAL_PWREx_EnterSTOPMode() in this handshake was gating the
 * D2 domain debug clock before the probe could keep up, requiring a full
 * chip erase via USB to regain SWD access on every debug session. Re-enable
 * once CM4 does real work and this needs testing without a debugger attached. */
/* #define DUAL_CORE_BOOT_SYNC_SEQUENCE */

#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U) /* HW semaphore 0*/
#endif
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;

QSPI_HandleTypeDef hqspi;

SAI_HandleTypeDef hsai_BlockA4;
DMA_HandleTypeDef hdma_sai4_a;

SD_HandleTypeDef hsd1;

SRAM_HandleTypeDef hsram1;

/* USER CODE BEGIN PV */
uint8_t reg_1a_readback = 0xFF;
uint8_t reg_76_readback = 0xFF;
uint8_t reg_78_readback = 0xFF;
/* PASI_RX_CH1_SLOT_NUM / PASI_RX_CH2_SLOT_NUM (Page0 0x28/0x29) - which TDM
 * slot each DAC channel's audio comes from. tac5212.c writes 0x20 (slot 0)
 * and 0x21 (slot 1) respectively; reading them back confirms the codec
 * actually latched those values rather than silently ignoring/reverting
 * them, which is the next thing to rule in/out for the left/right-channel
 * bug (RIGHT selection = total silence, LEFT selection = plays in both
 * ears - suggests channel 2 isn't actually reading from slot 1 on-chip). */
uint8_t reg_28_readback = 0xFF;
uint8_t reg_29_readback = 0xFF;

/* IS61WV102416BLL SRAM self-test (FMC Bank1/NE1, base 0x60000000, 1M x 16).
 * Writes two complementary patterns across the full chip and reads each back
 * immediately. The pattern is address-derived (i ^ 0xA5A5) rather than a
 * fixed value, so an address-line fault (two addresses aliasing to the same
 * cell) shows up as a mismatch too, not just a stuck data bit. The second,
 * bit-inverted pass catches any stuck-at bit that might coincidentally match
 * the first pattern. Call once at boot, after MX_FMC_Init(). Exercises the
 * whole 2MB range, so it does take a moment (a few hundred ms) - fine for a
 * one-time bring-up check, but pull this out (or gate it behind a flag) once
 * the SRAM is confirmed working, since it overwrites any existing contents
 * and adds boot time. */
#define SRAM_BASE_ADDR   ((volatile uint16_t *)0x60000000UL)
#define SRAM_WORD_COUNT  1048576UL  /* 1M x 16 = full 16Mbit */

volatile uint32_t sram_test_errors = 0;
volatile uint32_t sram_test_first_fail_addr = 0xFFFFFFFFU;
volatile uint16_t sram_test_first_fail_expected = 0;
volatile uint16_t sram_test_first_fail_actual = 0;
volatile uint8_t  sram_test_done = 0;
volatile uint8_t  sram_test_passed = 0;

static void sram_record_fail(uint32_t addr, uint16_t expected, uint16_t actual)
{
    if (sram_test_errors == 0) {
        sram_test_first_fail_addr = addr;
        sram_test_first_fail_expected = expected;
        sram_test_first_fail_actual = actual;
    }
    sram_test_errors++;
}

static void sram_selftest(void)
{
    volatile uint16_t *sram = SRAM_BASE_ADDR;

    sram_test_errors = 0;
    sram_test_first_fail_addr = 0xFFFFFFFFU;

    /* Pattern 1: address-derived */
    for (uint32_t i = 0; i < SRAM_WORD_COUNT; i++) {
        sram[i] = (uint16_t)(i ^ 0xA5A5U);
    }
    for (uint32_t i = 0; i < SRAM_WORD_COUNT; i++) {
        uint16_t expected = (uint16_t)(i ^ 0xA5A5U);
        uint16_t actual = sram[i];
        if (actual != expected) {
            sram_record_fail(i, expected, actual);
        }
    }

    /* Pattern 2: bit-inverted */
    for (uint32_t i = 0; i < SRAM_WORD_COUNT; i++) {
        sram[i] = (uint16_t)~(i ^ 0xA5A5U);
    }
    for (uint32_t i = 0; i < SRAM_WORD_COUNT; i++) {
        uint16_t expected = (uint16_t)~(i ^ 0xA5A5U);
        uint16_t actual = sram[i];
        if (actual != expected) {
            sram_record_fail(i, expected, actual);
        }
    }

    sram_test_passed = (sram_test_errors == 0) ? 1 : 0;
    sram_test_done = 1;
}

/* One-time test: mount the SD card and read a file straight into external
 * SRAM starting at its base address. Must run AFTER sram_selftest(), since
 * that overwrites the whole chip with test patterns - this way the loaded
 * file is what's left in SRAM afterward. Change SD_LOAD_FILENAME to match
 * whatever file is actually on the card. Check sd_load_done/sd_load_passed
 * and the FRESULT variables in the debugger to see how far it got. */
/* _USE_LFN is disabled (see ffconf.h), so FatFs only matches the literal
 * 8.3 short name - confirmed via the root directory listing that the
 * on-disk short name for this file is "TEST(1~4.WAV", not "TEST.WAV" or
 * "TEST(1).WAV" (the parenthesis in the long name apparently forces
 * Windows' tilde-mangling even though the base would otherwise fit in 8
 * characters unmangled). */
#define SD_LOAD_FILENAME  "TEST(1~4.WAV"

FRESULT  sd_mount_result = FR_NOT_READY;
FRESULT  sd_open_result  = FR_NOT_READY;
FRESULT  sd_read_result  = FR_NOT_READY;
FSIZE_t  sd_file_size    = 0;
UINT     sd_bytes_read   = 0;
volatile uint8_t sd_load_done   = 0;
volatile uint8_t sd_load_passed = 0;

/* Isolated diagnostics for the two BSP-layer calls f_mount() makes
 * internally (BSP_SD_Init -> HAL_SD_ConfigWideBusOperation, then
 * BSP_SD_GetCardState) - lets us tell them apart in the debugger instead of
 * just seeing f_mount's single combined FR_NOT_READY result. */
uint8_t sd_bsp_init_result       = 0xFF;
uint8_t sd_bsp_cardstate_result  = 0xFF;
GPIO_PinState sd_det_pin_raw     = GPIO_PIN_RESET;

/* Isolated raw block-read test (bypasses FatFs entirely) - reads the boot
 * sector (LBA 0) directly via HAL_SD_ReadBlocks, to see the specific HAL
 * error code when f_mount's own read of that same sector fails. */
static uint8_t sd_raw_read_buf[512];
HAL_StatusTypeDef sd_raw_read_status = HAL_ERROR;
uint32_t          sd_raw_read_errorcode = 0xFFFFFFFFU;

uint16_t sd_sram_verify_words[8];

/* Root directory listing diagnostic - f_open("test.wav") returned FR_NO_FILE
 * despite the user confirming that exact file, no subfolder, is on the
 * card. Lists what the card's filesystem actually sees in "/" so we can
 * tell a genuinely-missing file apart from e.g. the PC not having flushed
 * the write to the card before it was ejected. */
#define SD_DIR_LIST_MAX  8
FRESULT sd_diropen_result   = FR_NOT_READY;
UINT    sd_dir_entry_count  = 0;
char    sd_dir_names[SD_DIR_LIST_MAX][13];

static void sd_list_root_dir(void)
{
    DIR dir;
    FILINFO fno;

    sd_diropen_result = f_opendir(&dir, "/");
    if (sd_diropen_result != FR_OK) {
        return;
    }

    for (;;) {
        if (f_readdir(&dir, &fno) != FR_OK || fno.fname[0] == 0) {
            break;
        }
        if (sd_dir_entry_count < SD_DIR_LIST_MAX) {
            memcpy(sd_dir_names[sd_dir_entry_count], fno.fname, 13);
        }
        sd_dir_entry_count++;
    }

    f_closedir(&dir);
}

/* ---- WAV playback from the file loaded into SRAM by sd_load_file_to_sram()
 * above. Only 16-bit PCM mono/stereo is supported (the vast majority of WAV
 * files); anything else leaves wav_info.valid=0 and playback stays silent
 * rather than producing garbage. No sample-rate conversion is done - the
 * file plays out at the fixed 48kHz SAI rate regardless of its own sample
 * rate, so a 44.1kHz source (the common case) will play back ~9% fast/high
 * pitched. Good enough for a first pass; a real resampler would be the next
 * step if that's audible/undesirable. */
typedef struct {
    uint32_t data_offset;      /* byte offset into SRAM where PCM data starts */
    uint32_t data_size;        /* size of PCM data, in bytes */
    uint16_t num_channels;
    uint16_t bits_per_sample;
    uint32_t sample_rate;
    uint8_t  valid;
} WavInfo;

WavInfo wav_info = {0};

/* The external SRAM is a 16-bit-wide async memory - read it via 16-bit word
 * accesses (already proven correct via sd_sram_verify_words) and unpack
 * bytes/words ourselves rather than relying on raw uint8_t* dereferencing
 * of odd addresses working as expected on this bus. */
static inline uint8_t sram_read_u8(uint32_t byte_offset)
{
    uint16_t word = SRAM_BASE_ADDR[byte_offset / 2U];
    return (byte_offset & 1U) ? (uint8_t)(word >> 8) : (uint8_t)(word & 0xFFU);
}

static uint16_t sram_read_u16le(uint32_t byte_offset)
{
    return (uint16_t)(sram_read_u8(byte_offset) | ((uint16_t)sram_read_u8(byte_offset + 1U) << 8));
}

static uint32_t sram_read_u32le(uint32_t byte_offset)
{
    return (uint32_t)sram_read_u8(byte_offset)
         | ((uint32_t)sram_read_u8(byte_offset + 1U) << 8)
         | ((uint32_t)sram_read_u8(byte_offset + 2U) << 16)
         | ((uint32_t)sram_read_u8(byte_offset + 3U) << 24);
}

/* Walks the RIFF/WAVE chunk list looking for "fmt " and "data" - handles
 * chunks in any order / extra chunks in between (e.g. a "LIST" metadata
 * chunk some encoders insert), not just the common canonical layout. */
static void wav_parse_header(void)
{
    uint32_t pos = 12U; /* skip "RIFF" + size(4) + "WAVE" */
    uint8_t have_fmt = 0;

    wav_info.valid = 0;

    if (sd_file_size < 44U) {
        return;
    }
    if (sram_read_u8(0) != 'R' || sram_read_u8(1) != 'I' ||
        sram_read_u8(2) != 'F' || sram_read_u8(3) != 'F') {
        return;
    }
    if (sram_read_u8(8) != 'W' || sram_read_u8(9) != 'A' ||
        sram_read_u8(10) != 'V' || sram_read_u8(11) != 'E') {
        return;
    }

    while (pos + 8U <= sd_file_size) {
        uint8_t id0 = sram_read_u8(pos);
        uint8_t id1 = sram_read_u8(pos + 1U);
        uint8_t id2 = sram_read_u8(pos + 2U);
        uint8_t id3 = sram_read_u8(pos + 3U);
        uint32_t chunk_size = sram_read_u32le(pos + 4U);
        uint32_t chunk_data = pos + 8U;

        if (id0 == 'f' && id1 == 'm' && id2 == 't' && id3 == ' ') {
            wav_info.num_channels    = sram_read_u16le(chunk_data + 2U);
            wav_info.sample_rate     = sram_read_u32le(chunk_data + 4U);
            wav_info.bits_per_sample = sram_read_u16le(chunk_data + 14U);
            have_fmt = 1;
        } else if (id0 == 'd' && id1 == 'a' && id2 == 't' && id3 == 'a') {
            wav_info.data_offset = chunk_data;
            wav_info.data_size = (chunk_data + chunk_size > sd_file_size)
                                  ? (sd_file_size - chunk_data) : chunk_size;
            if (have_fmt && wav_info.num_channels >= 1U && wav_info.num_channels <= 2U &&
                wav_info.bits_per_sample == 16U) {
                wav_info.valid = 1;
            }
            return; /* stop at the first data chunk */
        }

        pos = chunk_data + chunk_size + (chunk_size & 1U); /* chunks are word-aligned */
    }
}

static void sd_load_file_to_sram(void)
{
    UINT bytes_to_read;
    uint32_t sram_capacity_bytes = SRAM_WORD_COUNT * 2U;

    /* PD3 (SD_CARD_DET) reads LOW right after GPIO init even with a card
     * seated, then settles HIGH within a couple seconds - confirmed on
     * hardware (sd_det_pin_raw read 0 here, but the same pin read 1 several
     * seconds after boot). Points to an RC debounce filter on the detect
     * line that the STM32's weak internal pull-up takes a while to charge
     * through. Give it time to settle before trusting it. */
    HAL_Delay(1000);

    sd_det_pin_raw = HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_3);
    sd_bsp_init_result = BSP_SD_Init();
    if (sd_bsp_init_result == MSD_OK) {
        sd_bsp_cardstate_result = BSP_SD_GetCardState();
    }

    sd_raw_read_status = HAL_SD_ReadBlocks(&hsd1, sd_raw_read_buf, 0, 1, 5000);
    sd_raw_read_errorcode = HAL_SD_GetError(&hsd1);

    sd_mount_result = f_mount(&SDFatFS, SDPath, 1);
    if (sd_mount_result != FR_OK) {
        sd_load_done = 1;
        return;
    }

    sd_list_root_dir();

    sd_open_result = f_open(&SDFile, SD_LOAD_FILENAME, FA_READ);
    if (sd_open_result != FR_OK) {
        sd_load_done = 1;
        return;
    }

    sd_file_size = f_size(&SDFile);
    bytes_to_read = (sd_file_size > sram_capacity_bytes) ? sram_capacity_bytes : (UINT)sd_file_size;

    sd_read_result = f_read(&SDFile, (void *)SRAM_BASE_ADDR, bytes_to_read, &sd_bytes_read);

    f_close(&SDFile);

    sd_load_passed = (sd_read_result == FR_OK && sd_bytes_read == bytes_to_read) ? 1 : 0;

    if (sd_load_passed) {
        wav_parse_header();
    }

    /* Debug-probe reads directly against 0x60000000 fail (CubeProgrammer's
     * memory-read command needs an external loader for this range, same as
     * the write path did) - copy the first few words into a normal-RAM
     * global instead, which reads back fine. Should start with a WAV RIFF
     * header: "RIFF"+size+"WAVE" as the first 12 bytes. */
    for (uint32_t i = 0; i < 8U; i++) {
        sd_sram_verify_words[i] = SRAM_BASE_ADDR[i];
    }

    sd_load_done = 1;
}

HAL_StatusTypeDef codec_init_result = HAL_ERROR;
volatile uint32_t loop_counter = 0;
volatile uint8_t fill_half = 0xFF;

#define DBLBUF_HALF_LEN   960U
#define DBLBUF_TOTAL_LEN  (DBLBUF_HALF_LEN * 2U)

/* SAI4's DMA is BDMA (D3 domain), which can only address RAM_D3/SRAM4 -
 * it has no bus path to the default RAM_D1 placement for globals. Without
 * this, HAL_SAI_Transmit_DMA() fails outright (sai_started stays 0). */
__attribute__((section(".sram4_data")))
int32_t dbl_buffer[DBLBUF_TOTAL_LEN];
#define SINE_LUT_LEN      48U      /* samples per cycle @ 1kHz, 48kHz Fs */

volatile uint32_t sine_phase = 0;  /* tracks position in sine_lut across fills */

static const int32_t sine_lut[SINE_LUT_LEN] = {
    0, 136839168, 271384576, 401276928, 524288000, 638320640, 741474304, 831913984,
    908066816, 968753152, 1012858880, 1039597568, 1048576000, 1039597568, 1012858880, 968753152,
    908066816, 831913984, 741474304, 638320640, 524288000, 401276928, 271384576, 136839168,
    0, -136839168, -271384576, -401276928, -524288000, -638320640, -741474304, -831913984,
    -908066816, -968753152, -1012858880, -1039597568, -1048576000, -1039597568, -1012858880, -968753152,
    -908066816, -831913984, -741474304, -638320640, -524288000, -401276928, -271384576, -136839168
};

/* Fills `count` stereo samples (count/2 mono frames) starting at the given half
 * of dbl_buffer, continuing the sine phase from where the last fill left off. */
static void fill_tone_half(uint32_t half)
{
    int32_t *dst = &dbl_buffer[half * DBLBUF_HALF_LEN];

    for (uint32_t i = 0; i < DBLBUF_HALF_LEN; i += 2)
    {
        int32_t pcm = sine_lut[sine_phase];

        dst[i]     = pcm;
        dst[i + 1] = pcm;

        sine_phase++;
        if (sine_phase >= SINE_LUT_LEN)
        {
            sine_phase = 0;
        }
    }
}

/* Diagnostic test signal: a 10 Hz square wave (100ms period - 50ms high,
 * 50ms low at full scale). A clean square wave's sharp edges make any
 * noise floor (hiss/hum/interference) or edge ringing obvious on its own,
 * without a continuous sine tone around it to mask it - useful for telling
 * apart "resampler artifact" from "something is injecting noise into the
 * analog/digital audio path regardless of what's playing". Set
 * force_click_test=1 in the debugger to enable. */
#define CLICK_PERIOD_SAMPLES   4800U            /* 48000/10 = 100ms period -> 10 Hz */
#define CLICK_HALF_PERIOD_SAMPLES (CLICK_PERIOD_SAMPLES / 2U) /* 50ms high, 50ms low */
#define CLICK_AMPLITUDE        ((int32_t)(0x7FFF0000LL * 4 / 5)) /* 0.8x full scale */

volatile uint8_t force_click_test = 0;
volatile uint32_t click_phase = 0;

static void fill_click_half(uint32_t half)
{
    int32_t *dst = &dbl_buffer[half * DBLBUF_HALF_LEN];

    for (uint32_t i = 0; i < DBLBUF_HALF_LEN; i += 2)
    {
        int32_t pcm = (click_phase < CLICK_HALF_PERIOD_SAMPLES) ? CLICK_AMPLITUDE : -CLICK_AMPLITUDE;

        dst[i]     = pcm;
        dst[i + 1] = pcm;

        click_phase++;
        if (click_phase >= CLICK_PERIOD_SAMPLES)
        {
            click_phase = 0;
        }
    }
}

/* Tone-burst diagnostic test signal: x(t) = A(t)*sin(2*pi*f*t), where A(t)
 * is a trapezoidal envelope (linear ramp up, flat top, linear ramp down).
 * The ramp is a short FIXED time (not scaled to burst duration) so the
 * attack/decay sound sharp/percussive rather than a gradual swell, while
 * still being long enough (~5ms) to avoid the harsh full-bandwidth splatter
 * of an instant on/off click. The burst repeats every (duration + gap),
 * leaving a silent gap between bursts. Select exactly one of
 * force_toneburst_500/1000/2000/4000 = 1 in the debugger; if more than one
 * is set, the lowest frequency takes priority. */
#define TONEBURST_DURATION_SAMPLES    5760U  /* 120ms burst envelope */
#define TONEBURST_RAMP_SAMPLES        240U   /* ~5ms fixed ramp up/down - sharp attack */
#define TONEBURST_RAMP_END_SAMPLES    TONEBURST_RAMP_SAMPLES
#define TONEBURST_PLATEAU_END_SAMPLES (TONEBURST_DURATION_SAMPLES - TONEBURST_RAMP_SAMPLES)
#define TONEBURST_GAP_SAMPLES         7200U                              /* 150ms silence gap between bursts */
#define TONEBURST_REPEAT_SAMPLES      (TONEBURST_DURATION_SAMPLES + TONEBURST_GAP_SAMPLES) /* 270ms period -> ~3.7 bursts/sec */
/* Runtime-adjustable (not a #define) so amplitude can still be poked live in
 * the debugger if needed. */
volatile float toneburst_amplitude = 32767.0f * 65536.0f * 0.5f;

volatile uint8_t force_toneburst_500  = 0;
volatile uint8_t force_toneburst_1000 = 0;
volatile uint8_t force_toneburst_2000 = 0;
volatile uint8_t force_toneburst_4000 = 0;
volatile uint32_t toneburst_phase = 0;

/* Separate timing for the frequency-sequence test below: 300ms beep, 250ms
 * silence (deliberately different from the single-frequency test's 120ms/
 * 150ms above) - ramp stays the same short fixed ~5ms sharp attack. */
#define TONEBURST_SEQ_DURATION_SAMPLES    9600U  /* 200ms burst envelope */
#define TONEBURST_SEQ_RAMP_SAMPLES        240U   /* ~5ms fixed ramp up/down - sharp attack */
#define TONEBURST_SEQ_RAMP_END_SAMPLES    TONEBURST_SEQ_RAMP_SAMPLES
#define TONEBURST_SEQ_PLATEAU_END_SAMPLES (TONEBURST_SEQ_DURATION_SAMPLES - TONEBURST_SEQ_RAMP_SAMPLES)
#define TONEBURST_SEQ_GAP_SAMPLES         16800U /* 350ms silence gap between beeps */
#define TONEBURST_SEQ_REPEAT_SAMPLES      (TONEBURST_SEQ_DURATION_SAMPLES + TONEBURST_SEQ_GAP_SAMPLES) /* 550ms per beep */

/* Shared envelope/PCM computation for one sample at the given position
 * within a burst cycle (0 = start of burst, wraps at repeat_samples). Takes
 * its timing as parameters so the single-frequency test and the frequency-
 * sequence test below can each use their own duration/ramp/gap without
 * duplicating the envelope logic itself. */
static int32_t toneburst_sample(uint32_t phase, float freq_hz,
                                 uint32_t duration_samples,
                                 uint32_t ramp_end_samples,
                                 uint32_t plateau_end_samples)
{
    if (phase >= duration_samples) {
        return 0; /* silence gap between bursts */
    }

    float envelope;
    if (phase < ramp_end_samples) {
        envelope = (float)phase / (float)ramp_end_samples;
    } else if (phase < plateau_end_samples) {
        envelope = 1.0f;
    } else {
        uint32_t fall_len = duration_samples - plateau_end_samples;
        uint32_t remaining = duration_samples - phase;
        envelope = (float)remaining / (float)fall_len;
    }

    float t = (float)phase / 48000.0f;
    float sample = envelope * toneburst_amplitude * sinf(2.0f * 3.14159265f * freq_hz * t);
    if (sample > (float)INT32_MAX) sample = (float)INT32_MAX;
    if (sample < (float)INT32_MIN) sample = (float)INT32_MIN;
    return (int32_t)sample;
}

static void fill_toneburst_half(uint32_t half, float freq_hz)
{
    int32_t *dst = &dbl_buffer[half * DBLBUF_HALF_LEN];

    for (uint32_t i = 0; i < DBLBUF_HALF_LEN; i += 2)
    {
        int32_t pcm = toneburst_sample(toneburst_phase, freq_hz,
                                        TONEBURST_DURATION_SAMPLES,
                                        TONEBURST_RAMP_END_SAMPLES,
                                        TONEBURST_PLATEAU_END_SAMPLES);

        dst[i]     = pcm;
        dst[i + 1] = pcm;

        toneburst_phase++;
        if (toneburst_phase >= TONEBURST_REPEAT_SAMPLES)
        {
            toneburst_phase = 0;
        }
    }
}

/* Frequency-sequence test: cycles through 4 bursts using its own timing
 * (TONEBURST_SEQ_* above - 300ms beep, 250ms silence), picking a different
 * frequency per position in the 4-beep pattern (3x 1000Hz then 1x 4000Hz,
 * repeating). Uses its own phase/index so it doesn't interfere with
 * toneburst_phase if you switch back to a single-frequency test.
 * Select via force_toneburst_seq = 1 in the debugger. */
volatile uint8_t  force_toneburst_seq = 1;
volatile uint32_t toneburst_seq_phase = 0;
volatile uint8_t  toneburst_seq_index = 3; /* which beep (0-3) in the pattern */

static void fill_toneburst_seq_half(uint32_t half)
{
    int32_t *dst = &dbl_buffer[half * DBLBUF_HALF_LEN];
    static const float seq_freqs[4] = {1000.0f, 1000.0f, 1000.0f, 4000.0f};

    for (uint32_t i = 0; i < DBLBUF_HALF_LEN; i += 2)
    {
        int32_t pcm = toneburst_sample(toneburst_seq_phase, seq_freqs[toneburst_seq_index],
                                        TONEBURST_SEQ_DURATION_SAMPLES,
                                        TONEBURST_SEQ_RAMP_END_SAMPLES,
                                        TONEBURST_SEQ_PLATEAU_END_SAMPLES);

        dst[i]     = pcm;
        dst[i + 1] = pcm;

        toneburst_seq_phase++;
        if (toneburst_seq_phase >= TONEBURST_SEQ_REPEAT_SAMPLES)
        {
            toneburst_seq_phase = 0;
            toneburst_seq_index = (uint8_t)((toneburst_seq_index + 1U) % 4U);
        }
    }
}

/* Master output volume: 0.0 = silent, 1.0 = unity/full scale (no change to
 * the source samples). Applied uniformly to whichever source is currently
 * filling the buffer (sine/click/tone-burst test signals) in
 * fill_audio_half() below, so every source shares one single volume knob
 * without needing to touch each fill_* function individually. Adjustable
 * live in the debugger. Values above 1.0 amplify (clamped to avoid int32
 * overflow) - use with care since the source signals may already be near
 * full scale. */
volatile float master_volume = 0.04f;

/* WAV playback from SRAM - see wav_parse_header()/WavInfo above. Superseded
 * by force_qspi_wav_playback (checked first, below) now that the file is
 * copied into QSPI flash and played back from there instead - left here,
 * disabled by default, as a fallback source if the QSPI copy ever fails to
 * parse. Set to 1 in the debugger to force this SRAM-sourced path instead. */
volatile uint8_t  force_wav_playback = 0;
volatile uint32_t wav_play_pos_bytes = 0;

/* Set in the QSPI section further down (force_qspi_wav_playback /
 * fill_qspi_wav_half / qspi_wav_info) - forward-declared here since
 * fill_audio_half_source() needs to check them and is defined earlier in
 * the file than the QSPI bring-up code that owns them. */
extern volatile uint8_t force_qspi_wav_playback;
extern WavInfo qspi_wav_info;
static void fill_qspi_wav_half(uint32_t half);

static void fill_wav_half(uint32_t half)
{
    int32_t *dst = &dbl_buffer[half * DBLBUF_HALF_LEN];
    uint32_t bytes_per_frame = (uint32_t)wav_info.num_channels * 2U; /* 16-bit samples */

    for (uint32_t i = 0; i < DBLBUF_HALF_LEN; i += 2)
    {
        uint32_t sample_addr = wav_info.data_offset + wav_play_pos_bytes;
        int16_t left16 = (int16_t)sram_read_u16le(sample_addr);
        int16_t right16 = (wav_info.num_channels == 2U)
                           ? (int16_t)sram_read_u16le(sample_addr + 2U)
                           : left16;

        dst[i]     = (int32_t)left16  << 16;
        dst[i + 1] = (int32_t)right16 << 16;

        wav_play_pos_bytes += bytes_per_frame;
        if (wav_play_pos_bytes >= wav_info.data_size) {
            wav_play_pos_bytes = 0;
        }
    }
}

/* Fills one DMA buffer half from whichever audio source is currently
 * selected: the WAV file played back from QSPI flash by default, the same
 * file from SRAM as a fallback, or one of the sine/click/tone-burst
 * diagnostic signals if neither WAV source is active/valid. */
static void fill_audio_half_source(uint32_t half)
{
    if (force_qspi_wav_playback && qspi_wav_info.valid) {
        fill_qspi_wav_half(half);
        return;
    }

    if (force_wav_playback && wav_info.valid) {
        fill_wav_half(half);
        return;
    }

    if (force_click_test) {
        fill_click_half(half);
        return;
    }

    if (force_toneburst_500) {
        fill_toneburst_half(half, 500.0f);
        return;
    }
    if (force_toneburst_1000) {
        fill_toneburst_half(half, 1000.0f);
        return;
    }
    if (force_toneburst_2000) {
        fill_toneburst_half(half, 2000.0f);
        return;
    }
    if (force_toneburst_4000) {
        fill_toneburst_half(half, 4000.0f);
        return;
    }
    if (force_toneburst_seq) {
        fill_toneburst_seq_half(half);
        return;
    }

    fill_tone_half(half);
}

/* Output ear/channel routing. Every fill_* source above writes the same mono
 * sample into both slots of each stereo frame; this selects which slot(s)
 * actually survive to the codec, so a stimulus can be presented to one ear
 * at a time (the usual requirement for ABR testing) without any of the
 * signal generators needing to know about it.
 *
 * In the SAI I2S standard frame, slot 0 (dst[i]) is the LEFT channel and
 * slot 1 (dst[i+1]) is the RIGHT channel. Muting is done by zeroing the
 * unwanted slot rather than by touching codec registers, so switching ears
 * takes effect on the very next buffer half (~10ms) with no I2C traffic and
 * no click from the codec's analog path re-powering. */
typedef enum {
    AUDIO_CH_LEFT  = 0,  /* left ear only  - right slot silenced */
    AUDIO_CH_RIGHT = 1,  /* right ear only - left slot silenced  */
    AUDIO_CH_BOTH  = 2,  /* both ears (diotic) - default         */
} AudioChannel;

volatile AudioChannel output_channel = AUDIO_CH_BOTH;

/* Select which ear(s) the stimulus is presented to. Safe to call at any
 * time, including from an interrupt or while DMA playback is running - the
 * change is picked up by the next buffer fill. */
void Audio_SetChannel(AudioChannel ch)
{
    output_channel = ch;
}

void Audio_SetChannelLeft(void)  { output_channel = AUDIO_CH_LEFT;  }
void Audio_SetChannelRight(void) { output_channel = AUDIO_CH_RIGHT; }
void Audio_SetChannelBoth(void)  { output_channel = AUDIO_CH_BOTH;  }

AudioChannel Audio_GetChannel(void)
{
    return output_channel;
}

static void fill_audio_half(uint32_t half)
{
    fill_audio_half_source(half);

    const float vol = master_volume;
    const AudioChannel ch = output_channel;

    if (vol == 1.0f && ch == AUDIO_CH_BOTH) {
        return; /* unity gain, both ears - nothing to do */
    }

    int32_t *dst = &dbl_buffer[half * DBLBUF_HALF_LEN];
    for (uint32_t i = 0; i < DBLBUF_HALF_LEN; i += 2) {
        /* i = slot 0 = left, i+1 = slot 1 = right */
        int32_t left  = (ch == AUDIO_CH_RIGHT) ? 0 : dst[i];
        int32_t right = (ch == AUDIO_CH_LEFT)  ? 0 : dst[i + 1];

        if (vol != 1.0f) {
            float sl = (float)left * vol;
            float sr = (float)right * vol;
            if (sl > (float)INT32_MAX) sl = (float)INT32_MAX;
            if (sl < (float)INT32_MIN) sl = (float)INT32_MIN;
            if (sr > (float)INT32_MAX) sr = (float)INT32_MAX;
            if (sr < (float)INT32_MIN) sr = (float)INT32_MIN;
            left  = (int32_t)sl;
            right = (int32_t)sr;
        }

        dst[i]     = left;
        dst[i + 1] = right;
    }
}
uint8_t sai_started = 0;

/* W25Q128JVFIM QSPI flash self-test: read the JEDEC ID (standard command
 * 0x9F, works over a single SPI line regardless of any quad-mode setup) to
 * confirm basic communication before attempting anything quad-mode or
 * memory-mapped. Expected for this chip: Manufacturer=0xEF (Winbond),
 * MemoryType=0x70 (the JV series - confirmed on hardware; older W25Q128
 * BV/FV series use 0x40 instead), Capacity=0x18 (128Mbit/16MB). Call once
 * at boot, after MX_QUADSPI_Init(); check qspi_jedec_id /
 * qspi_jedec_id_matches in the debugger. */
uint8_t qspi_jedec_id[3] = {0xFF, 0xFF, 0xFF};
HAL_StatusTypeDef qspi_jedec_cmd_status = HAL_ERROR;
HAL_StatusTypeDef qspi_jedec_rx_status  = HAL_ERROR;
volatile uint8_t  qspi_jedec_id_matches = 0;

static void qspi_read_jedec_id(void)
{
    QSPI_CommandTypeDef cmd = {0};

    cmd.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    cmd.Instruction       = 0x9F;
    cmd.AddressMode       = QSPI_ADDRESS_NONE;
    cmd.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    cmd.DummyCycles       = 0;
    cmd.DataMode          = QSPI_DATA_1_LINE;
    cmd.NbData            = 3;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    qspi_jedec_cmd_status = HAL_QSPI_Command(&hqspi, &cmd, 100);
    if (qspi_jedec_cmd_status == HAL_OK) {
        qspi_jedec_rx_status = HAL_QSPI_Receive(&hqspi, qspi_jedec_id, 100);
    }

    qspi_jedec_id_matches = (qspi_jedec_id[0] == 0xEF &&
                              qspi_jedec_id[1] == 0x70 &&
                              qspi_jedec_id[2] == 0x18) ? 1 : 0;
}

/* QSPI flash write/erase/read self-test - proves actual data operations
 * work (not just the ID query), mirroring the address-derived-pattern
 * approach used for the external SRAM self-test above. All commands here
 * use a single data line (1-1-1) rather than quad - flash writes/erases are
 * inherently slow (ms per operation) regardless of line count, so there's
 * no reason to set up quad program/erase; quad lines matter for fast reads,
 * which memory-mapped mode (added separately) will exercise.
 *
 * Targets the flash's LAST 4KB sector (0x00FFF000, right at the top of the
 * 16MB chip) rather than address 0, on the assumption that's the area
 * least likely to ever hold real data placed there later. */
#define QSPI_TEST_SECTOR_ADDR   0x00FFF000UL
#define QSPI_TEST_PATTERN_LEN   256U   /* one page */
#define QSPI_BUSY_TIMEOUT_MS    3000U  /* covers worst-case 64KB block erase (~2s per datasheet); page program/4KB sector erase finish far sooner regardless */

volatile uint8_t  qspi_test_done   = 0;
volatile uint8_t  qspi_test_passed = 0;
HAL_StatusTypeDef qspi_test_erase_status  = HAL_ERROR;
HAL_StatusTypeDef qspi_test_program_status = HAL_ERROR;
HAL_StatusTypeDef qspi_test_read_status   = HAL_ERROR;
volatile uint32_t qspi_test_first_fail_index    = 0xFFFFFFFFU;
volatile uint8_t  qspi_test_first_fail_expected = 0;
volatile uint8_t  qspi_test_first_fail_actual   = 0;
uint8_t qspi_test_readback[QSPI_TEST_PATTERN_LEN];

static HAL_StatusTypeDef qspi_write_enable(void)
{
    QSPI_CommandTypeDef cmd = {0};

    cmd.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    cmd.Instruction       = 0x06; /* Write Enable */
    cmd.AddressMode       = QSPI_ADDRESS_NONE;
    cmd.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode          = QSPI_DATA_NONE;
    cmd.DummyCycles       = 0;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    return HAL_QSPI_Command(&hqspi, &cmd, 100);
}

/* Polls Read Status Register-1 (bit0 = BUSY/WIP) until the flash clears it
 * or QSPI_BUSY_TIMEOUT_MS elapses. Returns HAL_OK if it cleared in time. */
static HAL_StatusTypeDef qspi_wait_busy(void)
{
    QSPI_CommandTypeDef cmd = {0};
    uint8_t status_reg;
    uint32_t start = HAL_GetTick();

    cmd.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    cmd.Instruction       = 0x05; /* Read Status Register-1 */
    cmd.AddressMode       = QSPI_ADDRESS_NONE;
    cmd.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode          = QSPI_DATA_1_LINE;
    cmd.NbData            = 1;
    cmd.DummyCycles       = 0;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    do {
        if (HAL_QSPI_Command(&hqspi, &cmd, 100) != HAL_OK) {
            return HAL_ERROR;
        }
        if (HAL_QSPI_Receive(&hqspi, &status_reg, 100) != HAL_OK) {
            return HAL_ERROR;
        }
        if ((status_reg & 0x01U) == 0U) {
            return HAL_OK; /* BUSY bit clear */
        }
    } while ((HAL_GetTick() - start) < QSPI_BUSY_TIMEOUT_MS);

    return HAL_TIMEOUT;
}

static HAL_StatusTypeDef qspi_erase_sector(uint32_t addr)
{
    QSPI_CommandTypeDef cmd = {0};
    HAL_StatusTypeDef status;

    status = qspi_write_enable();
    if (status != HAL_OK) {
        return status;
    }

    cmd.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    cmd.Instruction       = 0x20; /* Sector Erase (4KB) */
    cmd.AddressMode       = QSPI_ADDRESS_1_LINE;
    cmd.AddressSize       = QSPI_ADDRESS_24_BITS;
    cmd.Address           = addr;
    cmd.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode          = QSPI_DATA_NONE;
    cmd.DummyCycles       = 0;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    status = HAL_QSPI_Command(&hqspi, &cmd, 100);
    if (status != HAL_OK) {
        return status;
    }

    return qspi_wait_busy();
}

static HAL_StatusTypeDef qspi_page_program(uint32_t addr, uint8_t *data, uint32_t len)
{
    QSPI_CommandTypeDef cmd = {0};
    HAL_StatusTypeDef status;

    status = qspi_write_enable();
    if (status != HAL_OK) {
        return status;
    }

    cmd.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    cmd.Instruction       = 0x02; /* Page Program */
    cmd.AddressMode       = QSPI_ADDRESS_1_LINE;
    cmd.AddressSize       = QSPI_ADDRESS_24_BITS;
    cmd.Address           = addr;
    cmd.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode          = QSPI_DATA_1_LINE;
    cmd.NbData            = len;
    cmd.DummyCycles       = 0;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    status = HAL_QSPI_Command(&hqspi, &cmd, 100);
    if (status != HAL_OK) {
        return status;
    }

    status = HAL_QSPI_Transmit(&hqspi, data, 100);
    if (status != HAL_OK) {
        return status;
    }

    return qspi_wait_busy();
}

static HAL_StatusTypeDef qspi_read_data(uint32_t addr, uint8_t *buf, uint32_t len)
{
    QSPI_CommandTypeDef cmd = {0};
    HAL_StatusTypeDef status;

    cmd.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    cmd.Instruction       = 0x03; /* Read Data */
    cmd.AddressMode       = QSPI_ADDRESS_1_LINE;
    cmd.AddressSize       = QSPI_ADDRESS_24_BITS;
    cmd.Address           = addr;
    cmd.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode          = QSPI_DATA_1_LINE;
    cmd.NbData            = len;
    cmd.DummyCycles       = 0;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    status = HAL_QSPI_Command(&hqspi, &cmd, 100);
    if (status != HAL_OK) {
        return status;
    }

    return HAL_QSPI_Receive(&hqspi, buf, 100);
}

static void qspi_flash_selftest(void)
{
    uint8_t pattern[QSPI_TEST_PATTERN_LEN];
    uint32_t i;

    for (i = 0; i < QSPI_TEST_PATTERN_LEN; i++) {
        pattern[i] = (uint8_t)((i ^ 0xA5U) + 1U); /* +1 so it never lands on the erased 0xFF value */
    }

    qspi_test_erase_status = qspi_erase_sector(QSPI_TEST_SECTOR_ADDR);
    if (qspi_test_erase_status != HAL_OK) {
        qspi_test_done = 1;
        return;
    }

    qspi_test_program_status = qspi_page_program(QSPI_TEST_SECTOR_ADDR, pattern, QSPI_TEST_PATTERN_LEN);
    if (qspi_test_program_status != HAL_OK) {
        qspi_test_done = 1;
        return;
    }

    qspi_test_read_status = qspi_read_data(QSPI_TEST_SECTOR_ADDR, qspi_test_readback, QSPI_TEST_PATTERN_LEN);
    if (qspi_test_read_status != HAL_OK) {
        qspi_test_done = 1;
        return;
    }

    for (i = 0; i < QSPI_TEST_PATTERN_LEN; i++) {
        if (qspi_test_readback[i] != pattern[i]) {
            qspi_test_first_fail_index = i;
            qspi_test_first_fail_expected = pattern[i];
            qspi_test_first_fail_actual = qspi_test_readback[i];
            qspi_test_done = 1;
            return;
        }
    }

    qspi_test_passed = 1;
    qspi_test_done = 1;
}

/* Copies the WAV file already loaded into SRAM (by sd_load_file_to_sram())
 * into the QSPI flash, starting at address 0, so it can be played back via
 * memory-mapped XIP instead of from SRAM. Must run BEFORE
 * qspi_enable_memory_mapped() - programming needs indirect mode, which
 * stops working once memory-mapped mode is active.
 *
 * Uses 64KB block erase (0xD8) rather than the self-test's 4KB sectors -
 * far fewer erase operations for a ~1MB file at this (still very
 * conservative, prescaler=255) QSPI clock speed. */
#define QSPI_WAV_FLASH_ADDR   0x00000000UL
#define QSPI_BLOCK_SIZE       65536UL
#define QSPI_PAGE_SIZE        256UL

HAL_StatusTypeDef qspi_program_erase_status = HAL_ERROR;
HAL_StatusTypeDef qspi_program_write_status = HAL_ERROR;
volatile uint8_t  qspi_program_done          = 0;
volatile uint8_t  qspi_program_passed        = 0;
volatile uint32_t qspi_program_bytes_written = 0;
HAL_StatusTypeDef qspi_program_verify_status = HAL_ERROR;
uint8_t qspi_program_verify_buf[16];
uint32_t qspi_program_verify_errorcode = 0xFFFFFFFFU;
uint32_t qspi_program_verify_hal_state = 0xFFFFFFFFU;

static HAL_StatusTypeDef qspi_erase_block64k(uint32_t addr)
{
    QSPI_CommandTypeDef cmd = {0};
    HAL_StatusTypeDef status;

    status = qspi_write_enable();
    if (status != HAL_OK) {
        return status;
    }

    cmd.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    cmd.Instruction       = 0xD8; /* Block Erase 64KB */
    cmd.AddressMode       = QSPI_ADDRESS_1_LINE;
    cmd.AddressSize       = QSPI_ADDRESS_24_BITS;
    cmd.Address           = addr;
    cmd.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode          = QSPI_DATA_NONE;
    cmd.DummyCycles       = 0;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    status = HAL_QSPI_Command(&hqspi, &cmd, 100);
    if (status != HAL_OK) {
        return status;
    }

    return qspi_wait_busy();
}

/* Checks (via indirect mode - works with or without memory-mapped mode
 * active, and doesn't need the SD card at all) whether the flash already
 * has a valid-looking WAV file at address 0, so the board can play back
 * from flash on its own once provisioned once, with the SD card removed
 * afterward - only re-copy from the card when the flash doesn't already
 * have something there. */
uint8_t qspi_flash_has_existing_wav = 0;

static void qspi_check_existing_wav(void)
{
    uint8_t hdr[12];

    qspi_flash_has_existing_wav = 0;

    if (qspi_read_data(QSPI_WAV_FLASH_ADDR, hdr, 12U) != HAL_OK) {
        return;
    }
    if (hdr[0] != 'R' || hdr[1] != 'I' || hdr[2] != 'F' || hdr[3] != 'F') {
        return;
    }
    if (hdr[8] != 'W' || hdr[9] != 'A' || hdr[10] != 'V' || hdr[11] != 'E') {
        return;
    }

    qspi_flash_has_existing_wav = 1;
}

static void qspi_program_wav_file(void)
{
    uint32_t num_blocks = ((uint32_t)sd_bytes_read + QSPI_BLOCK_SIZE - 1U) / QSPI_BLOCK_SIZE;
    uint32_t block, page_addr;
    uint8_t page_buf[QSPI_PAGE_SIZE];

    for (block = 0; block < num_blocks; block++) {
        qspi_program_erase_status = qspi_erase_block64k(QSPI_WAV_FLASH_ADDR + block * QSPI_BLOCK_SIZE);
        if (qspi_program_erase_status != HAL_OK) {
            qspi_program_done = 1;
            return;
        }
    }

    for (page_addr = 0; page_addr < sd_bytes_read; page_addr += QSPI_PAGE_SIZE) {
        uint32_t chunk = (uint32_t)sd_bytes_read - page_addr;
        uint32_t i;
        if (chunk > QSPI_PAGE_SIZE) {
            chunk = QSPI_PAGE_SIZE;
        }

        for (i = 0; i < chunk; i++) {
            page_buf[i] = sram_read_u8(page_addr + i);
        }

        qspi_program_write_status = qspi_page_program(QSPI_WAV_FLASH_ADDR + page_addr, page_buf, chunk);
        if (qspi_program_write_status != HAL_OK) {
            qspi_program_done = 1;
            return;
        }
        qspi_program_bytes_written = page_addr + chunk;
    }

    qspi_program_passed = 1;
    qspi_program_done = 1;
}

/* Winbond flash chips won't actually drive IO2/IO3 for quad-data commands
 * until the Quad Enable (QE) bit in Status Register-2 is set - confirmed on
 * hardware: memory-mapped reads using 0x6B (quad data) came back as a bogus
 * repeating 0x99999999 pattern, while the identical setup using 0x0B
 * (single-line data, only IO0/IO1) read back correct data byte-for-byte.
 * That isolates the fault to IO2/IO3 specifically not being driven, which
 * is exactly what an unset QE bit looks like (the lines float instead of
 * carrying real data). SR2 bit 1 = QE on the W25Q128JV. */
static HAL_StatusTypeDef qspi_read_status_reg2(uint8_t *sr2)
{
    QSPI_CommandTypeDef cmd = {0};
    HAL_StatusTypeDef status;

    cmd.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    cmd.Instruction       = 0x35; /* Read Status Register-2 */
    cmd.AddressMode       = QSPI_ADDRESS_NONE;
    cmd.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode          = QSPI_DATA_1_LINE;
    cmd.NbData            = 1;
    cmd.DummyCycles       = 0;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    status = HAL_QSPI_Command(&hqspi, &cmd, 100);
    if (status != HAL_OK) {
        return status;
    }
    return HAL_QSPI_Receive(&hqspi, sr2, 100);
}

static HAL_StatusTypeDef qspi_write_status_reg2(uint8_t sr2)
{
    QSPI_CommandTypeDef cmd = {0};
    HAL_StatusTypeDef status;

    status = qspi_write_enable();
    if (status != HAL_OK) {
        return status;
    }

    cmd.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    cmd.Instruction       = 0x31; /* Write Status Register-2 */
    cmd.AddressMode       = QSPI_ADDRESS_NONE;
    cmd.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    cmd.DataMode          = QSPI_DATA_1_LINE;
    cmd.NbData            = 1;
    cmd.DummyCycles       = 0;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    status = HAL_QSPI_Command(&hqspi, &cmd, 100);
    if (status != HAL_OK) {
        return status;
    }
    status = HAL_QSPI_Transmit(&hqspi, &sr2, 100);
    if (status != HAL_OK) {
        return status;
    }
    return qspi_wait_busy();
}

uint8_t qspi_sr2_before = 0xFF;
uint8_t qspi_sr2_after  = 0xFF;
HAL_StatusTypeDef qspi_qe_enable_status = HAL_ERROR;

static HAL_StatusTypeDef qspi_ensure_quad_enable(void)
{
    HAL_StatusTypeDef status = qspi_read_status_reg2(&qspi_sr2_before);
    if (status != HAL_OK) {
        return status;
    }

    if (qspi_sr2_before & 0x02U) {
        qspi_sr2_after = qspi_sr2_before;
        return HAL_OK; /* QE already set */
    }

    status = qspi_write_status_reg2(qspi_sr2_before | 0x02U);
    if (status != HAL_OK) {
        return status;
    }

    return qspi_read_status_reg2(&qspi_sr2_after);
}

/* Memory-mapped XIP mode: reads to 0x90000000+ get transparently turned
 * into Quad Output Fast Read (0x6B) transactions by the QSPI peripheral -
 * code/data can be read like normal memory (pointer dereference, memcpy,
 * etc.) without any explicit QSPI command. 8 dummy cycles is what 0x6B
 * needs per the datasheet at these speeds; the timeout counter is left
 * disabled since nothing here needs CS released mid-burst.
 *
 * NOTE: once memory-mapped mode is enabled, indirect-mode commands
 * (qspi_erase_sector/qspi_page_program/qspi_read_data above) won't work
 * again without an HAL_QSPI_Abort() first to drop back out of it - this is
 * meant to be the last QSPI thing done at boot. */
volatile uint8_t  qspi_mmap_enabled = 0;
HAL_StatusTypeDef qspi_mmap_status  = HAL_ERROR;

static void qspi_enable_memory_mapped(void)
{
    QSPI_CommandTypeDef cmd = {0};
    QSPI_MemoryMappedTypeDef mmap_cfg = {0};

    cmd.InstructionMode   = QSPI_INSTRUCTION_1_LINE;
    cmd.Instruction       = 0x6B; /* Quad Output Fast Read */
    cmd.AddressMode       = QSPI_ADDRESS_1_LINE;
    cmd.AddressSize       = QSPI_ADDRESS_24_BITS;
    cmd.AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
    cmd.DummyCycles       = 8;
    cmd.DataMode          = QSPI_DATA_4_LINES;
    cmd.DdrMode           = QSPI_DDR_MODE_DISABLE;
    cmd.DdrHoldHalfCycle  = QSPI_DDR_HHC_ANALOG_DELAY;
    cmd.SIOOMode          = QSPI_SIOO_INST_EVERY_CMD;

    mmap_cfg.TimeOutActivation = QSPI_TIMEOUT_COUNTER_DISABLE;

    qspi_mmap_status  = HAL_QSPI_MemoryMapped(&hqspi, &cmd, &mmap_cfg);
    qspi_mmap_enabled = (qspi_mmap_status == HAL_OK) ? 1 : 0;
}

/* Reads the same sector qspi_flash_selftest() wrote, but this time through
 * the memory-mapped address space (0x90000000 + flash offset) instead of
 * an explicit command - proves XIP genuinely works, not just that
 * HAL_QSPI_MemoryMapped() returned HAL_OK. */
volatile uint8_t qspi_mmap_verify_done   = 0;
volatile uint8_t qspi_mmap_verify_passed = 0;
uint8_t qspi_mmap_readback[QSPI_TEST_PATTERN_LEN];

uint32_t qspi_hal_state_after_mmap = 0xFFFFFFFFU;
uint32_t qspi_mmap_word0 = 0;
uint32_t qspi_mmap_word1 = 0;

/* The QUADSPI memory-mapped AHB interface does not handle single-byte
 * (uint8_t*) accesses correctly - confirmed on hardware: 32-bit-aligned
 * reads of the mapped region return correct data, but a byte-by-byte
 * uint8_t* loop over the identical address range reads back all zeros.
 * Always go through a 32-bit word read and extract the needed byte, same
 * idea as the SRAM's sram_read_u8() (different underlying reason - that
 * one's a genuinely 16-bit-wide physical bus; this is an AHB-interface
 * limitation of the QUADSPI peripheral's memory-mapped mode). */
static inline uint8_t qspi_mmap_read_u8(uint32_t byte_offset)
{
    volatile uint32_t *word_ptr = (volatile uint32_t *)(0x90000000UL + (byte_offset & ~3UL));
    uint32_t word = *word_ptr;
    return (uint8_t)(word >> ((byte_offset & 3UL) * 8U));
}

static uint16_t qspi_mmap_read_u16le(uint32_t byte_offset)
{
    return (uint16_t)(qspi_mmap_read_u8(byte_offset) | ((uint16_t)qspi_mmap_read_u8(byte_offset + 1U) << 8));
}

static uint32_t qspi_mmap_read_u32le(uint32_t byte_offset)
{
    return (uint32_t)qspi_mmap_read_u8(byte_offset)
         | ((uint32_t)qspi_mmap_read_u8(byte_offset + 1U) << 8)
         | ((uint32_t)qspi_mmap_read_u8(byte_offset + 2U) << 16)
         | ((uint32_t)qspi_mmap_read_u8(byte_offset + 3U) << 24);
}

static void qspi_verify_memory_mapped(void)
{
    volatile uint32_t *mmap_word_ptr = (volatile uint32_t *)(0x90000000UL + QSPI_TEST_SECTOR_ADDR);
    uint32_t i;

    qspi_hal_state_after_mmap = (uint32_t)HAL_QSPI_GetState(&hqspi);

    qspi_mmap_word0 = mmap_word_ptr[0];
    qspi_mmap_word1 = mmap_word_ptr[1];

    for (i = 0; i < QSPI_TEST_PATTERN_LEN; i++) {
        qspi_mmap_readback[i] = qspi_mmap_read_u8(QSPI_TEST_SECTOR_ADDR + i);
    }

    qspi_mmap_verify_passed = 1;
    for (i = 0; i < QSPI_TEST_PATTERN_LEN; i++) {
        uint8_t expected = (uint8_t)((i ^ 0xA5U) + 1U);
        if (qspi_mmap_readback[i] != expected) {
            qspi_mmap_verify_passed = 0;
            break;
        }
    }
    qspi_mmap_verify_done = 1;
}

/* WAV playback directly from the QSPI flash via memory-mapped XIP, reading
 * the copy qspi_program_wav_file() wrote there. Goes through
 * qspi_mmap_read_u8/u16le/u32le above rather than direct pointer
 * dereferencing - see the comment on those for why. */
WavInfo qspi_wav_info = {0};

/* Total file size is derived from the RIFF header's own chunk-size field
 * (bytes 4-7, little-endian, = total size - 8), NOT from sd_bytes_read -
 * that variable only gets set when sd_load_file_to_sram() actually ran
 * this boot, which it deliberately doesn't once the flash is already
 * provisioned (see the SDMMC-hang note in main()). This function has to
 * work purely from what's in the flash, with or without the SD card. */
uint32_t qspi_wav_file_size = 0;

static void qspi_wav_parse_header(void)
{
    uint32_t pos = 12U; /* skip "RIFF" + size(4) + "WAVE" */
    uint8_t have_fmt = 0;

    qspi_wav_info.valid = 0;

    if (qspi_mmap_read_u8(0) != 'R' || qspi_mmap_read_u8(1) != 'I' ||
        qspi_mmap_read_u8(2) != 'F' || qspi_mmap_read_u8(3) != 'F') {
        return;
    }
    if (qspi_mmap_read_u8(8) != 'W' || qspi_mmap_read_u8(9) != 'A' ||
        qspi_mmap_read_u8(10) != 'V' || qspi_mmap_read_u8(11) != 'E') {
        return;
    }

    qspi_wav_file_size = qspi_mmap_read_u32le(4U) + 8U;
    if (qspi_wav_file_size < 44U || qspi_wav_file_size > 16UL * 1024UL * 1024UL) {
        return; /* implausible size - corrupt/blank flash, bail rather than read garbage forever */
    }

    while (pos + 8U <= qspi_wav_file_size) {
        uint8_t id0 = qspi_mmap_read_u8(pos);
        uint8_t id1 = qspi_mmap_read_u8(pos + 1U);
        uint8_t id2 = qspi_mmap_read_u8(pos + 2U);
        uint8_t id3 = qspi_mmap_read_u8(pos + 3U);
        uint32_t chunk_size = qspi_mmap_read_u32le(pos + 4U);
        uint32_t chunk_data = pos + 8U;

        if (id0 == 'f' && id1 == 'm' && id2 == 't' && id3 == ' ') {
            qspi_wav_info.num_channels    = qspi_mmap_read_u16le(chunk_data + 2U);
            qspi_wav_info.sample_rate     = qspi_mmap_read_u32le(chunk_data + 4U);
            qspi_wav_info.bits_per_sample = qspi_mmap_read_u16le(chunk_data + 14U);
            have_fmt = 1;
        } else if (id0 == 'd' && id1 == 'a' && id2 == 't' && id3 == 'a') {
            qspi_wav_info.data_offset = chunk_data;
            qspi_wav_info.data_size = (chunk_data + chunk_size > qspi_wav_file_size)
                                       ? (qspi_wav_file_size - chunk_data) : chunk_size;
            if (have_fmt && qspi_wav_info.num_channels >= 1U && qspi_wav_info.num_channels <= 2U &&
                qspi_wav_info.bits_per_sample == 16U) {
                qspi_wav_info.valid = 1;
            }
            return;
        }

        pos = chunk_data + chunk_size + (chunk_size & 1U);
    }
}

volatile uint8_t  force_qspi_wav_playback = 1;
volatile uint32_t qspi_wav_play_pos_bytes = 0;

/* Both -> Left -> Right -> Both ... cycling: each phase plays one complete
 * pass through the file (detected via the play-position wrapping back to
 * 0), then advances output_channel to the next phase and keeps looping
 * forever. Reuses output_channel/Audio_SetChannel*() directly, so this
 * plays nicely with fill_audio_half()'s existing channel-mixing logic
 * without needing any separate state. Default on - set to 0 in the
 * debugger to go back to static "both ears" playback instead. */
volatile uint8_t force_channel_cycle_mode = 1;

static void channel_cycle_advance(void)
{
    switch (output_channel) {
        case AUDIO_CH_BOTH:  Audio_SetChannelLeft();  break;
        case AUDIO_CH_LEFT:  Audio_SetChannelRight(); break;
        case AUDIO_CH_RIGHT: default: Audio_SetChannelBoth(); break;
    }
}

static void fill_qspi_wav_half(uint32_t half)
{
    int32_t *dst = &dbl_buffer[half * DBLBUF_HALF_LEN];
    uint32_t bytes_per_frame = (uint32_t)qspi_wav_info.num_channels * 2U;

    for (uint32_t i = 0; i < DBLBUF_HALF_LEN; i += 2)
    {
        uint32_t sample_addr = qspi_wav_info.data_offset + qspi_wav_play_pos_bytes;
        int16_t left16 = (int16_t)qspi_mmap_read_u16le(sample_addr);
        int16_t right16 = (qspi_wav_info.num_channels == 2U)
                           ? (int16_t)qspi_mmap_read_u16le(sample_addr + 2U)
                           : left16;

        dst[i]     = (int32_t)left16  << 16;
        dst[i + 1] = (int32_t)right16 << 16;

        qspi_wav_play_pos_bytes += bytes_per_frame;
        if (qspi_wav_play_pos_bytes >= qspi_wav_info.data_size) {
            qspi_wav_play_pos_bytes = 0;
            if (force_channel_cycle_mode) {
                channel_cycle_advance();
            }
        }
    }
}
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_BDMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_SAI4_Init(void);
static void MX_FMC_Init(void);
static void MX_SDMMC1_SD_Init(void);
static void MX_QUADSPI_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */
/* USER CODE BEGIN Boot_Mode_Sequence_0 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  int32_t timeout;
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_0 */

/* USER CODE BEGIN Boot_Mode_Sequence_1 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  /* Wait until CPU2 boots and enters in stop mode or timeout*/
  timeout = 0xFFFF;
  while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) != RESET) && (timeout-- > 0));
  if ( timeout < 0 )
  {
  Error_Handler();
  }
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();
/* USER CODE BEGIN Boot_Mode_Sequence_2 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
/* When system initialization is finished, Cortex-M7 will release Cortex-M4 by means of
HSEM notification */
/*HW semaphore Clock enable*/
__HAL_RCC_HSEM_CLK_ENABLE();
/*Take HSEM */
HAL_HSEM_FastTake(HSEM_ID_0);
/*Release HSEM in order to notify the CPU2(CM4)*/
HAL_HSEM_Release(HSEM_ID_0,0);
/* wait until CPU2 wakes up from stop mode */
timeout = 0xFFFF;
while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) == RESET) && (timeout-- > 0));
if ( timeout < 0 )
{
Error_Handler();
}
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_2 */

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_BDMA_Init();
  MX_I2C1_Init();
  MX_SAI4_Init();
  MX_FMC_Init();
  /* MX_SDMMC1_SD_Init()/MX_FATFS_Init() moved out of the fixed init block,
   * below in USER CODE 2, called ONLY if the QSPI flash doesn't already
   * have a valid file - HAL_SD_Init() genuinely hangs (confirmed on
   * hardware, 2.5+ minutes and counting) when no SD card is physically
   * present, and calling it unconditionally here would block boot forever
   * on every startup once the card is removed for good. Gets reverted to
   * the unconditional calls by CubeMX regen (this is the fixed init block,
   * not a USER CODE section) - reapply this move after any regen. */
  MX_QUADSPI_Init();
  /* USER CODE BEGIN 2 */

  /* Verify the external SRAM before anything else - check sram_test_passed
   * / sram_test_errors / sram_test_first_fail_* in the debugger. */
  sram_selftest();

  /* Verify the QSPI flash responds at all before anything quad-mode - check
   * qspi_jedec_id / qspi_jedec_id_matches in the debugger. */
  qspi_read_jedec_id();

  /* Erase/write/read-back self-test - only bother if the chip is genuinely
   * there (ID matched), no point hammering erase/write commands otherwise.
   * Check qspi_test_passed / qspi_test_done / qspi_test_first_fail_* in the
   * debugger. */
  if (qspi_jedec_id_matches) {
      qspi_flash_selftest();
  }

  /* Check whether the flash already has a valid WAV file from a previous
   * boot, BEFORE touching the SD card at all. This has to come first: the
   * SD card detect line (PD3) is unreliable (see fatfs_platform.c), so
   * BSP_PlatformIsDetected() is hard-wired to always report "present" -
   * meaning sd_load_file_to_sram() will always attempt real card
   * communication whether or not a card is actually plugged in, and with
   * no card physically present at all (not just undetected), that
   * communication attempt can take a long time / never cleanly resolve.
   * Checking the flash first and skipping the SD card path entirely once
   * it's already provisioned is what makes it safe to run with the card
   * physically removed. */
  if (qspi_test_passed) {
      qspi_check_existing_wav();
  }

  /* Bring up SDMMC1/FATFS and load a file from the SD card into SRAM - only
   * attempted if the flash doesn't already have a valid file (see above).
   * MX_SDMMC1_SD_Init() itself is what hangs with no card present, so it's
   * critical this whole block, not just sd_load_file_to_sram(), stays
   * behind this check. Check sd_load_passed / sd_mount_result /
   * sd_open_result / sd_read_result in the debugger. */
  if (!qspi_flash_has_existing_wav) {
      MX_SDMMC1_SD_Init();
      MX_FATFS_Init();
      sd_load_file_to_sram();
  }

  /* Copy the WAV file (already loaded into SRAM from the SD card above)
   * into the QSPI flash, so it can be played back from there instead of
   * SRAM. Only bother if: the self-test proved erase/program actually
   * work, the SD card load actually succeeded (so there's no card, or a
   * card with no/wrong file, this is silently skipped rather than erasing
   * flash with nothing to replace it), AND the flash doesn't already have
   * a valid file from an earlier provisioning run (avoids pointless
   * re-erase/re-program - and pointless flash wear - on every boot).
   * Check qspi_program_done / qspi_program_passed / qspi_program_erase_status
   * / qspi_program_write_status in the debugger. */
  if (qspi_test_passed && sd_load_passed && !qspi_flash_has_existing_wav) {
      qspi_program_wav_file();
      /* Diagnostic: verify via indirect mode (already proven reliable by
       * the self-test) what's really at flash address 0, before
       * memory-mapped mode potentially masks/changes the picture. Must
       * happen here - indirect commands stop working once memory-mapped
       * mode is enabled further down. */
      qspi_program_verify_status = qspi_read_data(QSPI_WAV_FLASH_ADDR, qspi_program_verify_buf, 16U);
      qspi_program_verify_errorcode = HAL_QSPI_GetError(&hqspi);
      qspi_program_verify_hal_state = (uint32_t)HAL_QSPI_GetState(&hqspi);
  }

  /* Enable memory-mapped XIP and verify it reads back the same pattern the
   * self-test just wrote - check qspi_mmap_enabled / qspi_mmap_verify_passed
   * / qspi_sr2_before / qspi_sr2_after in the debugger. This must be the
   * last QSPI *command* operation at boot (see the note on
   * qspi_enable_memory_mapped()) - qspi_wav_parse_header() right after is
   * fine, it's a plain memory read once mapped, not an indirect command.
   * Parse whatever's in flash unconditionally (not gated on qspi_program_passed) -
   * the flash is non-volatile, so content from an earlier boot's
   * provisioning is just as valid as something written this boot, and this
   * is exactly the path that has to work with the SD card removed. */
  if (qspi_test_passed) {
      qspi_qe_enable_status = qspi_ensure_quad_enable();
      if (qspi_qe_enable_status == HAL_OK) {
          qspi_enable_memory_mapped();
          if (qspi_mmap_enabled) {
              qspi_verify_memory_mapped();
              qspi_wav_parse_header();
          }
      }
  }

  /* Configure TAC5212 codec FIRST (must be ready before audio starts) */
  codec_init_result = TAC5212_Init(&hi2c1);
  if (codec_init_result != HAL_OK) {
      Error_Handler();
  }

  reg_1a_readback = TAC5212_ReadReg(&hi2c1, 0x1A);
  reg_76_readback = TAC5212_ReadReg(&hi2c1, 0x76);
  reg_78_readback = TAC5212_ReadReg(&hi2c1, 0x78);
  reg_28_readback = TAC5212_ReadReg(&hi2c1, 0x28);
  reg_29_readback = TAC5212_ReadReg(&hi2c1, 0x29);

  fill_audio_half(0);
  fill_audio_half(1);

  if (HAL_SAI_Transmit_DMA(&hsai_BlockA4, (uint8_t *)dbl_buffer, DBLBUF_TOTAL_LEN) == HAL_OK) {
      sai_started = 1;
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  if (fill_half == 0) {
	      fill_half = 0xFF;
	      fill_audio_half(0);
	  } else if (fill_half == 1) {
	      fill_half = 0xFF;
	      fill_audio_half(1);
	  }
	  loop_counter++;
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 24;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 25;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00602173;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief QUADSPI Initialization Function
  * @param None
  * @retval None
  */
static void MX_QUADSPI_Init(void)
{

  /* USER CODE BEGIN QUADSPI_Init 0 */

  /* USER CODE END QUADSPI_Init 0 */

  /* USER CODE BEGIN QUADSPI_Init 1 */

  /* USER CODE END QUADSPI_Init 1 */
  /* QUADSPI parameter configuration*/
  hqspi.Instance = QUADSPI;
  hqspi.Init.ClockPrescaler = 255;
  hqspi.Init.FifoThreshold = 1;
  hqspi.Init.SampleShifting = QSPI_SAMPLE_SHIFTING_NONE;
  hqspi.Init.FlashSize = 23;
  hqspi.Init.ChipSelectHighTime = QSPI_CS_HIGH_TIME_1_CYCLE;
  hqspi.Init.ClockMode = QSPI_CLOCK_MODE_0;
  hqspi.Init.FlashID = QSPI_FLASH_ID_1;
  hqspi.Init.DualFlash = QSPI_DUALFLASH_DISABLE;
  if (HAL_QSPI_Init(&hqspi) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN QUADSPI_Init 2 */

  /* USER CODE END QUADSPI_Init 2 */

}

/**
  * @brief SAI4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SAI4_Init(void)
{

  /* USER CODE BEGIN SAI4_Init 0 */

  /* USER CODE END SAI4_Init 0 */

  /* USER CODE BEGIN SAI4_Init 1 */

  /* USER CODE END SAI4_Init 1 */
  hsai_BlockA4.Instance = SAI4_Block_A;
  hsai_BlockA4.Init.AudioMode = SAI_MODEMASTER_TX;
  hsai_BlockA4.Init.Synchro = SAI_ASYNCHRONOUS;
  hsai_BlockA4.Init.OutputDrive = SAI_OUTPUTDRIVE_DISABLE;
  hsai_BlockA4.Init.NoDivider = SAI_MASTERDIVIDER_ENABLE;
  hsai_BlockA4.Init.MckOverSampling = SAI_MCK_OVERSAMPLING_DISABLE;
  hsai_BlockA4.Init.FIFOThreshold = SAI_FIFOTHRESHOLD_EMPTY;
  hsai_BlockA4.Init.AudioFrequency = SAI_AUDIO_FREQUENCY_48K;
  hsai_BlockA4.Init.SynchroExt = SAI_SYNCEXT_DISABLE;
  hsai_BlockA4.Init.MonoStereoMode = SAI_STEREOMODE;
  hsai_BlockA4.Init.CompandingMode = SAI_NOCOMPANDING;
  hsai_BlockA4.Init.TriState = SAI_OUTPUT_NOTRELEASED;
  if (HAL_SAI_InitProtocol(&hsai_BlockA4, SAI_I2S_STANDARD, SAI_PROTOCOL_DATASIZE_32BIT, 2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SAI4_Init 2 */

  /* USER CODE END SAI4_Init 2 */

}

/**
  * @brief SDMMC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SDMMC1_SD_Init(void)
{

  /* USER CODE BEGIN SDMMC1_Init 0 */

  /* USER CODE END SDMMC1_Init 0 */

  /* USER CODE BEGIN SDMMC1_Init 1 */

  /* USER CODE END SDMMC1_Init 1 */
  hsd1.Instance = SDMMC1;
  hsd1.Init.ClockEdge = SDMMC_CLOCK_EDGE_RISING;
  hsd1.Init.ClockPowerSave = SDMMC_CLOCK_POWER_SAVE_DISABLE;
  hsd1.Init.BusWide = SDMMC_BUS_WIDE_4B;
  /* Enabled to prevent SDMMC RX FIFO overrun during block reads - confirmed
   * on hardware: reads failed with HAL_SD_ERROR_RX_OVERRUN with flow control
   * disabled. Hardware flow control lets the SDMMC peripheral throttle the
   * card's data output based on FIFO fill level instead of relying on the
   * IDMA always keeping up. Gets reverted by CubeMX regen - reapply here if
   * SD reads start failing again after a regen. */
  hsd1.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
  hsd1.Init.ClockDiv = 0;
  if (HAL_SD_Init(&hsd1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SDMMC1_Init 2 */

  /* USER CODE END SDMMC1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_BDMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_BDMA_CLK_ENABLE();

  /* DMA interrupt init */
  /* BDMA_Channel0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(BDMA_Channel0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(BDMA_Channel0_IRQn);

}

/* FMC initialization function */
void MX_FMC_Init(void)
{

  /* USER CODE BEGIN FMC_Init 0 */

  /* USER CODE END FMC_Init 0 */

  FMC_NORSRAM_TimingTypeDef Timing = {0};

  /* USER CODE BEGIN FMC_Init 1 */

  /* USER CODE END FMC_Init 1 */

  /** Perform the SRAM1 memory initialization sequence
  */
  hsram1.Instance = FMC_NORSRAM_DEVICE;
  hsram1.Extended = FMC_NORSRAM_EXTENDED_DEVICE;
  /* hsram1.Init */
  hsram1.Init.NSBank = FMC_NORSRAM_BANK1;
  hsram1.Init.DataAddressMux = FMC_DATA_ADDRESS_MUX_DISABLE;
  hsram1.Init.MemoryType = FMC_MEMORY_TYPE_SRAM;
  hsram1.Init.MemoryDataWidth = FMC_NORSRAM_MEM_BUS_WIDTH_16;
  hsram1.Init.BurstAccessMode = FMC_BURST_ACCESS_MODE_DISABLE;
  hsram1.Init.WaitSignalPolarity = FMC_WAIT_SIGNAL_POLARITY_LOW;
  hsram1.Init.WaitSignalActive = FMC_WAIT_TIMING_BEFORE_WS;
  hsram1.Init.WriteOperation = FMC_WRITE_OPERATION_ENABLE;
  hsram1.Init.WaitSignal = FMC_WAIT_SIGNAL_DISABLE;
  hsram1.Init.ExtendedMode = FMC_EXTENDED_MODE_DISABLE;
  hsram1.Init.AsynchronousWait = FMC_ASYNCHRONOUS_WAIT_DISABLE;
  hsram1.Init.WriteBurst = FMC_WRITE_BURST_DISABLE;
  hsram1.Init.ContinuousClock = FMC_CONTINUOUS_CLOCK_SYNC_ONLY;
  hsram1.Init.WriteFifo = FMC_WRITE_FIFO_ENABLE;
  hsram1.Init.PageSize = FMC_PAGE_SIZE_NONE;
  /* Timing */
  Timing.AddressSetupTime = 2;
  Timing.AddressHoldTime = 15;
  Timing.DataSetupTime = 5;
  Timing.BusTurnAroundDuration = 2;
  Timing.CLKDivision = 16;
  Timing.DataLatency = 17;
  Timing.AccessMode = FMC_ACCESS_MODE_A;
  /* ExtTiming */

  if (HAL_SRAM_Init(&hsram1, &Timing, NULL) != HAL_OK)
  {
    Error_Handler( );
  }

  /* USER CODE BEGIN FMC_Init 2 */

  /* USER CODE END FMC_Init 2 */
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin : SD_CARD_DET_Pin */
  GPIO_InitStruct.Pin = SD_CARD_DET_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(SD_CARD_DET_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_SAI_TxHalfCpltCallback(SAI_HandleTypeDef *hsai)
{
    if (hsai->Instance == hsai_BlockA4.Instance) {
        fill_half = 0;  /* signal main loop to fill first half */
    }
}

void HAL_SAI_TxCpltCallback(SAI_HandleTypeDef *hsai)
{
    if (hsai->Instance == hsai_BlockA4.Instance) {
        fill_half = 1;  /* signal main loop to fill second half */
    }
}

/* If this fires, HAL detected a SAI-level error (e.g. FIFO underrun) and
 * very likely aborted the DMA stream internally, which would explain
 * playback stopping dead while the CPU keeps running. */
volatile uint32_t sai_error_code = 0xFFFFFFFF;
volatile uint8_t sai_error_occurred = 0;

void HAL_SAI_ErrorCallback(SAI_HandleTypeDef *hsai)
{
    if (hsai->Instance == hsai_BlockA4.Instance) {
        sai_error_code = HAL_SAI_GetError(hsai);
        sai_error_occurred = 1;
    }
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
