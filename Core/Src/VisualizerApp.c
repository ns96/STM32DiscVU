#include "VisualizerApp.h"
#include "SimpleFFT.h"
#include "FSKModem.h"
#include "DatabaseManager.h"
#include "heat565.h"
#include "stm32746g_discovery_lcd.h"
#include "stm32746g_discovery_ts.h"
#include "stm32746g_discovery_audio.h"
#include "stm32746g_discovery_sd.h"
#include "cmsis_os.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include "fatfs.h" // Required for DCT File Mapping
#include "WiFiApp.h"

int g_HeaderView = 0; // 0: System Stats, 1: Wi-Fi Info

// --- DCT Mapping Helper State (RAM Based) ---
typedef struct {
    int totalTime;
    char hash[12]; // 10 chars + null + padding
    char fullLine[32]; // Original record (e.g. DCT2A_1_c1176104dd_320_320)
} SideMapEntry;

// SDRAM Layout:
// FB: 0xC0000000 (Layer 1)
// FB: 0xC0100000 (Layer 2)
// WF: 0xC0200000 (Waterfall - 384KB)
// ... Gap ...
// Side A Map: 0xC0300000 (Allocated 1MB)
// Side B Map: 0xC0400000 (Allocated 1MB)
// Audio DB:   0xC0500000 (Allocated remaining)

#define SIDE_MAP_A_ADDR  ((SideMapEntry*)0xC0300000)
#define SIDE_MAP_B_ADDR  ((SideMapEntry*)0xC0400000)
#define MAX_SIDE_MAP_ENTRIES 20000 // Increased from 10k to 20k (320KB usage per side)

static int g_SideACount = 0;
static int g_SideBCount = 0;
static int g_CachedTotalTime = -1;
static char g_CachedHash[16];

// Helper to load a side file into SDRAM (with Binary Cache)
static int LoadSideMap(char side, SideMapEntry* mapAddr) {
    char pathBin[32];
    snprintf(pathBin, sizeof(pathBin), "/side%c.bin", side);
    
    FIL file;
    // 1. Try Binary Map first (Fast)
    if (f_open(&file, pathBin, FA_READ) == FR_OK) {
        uint32_t fsize = f_size(&file);
        if (fsize > 0 && (fsize % sizeof(SideMapEntry)) == 0) {
            printf("[DCT] Loading Binary Side %c map...\r\n", side);
            UINT br;
            if (f_read(&file, mapAddr, fsize, &br) == FR_OK && br == fsize) {
                f_close(&file);
                return br / sizeof(SideMapEntry);
            }
        }
        f_close(&file);
    }

    // 2. Fallback to Text Map (Original Logic)
    char pathTxt[32];
    snprintf(pathTxt, sizeof(pathTxt), "/side%c.txt", side);
    
    // Fallback: Try lowercase if uppercase fails
    if (f_open(&file, pathTxt, FA_READ) != FR_OK) {
        char sideLower = (side >= 'A' && side <= 'Z') ? (side + 32) : side;
        snprintf(pathTxt, sizeof(pathTxt), "/side%c.txt", sideLower);
        if (f_open(&file, pathTxt, FA_READ) != FR_OK) {
            printf("[DCT] Failed to open %s\r\n", pathTxt);
            return 0;
        }
    }
    
    printf("[DCT] Parsing %s into SDRAM...\r\n", pathTxt);
    
    char lineBuf[128];
    int count = 0;
    while (f_gets(lineBuf, sizeof(lineBuf), &file) && count < MAX_SIDE_MAP_ENTRIES) {
        if (strlen(lineBuf) < 20) continue;

        // Manual Tokenize
        char* p = lineBuf;
        int underscores = 0;
        char* hashStart = NULL;
        char* totalStart = NULL;
        
        while (*p) {
            if (*p == '_') {
                underscores++;
                if (underscores == 2) hashStart = p + 1;
                else if (underscores == 4) totalStart = p + 1;
            }
            p++;
        }
        
        if (hashStart && totalStart) {
            char rawLine[32];
            strncpy(rawLine, lineBuf, sizeof(rawLine));
            rawLine[sizeof(rawLine)-1] = 0;
            // Clean newline for rawLine
            char* nl = strpbrk(rawLine, "\r\n");
            if (nl) *nl = 0;

            char* hEnd = hashStart; while (*hEnd != '_' && *hEnd != 0) hEnd++; *hEnd = 0;
            char* tEnd = totalStart; while (*tEnd >= '0' && *tEnd <= '9') tEnd++; *tEnd = 0;
            
            if (strlen(hashStart) <= 10) {
                mapAddr[count].totalTime = atoi(totalStart);
                strncpy(mapAddr[count].hash, hashStart, 11);
                strncpy(mapAddr[count].fullLine, rawLine, 32);
                count++;
            }
        }
    }
    f_close(&file);
    printf("[DCT] Parsed %d entries.\r\n", count);
    
    return count;
}

// Helper to find the "Real" Audio ID and Full Line from SDRAM
static bool GetMappedRecord(char side, int totalTime, char* outHash, char* outFullLine) {
    // 1. Check Cache
    if (totalTime == g_CachedTotalTime && g_CachedHash[0] != 0) {
        strcpy(outHash, g_CachedHash);
        // Cache fullLine as well? For now we just re-search if needed, but it's already in the struct.
    }

    SideMapEntry* map = (side == 'A' || side == 'a') ? SIDE_MAP_A_ADDR : SIDE_MAP_B_ADDR;
    int count = (side == 'A' || side == 'a') ? g_SideACount : g_SideBCount;
    
    if (count == 0) return false;

    int low = 0, high = count - 1;
    while (low <= high) {
        int mid = low + (high - low) / 2;
        if (map[mid].totalTime == totalTime) {
            strcpy(outHash, map[mid].hash);
            if (outFullLine) strcpy(outFullLine, map[mid].fullLine);
            // Update Cache
            g_CachedTotalTime = totalTime;
            strcpy(g_CachedHash, outHash);
            return true;
        }
        if (map[mid].totalTime < totalTime) low = mid + 1;
        else high = mid - 1;
    }
    
    return false;
}

// --- FSK Debug & Config ---
static float g_BaudRates[] = {300.0f, 600.0f, 1200.0f};
static int g_BaudIdx = 2; // Default to 1200
float g_BaudRate = 1200.0f;
bool g_FSKProportionalMode = false; // Default: deactivated (standard Bell frequencies)
static uint32_t g_LastDebugTime = 0;
float g_MaxSignalLevel = 0.0f;

// --- FSK Audio Output FIFO ---
#define FSK_FIFO_SIZE 131072
// Map the colossal 262KB FIFO to unused external SDRAM at 0xC0300000 to save internal SRAM
#define g_FSK_FIFO ((int16_t*)0xC0300000)
static volatile uint32_t g_FSK_FIFO_ReadIdx = 0;
static volatile uint32_t g_FSK_FIFO_WriteIdx = 0;

void FSK_FIFO_Push(int16_t sample) {
    uint32_t next = (g_FSK_FIFO_WriteIdx + 1) % FSK_FIFO_SIZE;
    if (next != g_FSK_FIFO_ReadIdx) {
        g_FSK_FIFO[g_FSK_FIFO_WriteIdx] = sample;
        g_FSK_FIFO_WriteIdx = next;
    }
}

int16_t FSK_FIFO_Pop(void) {
    if (g_FSK_FIFO_ReadIdx == g_FSK_FIFO_WriteIdx) return 0;
    int16_t sample = g_FSK_FIFO[g_FSK_FIFO_ReadIdx];
    g_FSK_FIFO_ReadIdx = (g_FSK_FIFO_ReadIdx + 1) % FSK_FIFO_SIZE;
    return sample;
}

void FSK_FIFO_Reset(void) {
    g_FSK_FIFO_ReadIdx = 0;
    g_FSK_FIFO_WriteIdx = 0;
}

void addFSKChar(char c);
void addFSKDisplayChar(char c);
void addFSKDisplayString(const char* s);

// --- access to the BSP LTDC handle for double-buffering hack ---
extern LTDC_HandleTypeDef hLtdcHandler;
extern DMA2D_HandleTypeDef hdma2d;

// --- DMA2D Helper Prototypes ---
static void FillRectDMA2D(uint32_t* fb, int x, int y, int w, int h, uint32_t color);
static void CopyBlockDMA2D(uint32_t* src, uint32_t* dst, int width, int height);

// --- Global State ---
bool g_ShowSpectrum = true;
bool g_ShowVUMeter = true;
bool g_ShowWaterfall = false;
bool g_SimulationMode = true;
bool g_InputLineIn = false;
bool g_EnablePeakHold = true;
bool g_ShowFSK = false;
bool g_ShowPCMF1 = false;
bool g_ShowFSKEncode = false;
char g_EncodeSide = 'A';
int g_EncodeDuration = 45;
volatile bool g_IsEncoding = false;
int g_EncodeSeconds = 0;
uint32_t g_LastEncodeTick = 0;
FSK_Modem g_TxModem;
int g_SpectrumMode = 0;

// Spectrum charts: 0..3 are the analyser views, 4 is the live waveform.
#define SPECTRUM_MODE_SCOPE 4
#define SPECTRUM_MODES     5

// Right third of the visualiser band freezes the spectrum chart. It freezes the SOURCE
// data, not the pixels: the band is triple buffered, so freezing rendered pixels would
// flicker between three different stale frames as the buffers cycle.
static bool g_SpecHold = false;
static bool SpecFrozen(void) { return g_SpecHold && g_ShowSpectrum; }

static const int splitX = 240;
static void UpdateFSKEncode(void);
static void drawPCMF1(void);

// PCM-F1 State
#define PCMF1_RING_SIZE 2048
static int16_t g_PCMF1_RingL[PCMF1_RING_SIZE];
static int16_t g_PCMF1_RingR[PCMF1_RING_SIZE];
static uint32_t g_PCMF1_RingIdx = 0;
static uint16_t enc_hist_w[128][6] = {{0}};
static uint16_t enc_hist_p[128] = {0};
static uint16_t enc_hist_q[128] = {0};
static uint32_t global_enc_line = 0;

// --- Aesthetics Settings ---
bool g_EnableAesthetics = true;

// EMA filter state for each of the 62 ISO bands. Max bands is 62.
static float g_BarLevels[62] = {0.0f};

// A-Weighting curve approximations scaled for the 62 bands.
// Attenuates sub-bass (bands 0-10), neutral lower-mids, boosts upper-mids (bands 30-50), attenuates extreme highs.
static const float g_AWeightingCurve[62] = {
    0.10f, 0.12f, 0.15f, 0.18f, 0.22f, 0.26f, 0.31f, 0.36f, 0.42f, 0.49f, // 1-10 (Sub-bass: heavy cut)
    0.56f, 0.64f, 0.72f, 0.81f, 0.90f, 0.99f, 1.09f, 1.19f, 1.29f, 1.39f, // 11-20 (Bass: moderate cut to neutral)
    1.49f, 1.58f, 1.67f, 1.76f, 1.84f, 1.91f, 1.98f, 2.05f, 2.11f, 2.16f, // 21-30 (Low-mids to mids: smooth boost)
    2.21f, 2.25f, 2.28f, 2.30f, 2.32f, 2.34f, 2.35f, 2.36f, 2.36f, 2.35f, // 31-40 (Upper-mids: peak sensitivity)
    2.34f, 2.32f, 2.29f, 2.25f, 2.20f, 2.14f, 2.08f, 2.00f, 1.92f, 1.83f, // 41-50 (Highs: gentle roll-off)
    1.73f, 1.62f, 1.50f, 1.38f, 1.25f, 1.11f, 0.97f, 0.82f, 0.66f, 0.50f, // 51-60 (Upper highs: steeper roll-off)
    0.33f, 0.15f // 61-62 (Air: cut)
};

// --- Spectrum Colors (Customizable) ---
#define COLOR_SPEC_L  LCD_COLOR_YELLOW
#define COLOR_SPEC_R  LCD_COLOR_RED

// --- UI Layout ---
#define UI_HEADER_H      30
#define UI_VIZ_TOP       30
#define UI_VIZ_BOTTOM    230
#define UI_FOOTER_Y      230

// --- Global System Tuning ---
// Baud Correction: If the measured baud rate is off, adjust this factor.
// Example: If measured baud is 5% high (e.g. 1260 instead of 1200), set this to 1.05f.
// Example: If measured baud is 5% low (e.g. 1140 instead of 1200), set this to 0.95f.
float g_BaudCorrectionFactor = 1.01f; 

// --- Optimization / Sensitivity Settings ---
float g_SpectrumGain = 6.0f;
float g_WaterfallGain = 6.0f; 
float g_MicGain = 24.0f;      // Standard gain for microphones
float g_LineInGain = 0.75f;   // lower default gain for line-in
float g_AudioGain = 24.0f;    // Active gain used in processing
float g_VUGain = 2.0f;
float g_PeakDecay = 10.0f;     // Pixels per frame to fall
float g_VUDecay = 0.80f;      // Exponential fall per frame (0.80-0.90 for fast response)
float g_FSKGain = 10.0f;       // Boost for FSK processing (5.0-10.0 typical)
int g_PeakHoldFrames = 5;    // Frames to hold peak before falling
static float vu_gain_vals[] = {0.5f, 1.0f, 2.0f, 4.0f, 8.0f};
static const char* vu_gain_texts[] = {"x0.5", "x1", "x2", "x4", "x8"};
static int vu_gain_idx = 2; // Default to 2.0
static bool g_GainAlwaysActive = true;
float g_PCMF1Gain = 1.0f;

static void updateActiveGain() {
    if (g_ShowVUMeter) {
        g_VUGain = vu_gain_vals[vu_gain_idx];
    } else if (g_ShowSpectrum) {
        g_SpectrumGain = 3.0f * vu_gain_vals[vu_gain_idx];
    } else if (g_ShowWaterfall) {
        if (g_ShowPCMF1) {
            g_PCMF1Gain = vu_gain_vals[vu_gain_idx] / 2.0f;
        } else {
            g_WaterfallGain = 3.0f * vu_gain_vals[vu_gain_idx];
        }
    }
}

// --- Buffers & Double Buffering State ---
// Triple buffering. Each ARGB8888 480x272 frame needs 522,240 bytes, so a 512 KB stride
// fits three buffers inside the first 2 MB of SDRAM, safely below the waterfall ring at
// 0xC0200000 (which is why FB_STRIDE is deliberately not used for the waterfall address).
// With three buffers the buffer being rendered is never the one on screen, so the render
// loop no longer has to stall waiting for vertical blanking.
#define FB_STRIDE (512u * 1024u)
#define FB_COUNT  3
static uint32_t fb_addresses[FB_COUNT] = {
    LCD_FB_START_ADDRESS,
    LCD_FB_START_ADDRESS + FB_STRIDE,
    LCD_FB_START_ADDRESS + 2u * FB_STRIDE
};
#define WFALL_FB_ADDRESS (LCD_FB_START_ADDRESS + 2 * LCD_FB_OFFSET)
#define WFALL_WIDTH  480
#define WFALL_HEIGHT 200 // UI_FOOTER_Y - UI_HEADER_H
static int g_WfallHead = 0; // Circular buffer head pointer
static int front_buffer_idx = 0;

// --- CPU Load State ---
extern volatile uint32_t g_IdleTicks;
static uint32_t cpu_baseline = 0;
static uint32_t last_idle_val = 0;
static uint32_t last_cpu_tick = 0;
int current_cpu_load = 0;

// --- Frame Timing / Frame-Rate-Independent Animation ---
// Every animation constant in this file (bar attack/decay, peak decay, peak-hold
// length, VU decay, waterfall scroll, simulation speed) is stored as a "per rendered
// frame" value. They were tuned for the ~30 fps loop that the fixed osDelay() calls in
// StartDefaultTask used to produce. Now that the loop runs at the panel refresh rate
// they are rescaled by the measured frame period so the on-screen motion is unchanged.
//
// ANIM_REF_FRAME_MS is the frame period those constants were tuned at. It is the ONE
// knob to adjust if the animation now feels faster or slower than before:
//     33 ms = 30 fps (default)   25 ms = 40 fps   20 ms = 50 fps   17 ms = 60 fps
#define ANIM_REF_FRAME_MS 33.0f

static uint32_t g_LastFrameTick = 0;
static float    g_FrameDtMs     = ANIM_REF_FRAME_MS; // measured frame period, milliseconds
static float    g_AnimScale     = 1.0f;              // g_FrameDtMs / ANIM_REF_FRAME_MS
static float    g_AlphaAttack   = 0.70f;             // spectrum bar attack, frame-rate corrected
static float    g_AlphaDecay    = 0.10f;             // spectrum bar decay,  frame-rate corrected
static float    g_VUDecayScaled = 0.80f;             // VU meter decay,     frame-rate corrected

// --- Temporary frame-stage profiler -------------------------------------------
// Accumulates microseconds per stage and reports them once per second, so frame-rate
// work is driven by measurements rather than guesses. Safe to delete when done.
// The reported numbers are TOTALS PER SECOND (not per frame): if they add up to far
// less than 1000000 the loop is waiting on something, not short of CPU.
enum {
    PROF_TOUCH = 0, PROF_CLEAR, PROF_FFT,
    PROF_VIZWAIT, PROF_VIZ, PROF_HDRFILL, PROF_HDRPRINT, PROF_HDRTEXT,
    PROF_VU, PROF_BTN, PROF_FLIP, PROF_MAIN, PROF_COUNT
};
static uint32_t g_ProfAcc[PROF_COUNT];
static uint32_t g_ProfMark = 0;
static uint32_t g_ProfCyclesPerUs = 216;
static bool     g_ProfEnabled = false;

static inline void ProfBegin(void) {
    if (g_ProfEnabled) g_ProfMark = DWT->CYCCNT;
}
static inline void ProfStage(int i) {
    if (!g_ProfEnabled) return;
    uint32_t now = DWT->CYCCNT;
    g_ProfAcc[i] += (now - g_ProfMark);
    g_ProfMark = now;
}

// Called from the main loop with the cycles spent OUTSIDE Visualizer_Update(), so the
// frame period can be fully accounted for. Anything left over after this is elsewhere
// (ISRs, other FreeRTOS tasks).
void Visualizer_ProfMain(uint32_t cycles) {
    g_ProfAcc[PROF_MAIN] += cycles;
}

// --- Audio / Viz State ---
static float vReal[FFT_SIZE];
static float vImag[FFT_SIZE];
static float vRealFFT[FFT_SIZE];
static float vImagFFT[FFT_SIZE];

// Separate buffers for Stereo Split mode
static float vRealL[FFT_SIZE];
static float vRealR[FFT_SIZE];
static float vRealFFTL[FFT_SIZE];
static float vRealFFTR[FFT_SIZE];

static uint16_t fftIdx = 0;
static float peakL = 0.0f;
static float peakR = 0.0f;
static uint8_t fft_mag_sim[64]; 

// --- Peak Hold State ---
// Hold counters are floats counted down by g_AnimScale so the hold *time* stays
// constant when the frame rate changes.
static float g_SpectrumPeaks[128];
static float g_PeakHoldCount[128];
static float g_VUPeaks[2]; // 0=L, 1=R
static float g_VUPeakHoldCount[2];

// --- Database & Metadata ---
static AudioInfo g_CurrentTrack;
static bool g_HasMetadata = false;

// --- ISO Standard Frequency Mappings (256 FFT Bins -> Octave Bands) ---

// 31-Band (1/3 Octave) for Stereo Split (31 Left + 31 Right = 62)
static const uint8_t g_ISO31_Map[31][2] = {
    {1,2},   {2,3},   {3,4},   {4,5},   {5,6},   {6,7},   {7,8},   {8,10},
    {10,12}, {12,15}, {15,18}, {18,22}, {22,27}, {27,33}, {33,40}, {40,49}, 
    {49,60}, {60,73}, {73,89}, {89,109},{109,133},{133,163},{163,190},{190,210},
    {210,225},{225,235},{235,245},{245,250},{250,253},{253,254},{254,255}
};

// 62-Band (1/6 Octave) for Mono Mode (Full Display)
static const uint8_t g_ISO62_Map[62][2] = {
    {1,2},   {2,3},   {3,4},   {4,5},   {5,6},   {6,7},   {7,8},   {8,9},   {9,10},  {10,11},
    {11,12}, {12,13}, {13,14}, {14,15}, {15,17}, {17,19}, {19,21}, {21,23}, {23,26}, {26,29},
    {29,32}, {32,35}, {35,39}, {39,43}, {43,47}, {47,52}, {52,57}, {57,63}, {63,69}, {69,76},
    {76,84}, {84,92}, {92,101},{101,111},{111,122},{122,134},{134,147},{147,161},{161,176},{176,193},
    {193,200},{200,205},{205,210},{210,215},{215,220},{220,225},{225,230},{230,234},{234,238},{238,242},
    {242,245},{245,248},{248,251},{251,253},{253,254},{254,255},{255,255},{255,255},{255,255},{255,255},
    {255,255},{255,255}
};

// Helper to convert magnitude to Log-dB Bar Height
static int getLogBarHeight(float* fftData, int barIdx, int maxH, float gain, const uint8_t map[][2], int numBands) {
    if (barIdx < 0 || barIdx >= numBands) return 0;
    int bS = map[barIdx][0];
    int bE = map[barIdx][1];
    
    // Energy Estimation: Use RMS across the band
    float energySum = 0;
    if (bE > bS) {
        for(int b=bS; b<bE; b++) {
            float m = fftData[b];
            energySum += m * m;
        }
        energySum = sqrtf(energySum / (float)(bE - bS));
    } else {
        energySum = fftData[bS];
    }
    
    if (g_EnableAesthetics) {
        // Apply A-Weighting (perceived loudness contour)
        // If we are in 31-band stereo split, map it across the 62-band curve
        int curveIdx = (numBands == 31) ? (barIdx * 2) : barIdx;
        if (curveIdx > 61) curveIdx = 61;
        energySum *= g_AWeightingCurve[curveIdx];
    }
    
    float val = energySum * gain;
    float db = 0;
    
    if (val > 0.0001f) {
        db = 20.0f * log10f(val + 1.0f); 
    }
    
    // Adjust thresholds if aesthetics are on to compensate for the higher multipliers in the mid-range
    float maxDb = g_EnableAesthetics ? 55.0f : 48.0f; 
    float minDb = g_EnableAesthetics ? 18.0f : 12.0f; 
    
    float target_h = 0;
    if (db >= minDb) {
        if (db > maxDb) db = maxDb;
        target_h = ((db - minDb) / (maxDb - minDb)) * (float)maxH;
    }

    if (!g_EnableAesthetics) {
        return (int)target_h;
    }

    // --- Temporal Smoothing (Attack/Decay Envelope) ---
    // Make sure we have enough state allocated - we allocated 62 above. 
    // For 31 band split L/R, map right channel to indices 31-61.
    // However, getLogBarHeight doesn't inherently know if it's L or R because it's called per channel array.
    // A quick hack is to use a static pointer within the caller, but right now we only have barIdx.
    // Let's use a static rolling index or base it on memory address to uniquely track state.
    
    // Wait, getLogBarHeight is called consecutively for L then R.
    // We need unique state indices. Let's pass a true global state index.
    // Actually, modifying the signature of getLogBarHeight is better to give it an absolute index for state tracking.
    
    // Instead of changing signature right away, we can derive the absolute state index:
    // If numBands is 62 (Mono), 0-61.
    // If numBands is 31 (Split), determine if it's left or right based on the array pointer.
    extern float vRealFFTR[FFT_SIZE]; // Check if we are passing the right channel
    int stateIdx = barIdx;
    if (numBands == 31 && fftData == vRealFFTR) {
        stateIdx = barIdx + 31; // Shift right channel state up
    }
    
    float current_level = g_BarLevels[stateIdx];
    
    if (target_h > current_level) {
        // Fast Attack (coefficient corrected for the measured frame period)
        current_level = (target_h * g_AlphaAttack) + (current_level * (1.0f - g_AlphaAttack));
    } else {
        // Slow Decay / Gravity (coefficient corrected for the measured frame period)
        current_level = (target_h * g_AlphaDecay) + (current_level * (1.0f - g_AlphaDecay));
    }
    
    g_BarLevels[stateIdx] = current_level;
    
    return (int)current_level;
}

// --- FSK Decoder State ---
FSK_Modem g_Modem;
static char g_FSKText[2048]; // Large scrollable buffer
static int g_FSKTextLen = 0;

// --- TapeTester Stats (Pure C) ---
typedef struct {
    int logLineCount;
    int dataErrors;
    int dataLengthErrors;
    int numberConversionErrors;
    int invalidCharacterErrors;
    int stopRecords;
    int totalStops;
    int sideAErrors;
    int sideALineCount;
    int sideBErrors;
    int sideBLineCount;
    char currentSide;
    bool isDctMode;
    int lastTotalTime;
} TapeStats;

static TapeStats g_TapeStats = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 'A', false};
static char g_CurrentLineBuf[64];
static int g_CurrentLineIdx = 0;

#define MAX_RX_LINES 8
#define RX_LINE_LEN 64
static char g_RxLines[MAX_RX_LINES][RX_LINE_LEN];
static int g_RxLineCount = 0;
static int g_RxLineHead = 0;

// Offload State for Main Thread
volatile bool g_LineReady = false;
char g_ReadyLineBuf[64];
char g_CurrentMappedRecord[32] = ""; // Fixed header for DCT mapping

static void Tape_ProcessLine(char* line) {
    if (!line || line[0] == 0) return;
    
    // Trim trailing whitespace for robust statistics counting
    int len = strlen(line);
    while (len > 0 && (line[len-1] == ' ' || line[len-1] == '\t' || line[len-1] == '\r' || line[len-1] == '\n')) {
        line[--len] = '\0';
    }
    
    // 1. Carrier Lost Check
    if (strstr(line, "### NOCARRIER") != NULL) {
        if (g_TapeStats.stopRecords == 0) g_TapeStats.totalStops++;
        g_TapeStats.stopRecords++;
        g_HasMetadata = false; // Clear on stop
        g_CurrentMappedRecord[0] = '\0'; // Clear fixed header on stop
        return;
    }

    // 2. Valid Data Record Check (Strictly 29 chars to match generic records)
    if (len == 29 && line[0] != '#') {
        g_TapeStats.logLineCount++;
        if (g_TapeStats.currentSide == 'A') g_TapeStats.sideALineCount++;
        else g_TapeStats.sideBLineCount++;
        g_TapeStats.stopRecords = 0;

        // Split fields (ID_TRACK_HASH_TIME_TOTAL)
        char lineCopy[32];
        strncpy(lineCopy, line, sizeof(lineCopy));
        char* parts[5];
        int pCount = 0;
        char* tok = strtok(lineCopy, "_");
        while(tok && pCount < 5) {
            parts[pCount++] = tok;
            tok = strtok(NULL, "_");
        }

        if (pCount == 5) {
            char* tapeId = parts[0];
            char* hash = parts[2];
            
            // Side Detection
            int idLen = strlen(tapeId);
            if (idLen > 0) {
                char side = tapeId[idLen-1];
                if (side == 'A' || side == 'a') g_TapeStats.currentSide = 'A';
                else if (side == 'B' || side == 'b') g_TapeStats.currentSide = 'B';
            }

            // DCT Auto-Detect Check
            if (strcmp(tapeId, "DCT0A") == 0 || strcmp(tapeId, "DCT0B") == 0) {
                if (!g_TapeStats.isDctMode) {
                     printf("[DCT] Auto-Detected! Mode Enabled.\r\n");
                     g_TapeStats.isDctMode = true;
                }
            } else {
                if (g_TapeStats.isDctMode) {
                     printf("[DCT] Tape Changed. Mode Disabled.\r\n");
                     g_TapeStats.isDctMode = false;
                }
            }

            // Database Lookup (DCT vs Generic)
            char lookupHash[16] = {0};
            bool readyToLookup = false;

            if (g_TapeStats.isDctMode) {
                // DCT Mode: Use Timecode to find Real Hash and Full Line from side file
                int totalTime = atoi(parts[4]);
                g_TapeStats.lastTotalTime = totalTime;
                char mappedFullLine[32] = {0};
                if (GetMappedRecord(g_TapeStats.currentSide, totalTime, lookupHash, mappedFullLine)) {
                    readyToLookup = true;
                    // Update the fixed header instead of interspersing in the log
                    strncpy(g_CurrentMappedRecord, mappedFullLine, sizeof(g_CurrentMappedRecord)-1);
                    g_CurrentMappedRecord[sizeof(g_CurrentMappedRecord)-1] = '\0';
                } else {
                    // Optional: Print only if changed or verbose?
                    // printf("[DCT] No Map for Time: %d\r\n", totalTime);
                }
            } else {
                // Generic Mode: Use the Hash directly from the line
                g_TapeStats.lastTotalTime = atoi(parts[4]);
                if (strlen(hash) == 10) {
                    strncpy(lookupHash, hash, 11);
                    readyToLookup = true;
                }
            }

            if (readyToLookup) {
                static char lastLookupHash[16] = "";
                // Check if the TRACK changed (hash changed) OR if we don't have metadata yet
                if (strcmp(lookupHash, lastLookupHash) != 0 || !g_HasMetadata) {
                    strcpy(lastLookupHash, lookupHash);
                    
                    if (DBM_GetAudioInfo(lookupHash, &g_CurrentTrack)) {
                        g_HasMetadata = true;
                        printf("[DBM] Found: %s\r\n", g_CurrentTrack.sourcePath);
                    } else {
                        g_HasMetadata = false;
                    }
                }
            }
        } else {
            g_TapeStats.dataErrors++;
        }
    } else if (strchr(line, '_') != NULL && strstr(line, "###") == NULL) {
        g_TapeStats.dataLengthErrors++;
        g_TapeStats.dataErrors++;
        if (g_TapeStats.currentSide == 'A') g_TapeStats.sideAErrors++;
        else g_TapeStats.sideBErrors++;
    }
}

void addFSKChar(char c) {
    // Thread Safety: This can be called from Modem Task (background) 
    // and from Main Loop (Tape_ProcessLine injections).
    vTaskSuspendAll();

    // 1. Add to scroll buffer (Simple char array, safe for single-writer/single-reader)
    if (g_FSKTextLen < sizeof(g_FSKText) - 1) {
        g_FSKText[g_FSKTextLen++] = c;
        g_FSKText[g_FSKTextLen] = '\0';
    } else {
        memmove(g_FSKText, g_FSKText + 1, sizeof(g_FSKText) - 1);
        g_FSKText[sizeof(g_FSKText) - 2] = c;
        g_FSKText[sizeof(g_FSKText) - 1] = '\0';
    }

    // 2. Add to line buffer for TapeStats (Only called from Modem task / Main loop)
    if (c == '\n' || c == '\r') {
        if (g_CurrentLineIdx > 0) {
            g_CurrentLineBuf[g_CurrentLineIdx] = '\0';
            
            // Push to live web streaming queue
            WiFiApp_PushRawLine(g_CurrentLineBuf);

            // Store complete line into rx_lines history
            strncpy(g_RxLines[g_RxLineHead], g_CurrentLineBuf, RX_LINE_LEN - 1);
            g_RxLines[g_RxLineHead][RX_LINE_LEN - 1] = '\0';
            g_RxLineHead = (g_RxLineHead + 1) % MAX_RX_LINES;
            if (g_RxLineCount < MAX_RX_LINES) g_RxLineCount++;

            // Offload: Copy to ready buffer and signal main thread
            // This prevents blocking the modem task with SD Card I/O
            if (!g_LineReady) {
                strncpy(g_ReadyLineBuf, g_CurrentLineBuf, sizeof(g_ReadyLineBuf));
                // Only signal if not a control message (unless we want to log it)
                g_LineReady = true; 
            }
            
            g_CurrentLineIdx = 0;
        }
    } else if (g_CurrentLineIdx < sizeof(g_CurrentLineBuf) - 1) {
        g_CurrentLineBuf[g_CurrentLineIdx++] = c;
        g_CurrentLineBuf[g_CurrentLineIdx] = '\0';
    }

    xTaskResumeAll();
}

void addFSKDisplayChar(char c) {
    vTaskSuspendAll();
    // Only update the scroll buffer, NEVER the line buffer used for stats
    if (g_FSKTextLen < sizeof(g_FSKText) - 1) {
        g_FSKText[g_FSKTextLen++] = c;
        g_FSKText[g_FSKTextLen] = '\0';
    } else {
        memmove(g_FSKText, g_FSKText + 1, sizeof(g_FSKText) - 1);
        g_FSKText[sizeof(g_FSKText) - 2] = c;
        g_FSKText[sizeof(g_FSKText) - 1] = '\0';
    }
    xTaskResumeAll();
}

void addFSKDisplayString(const char* s) {
    if (!s) return;
    while (*s) {
        addFSKDisplayChar(*s++);
    }
}


// --- Custom Waterfall Color Scheme (Light Blue -> Brown -> Orange) ---
static uint32_t wfall_lut[256];
static void initWaterfallLUT(void) {
    for (int i = 0; i < 256; i++) {
        // Simple linear interpolation
        // 0: Light Blue (173, 216, 230)
        // 128: Brown (139, 69, 19)
        // 255: Orange (255, 165, 0)
        int r, g, b;
        if (i < 128) {
            // 0: Deep Blue (0, 80, 255) - Reduced green for "more blue" look
            // 128: Rich Brown (139, 69, 19)
            float f = i / 128.0f;
            r = (int)(0   * (1.0f - f) + 139 * f);
            g = (int)(80  * (1.0f - f) + 69  * f);
            b = (int)(255 * (1.0f - f) + 19  * f);
        } else {
            // 128: Brown (139, 69, 19)
            // 255: Orange (255, 140, 0)
            float f = (i - 128) / 127.0f;
            r = (int)(139 * (1.0f - f) + 255 * f);
            g = (int)(69  * (1.0f - f) + 140 * f);
            b = (int)(19  * (1.0f - f) + 0   * f);
        }
        wfall_lut[i] = 0xFF000000 | (r << 16) | (g << 8) | b;
    }
}

static uint16_t crc16_ccitt(uint8_t *bits, int offset, int len) {
    uint16_t crc = 0x0000;
    for (int i = 0; i < len; i++) {
        uint8_t crc_bit = (crc & 0x8000) ? 1 : 0;
        crc <<= 1;
        if (bits[offset + i] ^ crc_bit) crc ^= 0x1021;
    }
    return crc;
}

// newlib-nano's printf/snprintf has floating-point support DISABLED unless the image is
// linked with `-u _printf_float`. The link line uses --specs=nano.specs and does not pass
// it, so every %f / %.1f / %.2f silently emitted an EMPTY string - e.g. the [FSK DIAG] line
// printed "SNR:" with no value. Decimal rendering is done with integer maths instead, which
// avoids pulling in the float printf machinery (several KB of flash plus a large per-call
// cost). WiFiApp.c carries an identical local copy; they are deliberately duplicated so
// neither translation unit depends on the other for a formatting shim.
static void FmtFixed(char* dst, size_t n, float v, int decimals) {
    if (!dst || n == 0) return;
    long scale = (decimals == 2) ? 100 : 10;
    float scaled = v * (float)scale;
    long rounded = (long)(scaled + ((scaled < 0.0f) ? -0.5f : 0.5f));
    long whole = rounded / scale;
    long frac  = rounded % scale;
    if (frac < 0) frac = -frac;
    if (decimals == 2) snprintf(dst, n, "%ld.%02ld", whole, frac);
    else               snprintf(dst, n, "%ld.%ld",   whole, frac);
}

// --- UI State ---
#define MAX_BUTTONS 7
static Button buttons[MAX_BUTTONS];
static int buttonCount = 0;
static bool ts_enabled = false;

// --- Prototypes ---
static void drawSpectrum(void);
static void drawScope(void);
static void drawVU(void);
static void drawWaterfall(void);
static void cycleBaudRate(void);
static void initFSKModems(void); // New helper to sync both
static void initButtons(void);
static void handleTouch(void);
static void toggleSpectrum(void);
static void toggleWaterfall(void);
static void toggleVU(void);
static void toggleSim(void);
static void toggleInput(void);
static void cycleVUGain(void);
static void toggleFSK(void);
static void drawFSKText(void);
static void Visualizer_InitAudio(void);
static uint32_t Color565ToARGB(uint16_t rgb565);
static void FillRectDMA2D(uint32_t* fb, int x, int y, int w, int h, uint32_t color);

static uint32_t heatARGB[256];

static void initSpectrumLUT(void) {
    for (int i = 0; i < 256; i++) {
        heatARGB[i] = Color565ToARGB(heat565[i]);
    }
}

/* Retained as a CPU fallback / reference. All bar, segment and peak fills now go through
   the DMA2D engine, so this is currently unused - the attribute keeps -Wall quiet. */
__attribute__((unused))
static void FillRectCPU(uint32_t* fb, int x, int y, int w, int h, uint32_t color) {
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > 480) w = 480 - x;
    if (y + h > 272) h = 272 - y;
    if (w <= 0 || h <= 0) return;

    for (int py = 0; py < h; py++) {
        uint32_t* row = &fb[(y + py) * 480 + x];
        for (int px = 0; px < w; px++) {
            row[px] = color;
        }
    }
}

// --- Initialization ---

// Temporary: measure how expensive a CPU store to the framebuffer actually is, and how
// long the DMA2D fills take, so the frame profile can be interpreted against facts rather
// than assumptions. Delete together with the profiler.
static void Visualizer_Bench(void) {
    printf("[BENCH] SystemCoreClock=%u Hz  HCLK=%u Hz  PCLK1=%u Hz\r\n",
           (unsigned)SystemCoreClock,
           (unsigned)HAL_RCC_GetHCLKFreq(),
           (unsigned)HAL_RCC_GetPCLK1Freq());

    volatile uint32_t* fb = (volatile uint32_t*)fb_addresses[1];
    const uint32_t N = 8192;
    uint32_t c0, c1;

    /* (0) Execution-speed calibration. This one line is worth more than any amount of
           reasoning about the memory system, and it is why the [BENCH] numbers below were
           confusing for so long.
           The firmware used to be built with -Os. Under -Os these loops measured
           14 (stack) / 31 (SRAM) / 38 (SDRAM) cycles per iteration, and every hot loop in
           the firmware was ~5x slower than its instruction count justified - which sent a
           long investigation chasing MPU attributes, cacheability, the ART accelerator and
           SDRAM write paths, none of which were ever the problem.
           Under -O2 the same loops measure 2 / 5 / 7. stack=2 is the theoretical floor, and
           SDRAM costing only 2 cycles more than SRAM shows the memory system is fine.
           KEEP THIS: it costs one boot-time printf and it instantly reveals whether the
           build is behaving like an optimised build.
           If these numbers ever regress toward 14/31/38, check the Optimization Level in
           Project Properties -> C/C++ Build -> Settings -> MCU/MPU GCC Compiler before
           suspecting any hardware subsystem. */
    {
        volatile uint32_t sink = 0;
        static volatile uint32_t calBuf[1024];
        const uint32_t CN = 50000;
        uint32_t k, cAlu, cSram, cSdram;

        c0 = DWT->CYCCNT;
        for (k = 0; k < CN; k++) sink = k;
        c1 = DWT->CYCCNT;
        cAlu = (c1 - c0) / CN;

        c0 = DWT->CYCCNT;
        for (k = 0; k < CN; k++) calBuf[k & 1023u] = k;
        c1 = DWT->CYCCNT;
        cSram = (c1 - c0) / CN;

        c0 = DWT->CYCCNT;
        for (k = 0; k < CN; k++) fb[k & (N - 1u)] = k;
        c1 = DWT->CYCCNT;
        cSdram = (c1 - c0) / CN;

        printf("[CAL] cyc/iter  stack=%u  sram=%u  sdram=%u\r\n",
               (unsigned)cAlu, (unsigned)cSram, (unsigned)cSdram);
    }

    /* (1) Sequential stores - the best case for the memory system */
    c0 = DWT->CYCCNT;
    for (uint32_t i = 0; i < N; i++) fb[i] = 0x11223344u;
    c1 = DWT->CYCCNT;
    uint32_t seqCyc = (c1 - c0) / N;

    /* (2) Glyph-like pattern: 8 adjacent pixels (one font row) then jump one scanline,
           exactly how DrawChar() walks the framebuffer. */
    uint32_t idx = 0;
    c0 = DWT->CYCCNT;
    for (uint32_t i = 0; i < N; i += 8) {
        fb[idx + 0] = 0x55667788u; fb[idx + 1] = 0x55667788u;
        fb[idx + 2] = 0x55667788u; fb[idx + 3] = 0x55667788u;
        fb[idx + 4] = 0x55667788u; fb[idx + 5] = 0x55667788u;
        fb[idx + 6] = 0x55667788u; fb[idx + 7] = 0x55667788u;
        idx += 480;                              /* one scanline down */
        if (idx >= 480u * 260u) idx = 0;
    }
    c1 = DWT->CYCCNT;
    uint32_t glyphCyc = (c1 - c0) / N;

    printf("[BENCH] fb store: sequential=%u cyc/px  glyph-style=%u cyc/px\r\n",
           (unsigned)seqCyc, (unsigned)glyphCyc);

    /* (3) One header string, exactly as drawn every frame */
    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    BSP_LCD_SetBackColor(LCD_COLOR_BLUE);
    c0 = DWT->CYCCNT;
    BSP_LCD_DisplayStringAt(10, 7, (uint8_t*)"DiscVU 48kHz / L:045% R:052% CPU:90% FPS:10", LEFT_MODE);
    c1 = DWT->CYCCNT;
    printf("[BENCH] header string(44ch) = %u cyc = %u us\r\n",
           (unsigned)(c1 - c0), (unsigned)((c1 - c0) / g_ProfCyclesPerUs));

    /* (4) DMA2D register-to-memory fill of the header bar */
    c0 = DWT->CYCCNT;
    FillRectDMA2D((uint32_t*)fb_addresses[1], 0, 0, 480, UI_HEADER_H, LCD_COLOR_BLUE);
    while (hdma2d.Instance->CR & DMA2D_CR_START);
    c1 = DWT->CYCCNT;
    printf("[BENCH] DMA2D 480x30 header fill = %u cyc = %u us\r\n",
           (unsigned)(c1 - c0), (unsigned)((c1 - c0) / g_ProfCyclesPerUs));

    /* (5) DMA2D fill the size of the visualiser clear */
    c0 = DWT->CYCCNT;
    FillRectDMA2D((uint32_t*)fb_addresses[1], 0, UI_VIZ_TOP, 480, UI_VIZ_BOTTOM - UI_VIZ_TOP, LCD_COLOR_BLACK);
    while (hdma2d.Instance->CR & DMA2D_CR_START);
    c1 = DWT->CYCCNT;
    printf("[BENCH] DMA2D 480x200 clear = %u cyc = %u us\r\n",
           (unsigned)(c1 - c0), (unsigned)((c1 - c0) / g_ProfCyclesPerUs));

    /* (6) CopyBlockDMA2D of one waterfall row band */
    c0 = DWT->CYCCNT;
    CopyBlockDMA2D((uint32_t*)WFALL_FB_ADDRESS, (uint32_t*)fb_addresses[1], WFALL_WIDTH, 200);
    while (hdma2d.Instance->CR & DMA2D_CR_START);
    c1 = DWT->CYCCNT;
    printf("[BENCH] DMA2D 480x200 M2M copy = %u cyc = %u us\r\n",
           (unsigned)(c1 - c0), (unsigned)((c1 - c0) / g_ProfCyclesPerUs));
}

void Visualizer_Init(void) {
    uint8_t status;
    
    printf("Visualizer_Init: Starting LCD/TS Init...\r\n");
    status = BSP_LCD_Init();
    if (status != LCD_OK) printf("BSP_LCD_Init FAILED\r\n");

    BSP_LCD_LayerDefaultInit(0, LCD_FB_START_ADDRESS);

    BSP_LCD_SelectLayer(0);
    BSP_LCD_DisplayOn();
    BSP_LCD_Clear(LCD_COLOR_BLACK);
    
    // Initialize FFT LUTs
    SimpleFFT_Init();
    
    status = BSP_TS_Init(BSP_LCD_GetXSize(), BSP_LCD_GetYSize());
    ts_enabled = (status == TS_OK);
    
    // FSK Modems initialization: Force default to 1200 baud
    g_BaudIdx = 2;
    g_BaudRate = 1200.0f;
    initFSKModems();
    printf("VisualizerApp: FSK Decoder ready (1200 Baud)...\r\n");
    
    printf("VisualizerApp: Clearing Waterfall Buffer in SDRAM...\r\n");
    initWaterfallLUT(); // CRITICAL: Restore LUT initialization
    initSpectrumLUT();  // Precompute spectrum ARGB colors
    uint32_t bgColor = wfall_lut[0];
    uint32_t* ptr = (uint32_t*)WFALL_FB_ADDRESS;
    for(int i=0; i<WFALL_WIDTH * WFALL_HEIGHT; i++) ptr[i] = bgColor;
    // (no D-Cache commit needed: this SDRAM is non-cacheable and the D-Cache is disabled)

    // Calibrate CPU baseline (idle ticks over 100ms)
    printf("VisualizerApp: Calibrating CPU...\r\n");
    g_IdleTicks = 0;
    osDelay(100); // Use osDelay to yield to Idle task
    cpu_baseline = g_IdleTicks;
    if (cpu_baseline == 0) cpu_baseline = 1; // Prevent div by zero
    last_idle_val = g_IdleTicks;
    last_cpu_tick = HAL_GetTick();
    
    printf("VisualizerApp: initButtons...\r\n");
    initButtons();

    updateActiveGain();
    
    printf("VisualizerApp: Visualizer_InitAudio...\r\n");
    Visualizer_InitAudio();

    printf("VisualizerApp: Checking SD Card status...\r\n");
    
    // Set Font and Background for loading messages
    BSP_LCD_SetFont(&Font20);
    BSP_LCD_SetTextColor(LCD_COLOR_YELLOW);
    BSP_LCD_SetBackColor(LCD_COLOR_BLACK);

    if (BSP_SD_IsDetected() == SD_PRESENT) {
        printf("VisualizerApp: SD Card DETECTED. Proceeding with DB Init.\r\n");
        
        BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
        BSP_LCD_FillRect(0, 120, 480, Font20.Height);
        BSP_LCD_SetTextColor(LCD_COLOR_YELLOW);
        BSP_LCD_DisplayStringAt(0, 120, (uint8_t*)"Loading AUDIODB...", CENTER_MODE);
        printf("VisualizerApp: DBM_Init (SDRAM @ 0xC0500000)...\r\n");
        // Use Uppercase for 8.3 compatibility as LFN is disabled in ffconf.h
        if (!DBM_Init("/AUDIODB.TXT", 0xC0500000)) {
            printf("VisualizerApp: DBM_Init FAILED!\r\n");
            BSP_LCD_SetTextColor(LCD_COLOR_RED);
            BSP_LCD_DisplayStringAt(0, 150, (uint8_t*)"DB Load Failed!", CENTER_MODE);
        }

        BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
        BSP_LCD_FillRect(0, 120, 480, Font20.Height);
        BSP_LCD_SetTextColor(LCD_COLOR_YELLOW);
        BSP_LCD_DisplayStringAt(0, 120, (uint8_t*)"Loading Side Maps...", CENTER_MODE);
        printf("VisualizerApp: Loading Side Maps (RAM)...\r\n");
        g_SideACount = LoadSideMap('A', SIDE_MAP_A_ADDR);
        g_SideBCount = LoadSideMap('B', SIDE_MAP_B_ADDR);
        
    } else {
        printf("VisualizerApp: SD Card NOT DETECTED! Skipping Database Load.\r\n");
        printf("VisualizerApp: System will run in Visualizer-Only mode.\r\n");
        
        BSP_LCD_SetTextColor(LCD_COLOR_BLACK);
        BSP_LCD_FillRect(0, 120, 480, Font20.Height);
        BSP_LCD_SetTextColor(LCD_COLOR_RED);
        BSP_LCD_DisplayStringAt(0, 120, (uint8_t*)"SD Card NOT DETECTED!", CENTER_MODE);
        
        g_SideACount = 0;
        g_SideBCount = 0;
        // DBM is static/global, so it naturally stays uninitialized (empty index)
    }

    // Enable the DWT cycle counter for the frame-stage profiler and boot benchmark
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    g_ProfEnabled = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0;
    g_ProfCyclesPerUs = SystemCoreClock / 1000000u;
    if (g_ProfCyclesPerUs == 0) g_ProfCyclesPerUs = 216;
    printf("VisualizerApp: DWT profiler %s (cycles/us = %u)\r\n",
           g_ProfEnabled ? "ON" : "OFF", (unsigned)g_ProfCyclesPerUs);

    Visualizer_Bench();

    // Final Cleanup: clear BOTH framebuffers before the visualiser loop starts.
    // The per-frame renderer no longer clears the whole screen, so every row that is not
    // repainted every frame (the footer below the button strip) must start black in both.
    // This also erases whatever the benchmark just wrote.
    BSP_LCD_Clear(LCD_COLOR_BLACK);
    for (int b = 0; b < FB_COUNT; b++) {
        FillRectDMA2D((uint32_t*)fb_addresses[b], 0, 0, 480, 272, LCD_COLOR_BLACK);
    }
    while (hdma2d.Instance->CR & DMA2D_CR_START);

    // Start the frame clock here so the first Visualizer_Update() sees a normal frame
    // period instead of the whole time spent in initialisation.
    g_LastFrameTick = HAL_GetTick();

    printf("VisualizerApp: Init sequence complete.\r\n");
}

void Visualizer_ProcessAudio(int16_t* inBuf, uint32_t samples) {
    extern volatile bool g_IsEncoding;
    // Feed the web dashboards before any early-out so /data keeps streaming in
    // simulation mode too. This is a cheap decimating tap (~128 samples/buffer).
    WebAudio_Push(inBuf, samples);
    if (g_IsEncoding) g_SimulationMode = false; // Force real view during encoding

    // PCM-F1 ring buffer - raw samples for the bit-stream view. It is only ever READ by
    // drawPCMF1(), i.e. only when that view is on screen.
    // In simulation mode this loop is the only place that calls sinf()/cosf() PER SAMPLE,
    // and on hardware each of those costs ~3 us, so the fill was ~2048 transcendental calls
    // per frame = ~6 ms of every frame - for a view that is normally not displayed.
    // Skip the buffer entirely unless the PCM-F1 view is active. When it is switched on the
    // ring refills within a few audio buffers (~85 ms) and the display is correct from then.
    uint32_t step = 4;
    // The waveform chart shares this ring, so keep it filling while that chart is shown.
    const bool needRing = g_ShowPCMF1 ||
                          (g_ShowSpectrum && g_SpectrumMode == SPECTRUM_MODE_SCOPE);
    // HOLD must stop the write side too: the ring is only 2048 entries and wraps every
    // ~43 ms, so latching a read index would still show new data.
    if (needRing && !SpecFrozen()) {
        for (uint32_t i = 0; i < samples; i += step) {
            int16_t sL, sR;
            if (g_SimulationMode && !g_IsEncoding) {
                static float p = 0.0f;
                sL = (int16_t)(sinf(p) * 16383.0f);
                sR = (int16_t)(cosf(p * 0.9f) * 16383.0f);
                p += 0.05f;
                if (p > 6.283185f) p -= 6.283185f;
            } else {
                int32_t sL_sum = (int32_t)inBuf[i] + (int32_t)inBuf[i + 1];
                int32_t sR_sum = (int32_t)inBuf[i + 2] + (int32_t)inBuf[i + 3];
                // Clamp to 16-bit
                if (sL_sum > 32767) sL_sum = 32767; else if (sL_sum < -32768) sL_sum = -32768;
                if (sR_sum > 32767) sR_sum = 32767; else if (sR_sum < -32768) sR_sum = -32768;
                sL = (int16_t)sL_sum;
                sR = (int16_t)sR_sum;
            }
            int32_t scaledL = (int32_t)(sL * g_PCMF1Gain);
            int32_t scaledR = (int32_t)(sR * g_PCMF1Gain);
            if (scaledL > 32767) scaledL = 32767; else if (scaledL < -32768) scaledL = -32768;
            if (scaledR > 32767) scaledR = 32767; else if (scaledR < -32768) scaledR = -32768;
            g_PCMF1_RingL[g_PCMF1_RingIdx] = (int16_t)scaledL;
            g_PCMF1_RingR[g_PCMF1_RingIdx] = (int16_t)scaledR;
            g_PCMF1_RingIdx = (g_PCMF1_RingIdx + 1) % PCMF1_RING_SIZE;
        }
    }

    if (g_SimulationMode && !g_IsEncoding) return;

    // Cache management is handled by the caller (main.c)

// 1. FSK Processing moved to StartModemTask in main.c

    // Debug Print every 1s (approx)
    if (HAL_GetTick() - g_LastDebugTime > 1000) {
        g_LastDebugTime = HAL_GetTick();
        // FSK DIAGNOSTICS (moved from interrupt context)
        if (g_ShowFSK) {
            // FSK Diagnostics could be added here using public members like g_Modem.lastSNR
            // printf("[FSK] SNR: %d.%02d\n", (int)g_Modem.lastSNR, (int)(g_Modem.lastSNR * 100) % 100);
        }
        g_MaxSignalLevel = 0.0f; // Reset peak hold
    }

    float sumSqL = 0, sumSqR = 0;
    for (uint32_t i = 0; i < samples; i += step) {
        float sL = ((float)inBuf[i] + (float)inBuf[i + 1]) / 32768.0f;
        float sR = ((float)inBuf[i + 2] + (float)inBuf[i + 3]) / 32768.0f;
        sumSqL += sL * sL;
        sumSqR += sR * sR;
    }
    
    // Instant Attack for RMS (with gain alignment)
    uint32_t numFrames = samples / step;
    float currentGain = g_IsEncoding ? 1.0f : g_AudioGain;
    float instantRmsL = sqrtf(sumSqL / numFrames) * currentGain;
    float instantRmsR = sqrtf(sumSqR / numFrames) * currentGain;
    
    if (instantRmsL > peakL) peakL = instantRmsL;
    if (instantRmsR > peakR) peakR = instantRmsR;

    // 3. Process decimated stream for FFT
    for (uint32_t i = 0; i < samples; i += step * RX_DECIMATION) {
        int32_t sumL = 0, sumR = 0;
        for (int j = 0; j < RX_DECIMATION; j++) {
            sumL += inBuf[i + j * step] + inBuf[i + j * step + 1];
            sumR += inBuf[i + j * step + 2] + inBuf[i + j * step + 3];
        }
        
        float rawL = (float)(sumL / RX_DECIMATION) / 32768.0f;
        float rawR = (float)(sumR / RX_DECIMATION) / 32768.0f;
        float mono = (rawL + rawR) * 0.5f;
        
        static float dc_offset = 0.0f;
        dc_offset = 0.999f * dc_offset + 0.001f * mono;
        float clean = (mono - dc_offset) * g_AudioGain;
        
        if (fftIdx < FFT_SIZE) {
            vReal[fftIdx] = clean;
            vImag[fftIdx] = 0.0f;
            vRealL[fftIdx] = rawL * currentGain;
            vRealR[fftIdx] = rawR * currentGain;
            fftIdx++;
        }
    }
}

void Visualizer_Update(void) {
    ProfBegin();

    // --- Frame timing -------------------------------------------------------
    // Measures the real frame period (now genuinely vsync-paced, with no osDelay anywhere
    // in the loop) and drives every frame-rate-corrected animation constant below.
    uint32_t now_tick = HAL_GetTick();
    float dt_ms = (float)(now_tick - g_LastFrameTick);
    g_LastFrameTick = now_tick;
    if (dt_ms < 1.0f)   dt_ms = 1.0f;    // guard against duplicate ticks
    if (dt_ms > 100.0f) dt_ms = 100.0f;  // clamp after a long stall
    g_FrameDtMs = dt_ms;
    g_AnimScale = dt_ms / ANIM_REF_FRAME_MS;

    // Exponential smoothing corrected for a changed frame period: applying alpha once
    // per reference frame for k reference frames is equivalent to 1-(1-alpha)^k.
    g_AlphaAttack   = 1.0f - powf(1.0f - 0.70f, g_AnimScale);
    g_AlphaDecay    = 1.0f - powf(1.0f - 0.10f, g_AnimScale);
    g_VUDecayScaled = powf(g_VUDecay, g_AnimScale);

    handleTouch();
    UpdateFSKEncode(); // Background encoding (even if panel hidden)
    ProfStage(PROF_TOUCH);
    
    int back_idx = (front_buffer_idx + 1) % FB_COUNT;
    uint32_t back_addr = fb_addresses[back_idx];
    uint32_t* back_fb = (uint32_t*)back_addr;

    // --- Prepare Hidden Buffer for Drawing ---
    // We ONLY update the internal pointers here. 
    // DO NOT trigger a hardware reload yet! This fixes the flickering.
    hLtdcHandler.LayerCfg[0].FBStartAdress = back_addr; 
    
    // NOTE: there is deliberately no D-Cache maintenance for the framebuffer here.
    // The D-Cache is never enabled, so the MPU's cacheable attribute on this SDRAM is
    // nominal only and there is nothing to clean. The CMSIS SCB_*Cache*By_Addr() helpers
    // do nothing useful - but they are NOT free: the
    // CMSIS implementation has no "D-Cache disabled" early-out, so it walks the address
    // range writing every 32-byte cache line to the SCB, i.e. 13800 strong peripheral
    // writes per frame for the line below. Measured cost was ~4.6 ms per frame.
    // If a D-Cache is ever enabled for SDRAM, these have to come back.

    // Region clear (DMA2D) - visualiser band only.
    // The header and the button strip are fully repainted every frame, and everything
    // below the button strip was cleared once in Visualizer_Init, so a full-screen clear
    // is no longer needed (still double-buffer safe: each buffer is fully painted on visit).
    // Waterfall, PCM-F1 and the scope repaint the whole band themselves, so they skip the clear.
    if (!g_ShowWaterfall && !(g_ShowSpectrum && g_SpectrumMode == SPECTRUM_MODE_SCOPE)) {
        FillRectDMA2D(back_fb, 0, UI_VIZ_TOP, 480, UI_VIZ_BOTTOM - UI_VIZ_TOP, LCD_COLOR_BLACK);
    }
    ProfStage(PROF_CLEAR);

    // HOLD freezes the source data, so every framebuffer renders identical content.
    // Skipping the FFT also leaves fftIdx at FFT_SIZE, which stops Visualizer_ProcessAudio
    // from writing new samples into vReal*, i.e. the spectra stay put too.
    if (g_SimulationMode) {
        static float simP = 0.0f;
        if (!SpecFrozen()) {
            simP += 0.04f * g_AnimScale; // frame-rate corrected
            peakL = (sinf(simP) + 1.0f) * 0.5f; peakR = (cosf(simP * 1.3f) + 1.0f) * 0.5f;
            for(int i=0; i<64; i++) fft_mag_sim[i] = (uint8_t)((sinf(simP + i*0.2f) + 1.0f) * 127.0f);
        }
    } else if (fftIdx >= FFT_SIZE && !SpecFrozen()) {
        // 1. Process FFT with 50% overlap (every 256 samples)
        if (g_SpectrumMode == 1 || g_SpectrumMode == 3) {
            // Compute Left FFT
            memcpy(vRealFFT, vRealL, sizeof(vRealFFT)); 
            memset(vImagFFT, 0, sizeof(vImagFFT));
            SimpleFFT_Windowing_Fast(vRealFFT, FFT_SIZE);
            SimpleFFT_Compute(vRealFFT, vImagFFT, FFT_SIZE);
            SimpleFFT_ComplexToMagnitude(vRealFFT, vImagFFT, FFT_SIZE);
            memcpy(vRealFFTL, vRealFFT, sizeof(vRealFFTL));

            // Compute Right FFT
            memcpy(vRealFFT, vRealR, sizeof(vRealFFT)); 
            memset(vImagFFT, 0, sizeof(vImagFFT));
            SimpleFFT_Windowing_Fast(vRealFFT, FFT_SIZE);
            SimpleFFT_Compute(vRealFFT, vImagFFT, FFT_SIZE);
            SimpleFFT_ComplexToMagnitude(vRealFFT, vImagFFT, FFT_SIZE);
            memcpy(vRealFFTR, vRealFFT, sizeof(vRealFFTR));
            
            // OPTIMIZATION: Synthesize Mono for Waterfall from L/R to avoid 3rd FFT
            if (g_ShowWaterfall) {
                for(int i=0; i<FFT_SIZE/2; i++) {
                    vRealFFT[i] = (vRealFFTL[i] + vRealFFTR[i]) * 0.5f;
                }
            }
        } else {
            // Standard Mono FFT
            memcpy(vRealFFT, vReal, sizeof(vRealFFT)); 
            memset(vImagFFT, 0, sizeof(vImagFFT));
            SimpleFFT_Windowing_Fast(vRealFFT, FFT_SIZE);
            SimpleFFT_Compute(vRealFFT, vImagFFT, FFT_SIZE);
            SimpleFFT_ComplexToMagnitude(vRealFFT, vImagFFT, FFT_SIZE);
        }
        
        // --- 50% Overlap Buffer Shift ---
        int shift = 256;
        memmove(vReal, vReal + shift, (FFT_SIZE - shift) * sizeof(float));
        memmove(vRealL, vRealL + shift, (FFT_SIZE - shift) * sizeof(float));
        memmove(vRealR, vRealR + shift, (FFT_SIZE - shift) * sizeof(float));
        fftIdx = 256;
    }
    ProfStage(PROF_FFT);

    // Decay: Smoothly drop meters in UI loop (frame-rate corrected)
    peakL *= g_VUDecayScaled;
    peakR *= g_VUDecayScaled;
    
    // Global Spectrum Peak Decay (frozen with the rest of the chart while HOLD is on)
    int totalPeaks = 62; // Always 62 bands in both Mono and Split
    if (!SpecFrozen()) {
        for(int i=0; i<totalPeaks; i++) {
            if (g_PeakHoldCount[i] > 0.0f) g_PeakHoldCount[i] -= g_AnimScale;
            else if (g_SpectrumPeaks[i] > 0.0f) g_SpectrumPeaks[i] -= (g_PeakDecay * g_AnimScale);
        }
    }

    // VU Peak Decay
    for(int i=0; i<2; i++) {
        if (g_VUPeakHoldCount[i] > 0.0f) g_VUPeakHoldCount[i] -= g_AnimScale;
        else if (g_VUPeaks[i] > 0.0f) g_VUPeaks[i] -= (g_PeakDecay * 2.0f * g_AnimScale); // Fast horizontal fall
    }

    // 2. Draw Visualizations (Background layer)
    if (g_ShowWaterfall) {
        if (g_ShowPCMF1) drawPCMF1();
        else drawWaterfall();
    }
    else if (g_ShowSpectrum) drawSpectrum();
    
    if (g_ShowFSK) drawFSKText();
    ProfStage(PROF_VIZ);

    // Calculate CPU Load every 500ms
    uint32_t now = HAL_GetTick();
    if (now - last_cpu_tick >= 500) {
        uint32_t diff = g_IdleTicks - last_idle_val;
        float expected = (float)cpu_baseline * (float)(now - last_cpu_tick) / 100.0f;
        if (expected > 0) {
            float load = 100.0f * (1.0f - (float)diff / expected);
            if (load < 0) load = 0;
            if (load > 100) load = 100;
            current_cpu_load = (int)load;
        }
        last_idle_val = g_IdleTicks;
        last_cpu_tick = now;
    }

    // 3. Draw HUD elements (Header) - ALWAYS draw to avoid flicker in double buffer
    BSP_LCD_SetTextColor(LCD_COLOR_BLUE);
    FillRectDMA2D(back_fb, 0, 0, 480, UI_HEADER_H, LCD_COLOR_BLUE);
    while (hdma2d.Instance->CR & DMA2D_CR_START);
    ProfStage(PROF_HDRFILL);

    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    BSP_LCD_SetBackColor(LCD_COLOR_BLUE);
    BSP_LCD_SetFont(&Font16);
    char buf[64]; 
    int freq_khz = SAMPLING_FREQ / 1000;
    
    // Calculate FPS
    static uint32_t frame_count = 0;
    static uint32_t last_fps_time = 0;
    static int current_fps = 0;
    
    frame_count++;
    bool diagNow = false;
    if (HAL_GetTick() - last_fps_time >= 1000) {
        current_fps = frame_count;
        frame_count = 0;
        last_fps_time = HAL_GetTick();
        // Diagnostics are expensive: __io_putchar() does a blocking single-byte
        // HAL_UART_Transmit, measured at ~180 us PER CHARACTER, so the [SYS]+[PROF] pair
        // (~165 chars) costs ~30 ms and lands in a single frame - a visible stall once a
        // second. Emit every 3rd second while tuning; a shipping build should drop them.
        static uint32_t diagDiv = 0;
        diagNow = (++diagDiv >= 3);
        if (diagNow) {
            diagDiv = 0;
            printf("[SYS] FPS:%d (%d.%01dms) | CPU:%d%%\r\n", current_fps, (int)g_FrameDtMs, (int)(g_FrameDtMs * 10.0f) % 10, current_cpu_load);
        }

        if (diagNow && g_ProfEnabled) {
            printf("[PROF] dt:%dms | us/s tch:%u fft:%u vw:%u vb:%u hf:%u hp:%u ht:%u btn:%u flp:%u main:%u\r\n",
                   (int)g_FrameDtMs,
                   g_ProfAcc[PROF_TOUCH]    / g_ProfCyclesPerUs,
                   g_ProfAcc[PROF_FFT]      / g_ProfCyclesPerUs,
                   g_ProfAcc[PROF_VIZWAIT]  / g_ProfCyclesPerUs,
                   g_ProfAcc[PROF_VIZ]      / g_ProfCyclesPerUs,
                   g_ProfAcc[PROF_HDRFILL]  / g_ProfCyclesPerUs,
                   g_ProfAcc[PROF_HDRPRINT] / g_ProfCyclesPerUs,
                   g_ProfAcc[PROF_HDRTEXT]  / g_ProfCyclesPerUs,
                   g_ProfAcc[PROF_BTN]      / g_ProfCyclesPerUs,
                   g_ProfAcc[PROF_FLIP]     / g_ProfCyclesPerUs,
                   g_ProfAcc[PROF_MAIN]     / g_ProfCyclesPerUs);
            for (int i = 0; i < PROF_COUNT; i++) g_ProfAcc[i] = 0;
        }
        
        // FSK DIAGNOSTICS
        if (diagNow && g_ShowFSK) {
            float mMag = Filter_GetMag(&g_Modem.filterMark);
            float sMag = Filter_GetMag(&g_Modem.filterSpace);
            char snrTxt[16];
            FmtFixed(snrTxt, sizeof(snrTxt), g_Modem.lastSNR, 1);
            printf("[FSK DIAG] Baud:%d | Sig:%d%% | M:%d S:%d | SNR:%s | Carr:%d\r\n", 
                   (int)g_Modem.cfg.baudRate, 
                   (int)(g_MaxSignalLevel * 100.0f), 
                   (int)(mMag * 100.0f), (int)(sMag * 100.0f),
                   snrTxt, 
                   g_Modem.carrier);
             g_MaxSignalLevel = 0.0f; // Reset peak hold
        }
    }
    ProfStage(PROF_HDRPRINT);

    float dispL = (peakL / g_AudioGain) * 100.0f;
    float dispR = (peakR / g_AudioGain) * 100.0f;
    if (dispL > 100.0f) dispL = 100.0f;
    if (dispR > 100.0f) dispR = 100.0f;

    if (g_HeaderView == 0) {
        snprintf(buf, sizeof(buf), "DiscVU %dkHz / L:%03d%% R:%03d%% CPU:%d%% FPS:%d", 
                 freq_khz, (int)dispL, (int)dispR, current_cpu_load, current_fps);
    } else {
        snprintf(buf, sizeof(buf), "DiscVU %s / CPU:%d%% FPS:%d", 
                 WiFiApp_GetDisplayStatus(), current_cpu_load, current_fps);
    }
    BSP_LCD_DisplayStringAt(10, 7, (uint8_t*)buf, LEFT_MODE);
    ProfStage(PROF_HDRTEXT);

    // Final safety wait: ensure all DMA2D operations completed before returning
    while (hdma2d.Instance->CR & DMA2D_CR_START);
    
    // 4. Draw VU Meter (Overlay at top-ish)
    if (g_ShowVUMeter) drawVU();
    ProfStage(PROF_VU);

    // 5. Draw Buttons (Overlay at bottom)
    for(int i=0; i<buttonCount; i++) {
        Button* b = &buttons[i];
        uint32_t color = *b->toggleMode ? b->color : LCD_COLOR_DARKGRAY;
        FillRectDMA2D(back_fb, b->x, b->y, b->w, b->h, color);
        // MUST wait for the fill before the CPU writes the label. FillRectDMA2D only
        // *starts* a transfer; the engine paints the button top-down, so without this it
        // overwrites the first glyph rows the CPU has already written - which shows up as
        // the top of the leading character being cut, intermittently. (The header already
        // had this wait; the button loop never did.)
        while (hdma2d.Instance->CR & DMA2D_CR_START);
        BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
        BSP_LCD_SetBackColor(color);
        BSP_LCD_SetFont(&Font12);
        BSP_LCD_DisplayStringAt(b->x + 5, b->y + 10, (uint8_t*)b->text, LEFT_MODE);
    }
    ProfStage(PROF_BTN);

    // 6. Commit Frame (VSync-Locked Flip)
    // (no D-Cache clean of the framebuffer - see the note at the top of this function)
    
    // Ensure all DMA2D operations are finished
    while (hdma2d.Instance->CR & DMA2D_CR_START);
    
    // 6. Handle Background Tasks (Main Thread Context)
    // Check for FSK lines offloaded from Modem Task
    if (g_LineReady) {
        Tape_ProcessLine(g_ReadyLineBuf);
        g_LineReady = false;
    }

    // 7. Flip Buffers (Hardware VSync)

    // Update hardware address and request Vertical Blanking Reload
    // Drain any buffered framebuffer stores before the LTDC starts scanning this buffer.
    // Belt and braces: with triple buffering this buffer is not scanned until the next
    // vertical blank, by which time the store buffer has long since drained on its own.
    __DSB();

    // Use NoReload variant to ensure Atomic switch at VSync
    HAL_LTDC_SetAddress_NoReload(&hLtdcHandler, back_addr, 0);
    HAL_LTDC_Reload(&hLtdcHandler, LTDC_SRCR_VBR); 
    
    // No vertical-blank wait is needed with three buffers: the buffer rendered into next
    // is always two flips away from the one being scanned out, so the LTDC address change
    // (applied atomically at the next vertical blank by the VBR reload) cannot race us.
    // The old "wait for the flip" cost ~14 ms every frame. Note the SRCR.VBR status bit
    // never reads back cleared on this device, and CDSR.VSYNCS only helped because it is a
    // real signal - neither is needed now.
    //
    // The one hazard is lapping the display if the loop ever ran faster than the panel, so
    // cap the loop at the ~59.6 Hz refresh.
    //
    // YIELD rather than spin. This task is osPriorityNormal, the same as StartWiFiTask, and
    // time-slicing splits the CPU between them, so busy-waiting here steals CPU from the
    // task that services the ESP8266's blocking UART - which corrupts the FSK text being
    // streamed to /raw - and it also starves the FreeRTOS idle task, which is what pins the
    // on-screen CPU figure at 100%. osDelay(1) enforces the same cap while letting every
    // other task run.
    static uint32_t last_flip_ms = 0;
    uint32_t flip_now_ms;
    do {
        osDelay(1);
        flip_now_ms = HAL_GetTick();
    } while ((uint32_t)(flip_now_ms - last_flip_ms) < 17u);
    last_flip_ms = flip_now_ms;

    ProfStage(PROF_FLIP);

    front_buffer_idx = back_idx;
}


/* ---- Live waveform (spectrum chart 5) ---------------------------------------
   Two lanes showing the newest SCOPE_SAMPLES of the shared stereo capture ring as a
   min/max envelope per pixel column - the same shape as the M5CoreVuMix scope, minus
   its noise injection (this board has two real mics).

   The band is built in an SRAM stage and pushed out with DMA2D in 8-row batches, for
   the same reason drawPCMF1() stages its output: a direct CPU store into the SDRAM
   framebuffer costs ~31 cycles/pixel and this band is 96k pixels.

   Vertical scale is automatic (fast attack, slow release) because the mics sit around
   -68 dBFS while line-in can be close to full scale, so a fixed gain is always wrong
   for one of them.                                                                     */
#define SCOPE_SAMPLES     1024      /* ~21 ms of history at the TDM frame rate */
#define SCOPE_STAGE_ROWS  8
#define SCOPE_ATTACK      0.50f
#define SCOPE_RELEASE     0.02f
#define SCOPE_TARGET      0.80f     /* fraction of the half-lane the window peak fills */
#define SCOPE_COLOR_L     0xFF30C8E8u
#define SCOPE_COLOR_R     0xFFE8A020u
#define SCOPE_GRID_COLOR  0xFF202830u
#define SCOPE_AXIS_COLOR  0xFF304050u

static float    s_scopeGain    = 8.0f;
static uint32_t s_scopeHoldIdx = 0;

static void drawScope(void) {
    const int centreL  = UI_VIZ_TOP + 81;   /* lanes clear of the VU overlay */
    const int centreR  = UI_VIZ_TOP + 161;
    const int laneHalf = 33;

    static uint32_t stage[SCOPE_STAGE_ROWS * 480];
    static int16_t  yTopL[480], yBotL[480], yTopR[480], yBotR[480];

    if (!SpecFrozen()) s_scopeHoldIdx = g_PCMF1_RingIdx;
    const uint32_t endIdx = s_scopeHoldIdx;
    const uint32_t mask   = PCMF1_RING_SIZE - 1u;

    int winPeak = 0;
    for (int c = 0; c < 480; c++) {
        int a = (c * SCOPE_SAMPLES) / 480;
        int b = ((c + 1) * SCOPE_SAMPLES) / 480;
        if (b <= a) b = a + 1;

        int loL = 32767, hiL = -32768, loR = 32767, hiR = -32768;
        for (int i = a; i < b; i++) {
            const uint32_t idx = (endIdx - SCOPE_SAMPLES + (uint32_t)i) & mask;
            const int16_t vl = g_PCMF1_RingL[idx];
            const int16_t vr = g_PCMF1_RingR[idx];
            if (vl < loL) loL = vl;
            if (vl > hiL) hiL = vl;
            if (vr < loR) loR = vr;
            if (vr > hiR) hiR = vr;
        }

        const int aL = (hiL > -loL) ? hiL : -loL;
        const int aR = (hiR > -loR) ? hiR : -loR;
        if (aL > winPeak) winPeak = aL;
        if (aR > winPeak) winPeak = aR;

        /* Stash the envelope; the scaling cannot be applied until the peak is known. */
        yTopL[c] = (int16_t)hiL; yBotL[c] = (int16_t)loL;
        yTopR[c] = (int16_t)hiR; yBotR[c] = (int16_t)loR;
    }

    if (!SpecFrozen()) {
        float target = s_scopeGain;
        if (winPeak > 8) target = (SCOPE_TARGET * 32768.0f) / (float)winPeak;
        if (target < 1.0f)    target = 1.0f;
        if (target > 2048.0f) target = 2048.0f;
        s_scopeGain += (target - s_scopeGain) *
                       ((target < s_scopeGain) ? SCOPE_ATTACK : SCOPE_RELEASE);
    }

    const float scale = s_scopeGain * (1.0f / 32768.0f) * (float)laneHalf;

    for (int c = 0; c < 480; c++) {
        int y1 = centreL - (int)((float)yTopL[c] * scale);
        int y2 = centreL - (int)((float)yBotL[c] * scale);
        if (y1 > y2) { int t = y1; y1 = y2; y2 = t; }
        yTopL[c] = (int16_t)((y1 < centreL - laneHalf) ? centreL - laneHalf : y1);
        yBotL[c] = (int16_t)((y2 > centreL + laneHalf) ? centreL + laneHalf : y2);

        y1 = centreR - (int)((float)yTopR[c] * scale);
        y2 = centreR - (int)((float)yBotR[c] * scale);
        if (y1 > y2) { int t = y1; y1 = y2; y2 = t; }
        yTopR[c] = (int16_t)((y1 < centreR - laneHalf) ? centreR - laneHalf : y1);
        yBotR[c] = (int16_t)((y2 > centreR + laneHalf) ? centreR + laneHalf : y2);
    }

    uint32_t* back_fb = (uint32_t*)hLtdcHandler.LayerCfg[0].FBStartAdress;
    const int bandH = UI_VIZ_BOTTOM - UI_VIZ_TOP;

    for (int y0 = 0; y0 < bandH; y0 += SCOPE_STAGE_ROWS) {
        int rows = bandH - y0;
        if (rows > SCOPE_STAGE_ROWS) rows = SCOPE_STAGE_ROWS;
        memset(stage, 0, sizeof(uint32_t) * 480u * (size_t)rows);

        const int absTop = UI_VIZ_TOP + y0;

        for (int r = 0; r < rows; r++) {
            const int y = absTop + r;
            uint32_t* row = &stage[r * 480];
            const bool inL = (y >= centreL - laneHalf && y <= centreL + laneHalf);
            const bool inR = (y >= centreR - laneHalf && y <= centreR + laneHalf);
            if (inL || inR) {
                for (int x = 0; x < 480; x += 60) row[x] = SCOPE_GRID_COLOR;
                if (y == centreL || y == centreR) {
                    for (int x = 0; x < 480; x++) row[x] = SCOPE_AXIS_COLOR;
                }
            }
        }

        for (int c = 0; c < 480; c++) {
            int s0 = yTopL[c] - absTop;
            int s1 = yBotL[c] - absTop;
            if (s0 < 0) s0 = 0;
            if (s1 >= rows) s1 = rows - 1;
            for (int r = s0; r <= s1; r++) stage[r * 480 + c] = SCOPE_COLOR_L;

            s0 = yTopR[c] - absTop;
            s1 = yBotR[c] - absTop;
            if (s0 < 0) s0 = 0;
            if (s1 >= rows) s1 = rows - 1;
            for (int r = s0; r <= s1; r++) stage[r * 480 + c] = SCOPE_COLOR_R;
        }

        CopyBlockDMA2D(stage, back_fb + (uint32_t)absTop * 480u, 480, rows);
    }
}

static void drawSpectrum() {
    int bottomY = UI_VIZ_BOTTOM; int maxH = UI_VIZ_BOTTOM - UI_VIZ_TOP;
    uint32_t* back_fb = (uint32_t*)hLtdcHandler.LayerCfg[0].FBStartAdress;
    
    // WAIT for DMA2D background clear to finish before CPU starts drawing arrays over it
    while (hdma2d.Instance->CR & DMA2D_CR_START);
    ProfStage(PROF_VIZWAIT);

    if (g_SpectrumMode == SPECTRUM_MODE_SCOPE) {
        drawScope();
        return;
    }

    if (g_SpectrumMode == 1) {
        // --- 31/31 ISO Standard Stereo Split ---
        int barW = 7; 
        int totalW = 31 * barW;
        int leftX = (240 - totalW) / 2;
        int rightX = 240 + (240 - totalW) / 2;

        // Draw Divider (single DMA2D fill instead of 200 individual pixel stores)
        FillRectDMA2D(back_fb, 240, UI_VIZ_TOP, 1, UI_VIZ_BOTTOM - UI_VIZ_TOP, 0xFF555555);

        for(int i=0; i<31; i++) {
            // LEFT CHANNEL
            int hL = (g_SimulationMode) ? (fft_mag_sim[i] * maxH) / 255 : getLogBarHeight(vRealFFTL, i, maxH, g_SpectrumGain, g_ISO31_Map, 31);
            
            if (g_EnablePeakHold) {
                if ((float)hL >= g_SpectrumPeaks[i]) { g_SpectrumPeaks[i] = (float)hL; g_PeakHoldCount[i] = g_PeakHoldFrames; }
            }
            // Bar and peak both go through DMA2D. The engine fills at ~5.4 cycles/pixel
            // against ~31 for a CPU store to this non-cacheable SDRAM (both measured on
            // hardware), and the CPU is free while the transfer runs. Using DMA2D for the
            // peak as well means the CPU never writes into a region a transfer is filling.
            FillRectDMA2D(back_fb, leftX + i*barW, bottomY - hL, barW-1, hL, COLOR_SPEC_L);
            if (g_EnablePeakHold) {
                int peakY = bottomY - (int)g_SpectrumPeaks[i];
                if (peakY < UI_VIZ_TOP) peakY = UI_VIZ_TOP;
                FillRectDMA2D(back_fb, leftX + i*barW, peakY, barW-1, 2, COLOR_SPEC_L);
            }

            // RIGHT CHANNEL
            int hR = (g_SimulationMode) ? (fft_mag_sim[i] * maxH) / 255 : getLogBarHeight(vRealFFTR, i, maxH, g_SpectrumGain, g_ISO31_Map, 31);
            int rIdx = 31 + i;
            if (g_EnablePeakHold) {
                if ((float)hR >= g_SpectrumPeaks[rIdx]) { g_SpectrumPeaks[rIdx] = (float)hR; g_PeakHoldCount[rIdx] = g_PeakHoldFrames; }
            }
            FillRectDMA2D(back_fb, rightX + i*barW, bottomY - hR, barW-1, hR, COLOR_SPEC_R);
             if (g_EnablePeakHold) {
                int peakY = bottomY - (int)g_SpectrumPeaks[rIdx];
                if (peakY < UI_VIZ_TOP) peakY = UI_VIZ_TOP;
                FillRectDMA2D(back_fb, rightX + i*barW, peakY, barW-1, 2, COLOR_SPEC_R);
            }
        }
    } else if (g_SpectrumMode == 2) {
        // --- 62-Band LED Mono Mode ---
        int barW = 7; 
        int totalW = 62 * barW;
        int startX = (480 - totalW) / 2;
        int segH = 4;
        int gap = 1;
        int totalSegH = segH + gap;
        
        for(int i=0; i<62; i++) {
            int h = (g_SimulationMode) ? (fft_mag_sim[i] * maxH) / 255 : getLogBarHeight(vRealFFT, i, maxH, g_SpectrumGain, g_ISO62_Map, 62);
            
            if (g_EnablePeakHold) {
                if ((float)h >= g_SpectrumPeaks[i]) { g_SpectrumPeaks[i] = (float)h; g_PeakHoldCount[i] = g_PeakHoldFrames; }
            }

            // Draw LED Segments
            int numSegs = h / totalSegH;
            for (int s = 0; s < numSegs; s++) {
                uint32_t segColor;
                float percent = (float)(s * totalSegH) / (float)maxH;
                if (percent < 0.6f) segColor = LCD_COLOR_GREEN;
                else if (percent < 0.85f) segColor = LCD_COLOR_YELLOW;
                else segColor = LCD_COLOR_RED;
                
                // LED segments must stay per-segment because of the 1 px gap, but each one
                // goes through the DMA2D engine (R2M fill) rather than CPU stores: the
                // engine fills at ~5.4 cycles/pixel against ~31 for a CPU store to this
                // non-cacheable SDRAM. The peak marker uses DMA2D too so the CPU never
                // writes into a region a transfer is still filling.
                FillRectDMA2D(back_fb, startX + i*barW, bottomY - (s+1)*totalSegH + gap, barW-1, segH, segColor);
            }

            if (g_EnablePeakHold) {
                int peakY = bottomY - (int)g_SpectrumPeaks[i];
                if (peakY < UI_VIZ_TOP) peakY = UI_VIZ_TOP;
                // Peak dot color matches the segment level
                uint32_t peakColor;
                float pPercent = (float)(g_SpectrumPeaks[i]) / (float)maxH;
                if (pPercent < 0.6f) peakColor = LCD_COLOR_GREEN;
                else if (pPercent < 0.85f) peakColor = LCD_COLOR_YELLOW;
                else peakColor = LCD_COLOR_RED;

                FillRectDMA2D(back_fb, startX + i*barW, peakY, barW-1, 2, peakColor);
            }
        }
    } else if (g_SpectrumMode == 3) {
        // --- 31/31 ISO Standard Stereo Split LED Mode ---
        int barW = 7; 
        int totalW = 31 * barW;
        int leftX = (240 - totalW) / 2;
        int rightX = 240 + (240 - totalW) / 2;
        int segH = 4;
        int gap = 1;
        int totalSegH = segH + gap;

        // Draw Divider (single DMA2D fill instead of 200 individual pixel stores)
        FillRectDMA2D(back_fb, 240, UI_VIZ_TOP, 1, UI_VIZ_BOTTOM - UI_VIZ_TOP, 0xFF555555);

        for(int i=0; i<31; i++) {
            // LEFT CHANNEL LED
            int hL = (g_SimulationMode) ? (fft_mag_sim[i] * maxH) / 255 : getLogBarHeight(vRealFFTL, i, maxH, g_SpectrumGain, g_ISO31_Map, 31);
            if (g_EnablePeakHold) {
                if ((float)hL >= g_SpectrumPeaks[i]) { g_SpectrumPeaks[i] = (float)hL; g_PeakHoldCount[i] = g_PeakHoldFrames; }
            }
            int numSegsL = hL / totalSegH;
            for (int s = 0; s < numSegsL; s++) {
                uint32_t segColor;
                float percent = (float)(s * totalSegH) / (float)maxH;
                if (percent < 0.6f) segColor = LCD_COLOR_GREEN;
                else if (percent < 0.85f) segColor = LCD_COLOR_YELLOW;
                else segColor = LCD_COLOR_RED;
                FillRectDMA2D(back_fb, leftX + i*barW, bottomY - (s+1)*totalSegH + gap, barW-1, segH, segColor);
            }
            if (g_EnablePeakHold) {
                int peakY = bottomY - (int)g_SpectrumPeaks[i];
                if (peakY < UI_VIZ_TOP) peakY = UI_VIZ_TOP;
                uint32_t peakColor;
                float pPercent = (float)(g_SpectrumPeaks[i]) / (float)maxH;
                if (pPercent < 0.6f) peakColor = LCD_COLOR_GREEN;
                else if (pPercent < 0.85f) peakColor = LCD_COLOR_YELLOW;
                else peakColor = LCD_COLOR_RED;
                FillRectDMA2D(back_fb, leftX + i*barW, peakY, barW-1, 2, peakColor);
            }

            // RIGHT CHANNEL LED
            int hR = (g_SimulationMode) ? (fft_mag_sim[i] * maxH) / 255 : getLogBarHeight(vRealFFTR, i, maxH, g_SpectrumGain, g_ISO31_Map, 31);
            int rIdx = 31 + i;
            if (g_EnablePeakHold) {
                if ((float)hR >= g_SpectrumPeaks[rIdx]) { g_SpectrumPeaks[rIdx] = (float)hR; g_PeakHoldCount[rIdx] = g_PeakHoldFrames; }
            }
            int numSegsR = hR / totalSegH;
            for (int s = 0; s < numSegsR; s++) {
                uint32_t segColor;
                float percent = (float)(s * totalSegH) / (float)maxH;
                if (percent < 0.6f) segColor = LCD_COLOR_GREEN;
                else if (percent < 0.85f) segColor = LCD_COLOR_YELLOW;
                else segColor = LCD_COLOR_RED;
                FillRectDMA2D(back_fb, rightX + i*barW, bottomY - (s+1)*totalSegH + gap, barW-1, segH, segColor);
            }
            if (g_EnablePeakHold) {
                int peakY = bottomY - (int)g_SpectrumPeaks[rIdx];
                if (peakY < UI_VIZ_TOP) peakY = UI_VIZ_TOP;
                uint32_t peakColor;
                float pPercent = (float)(g_SpectrumPeaks[rIdx]) / (float)maxH;
                if (pPercent < 0.6f) peakColor = LCD_COLOR_GREEN;
                else if (pPercent < 0.85f) peakColor = LCD_COLOR_YELLOW;
                else peakColor = LCD_COLOR_RED;
                FillRectDMA2D(back_fb, rightX + i*barW, peakY, barW-1, 2, peakColor);
            }
        }
    } else {
        // --- 62-Band ISO Standard Mono Mode ---
        int barW = 7; 
        int totalW = 62 * barW;
        int startX = (480 - totalW) / 2;
        
        for(int i=0; i<62; i++) {
            int h = (g_SimulationMode) ? (fft_mag_sim[i] * maxH) / 255 : getLogBarHeight(vRealFFT, i, maxH, g_SpectrumGain, g_ISO62_Map, 62);
            
            if (g_EnablePeakHold) {
                if ((float)h >= g_SpectrumPeaks[i]) { g_SpectrumPeaks[i] = (float)h; g_PeakHoldCount[i] = g_PeakHoldFrames; }
            }

            uint32_t barColor = heatARGB[i*4%256];
            FillRectDMA2D(back_fb, startX + i*barW, bottomY - h, barW-1, h, barColor);
            if (g_EnablePeakHold) {
                int peakY = bottomY - (int)g_SpectrumPeaks[i];
                if (peakY < UI_VIZ_TOP) peakY = UI_VIZ_TOP;
                FillRectDMA2D(back_fb, startX + i*barW, peakY, barW-1, 2, barColor);
            }
        }
    }
}

static void drawWaterfall() {
    int topY = UI_VIZ_TOP;
    int height = UI_VIZ_BOTTOM - UI_VIZ_TOP; // Exactly 200
    int width = WFALL_WIDTH; // 480
    uint32_t* wfall_fb = (uint32_t*)WFALL_FB_ADDRESS;

    // 1. Advance Circular Head (frame-rate corrected).
    //    g_AnimScale rows per frame keeps the original rows-per-second scroll speed now
    //    that the render loop runs at the panel refresh rate. On frames where the head does
    //    not move the blit below still runs, so both framebuffers keep identical content.
    static float wfallRowAcc = 0.0f;
    wfallRowAcc += g_AnimScale;
    int rowsToAdvance = (int)wfallRowAcc;
    if (rowsToAdvance > 8) rowsToAdvance = 8;   // clamp after a long stall
    wfallRowAcc -= (float)rowsToAdvance;

    for (int r = 0; r < rowsToAdvance; r++) {
        g_WfallHead--;
        if (g_WfallHead < 0) g_WfallHead = height - 1;
    }
    
    // 2. Render the newest row into a line buffer (identical for every row advanced this
    //    frame, because the FFT only updates between frames).
    static uint32_t newRowBuf[WFALL_WIDTH];
    if (g_SimulationMode) {
        for(int x=0; x<width; x++) {
            int bin = (x * 64) / width;
            newRowBuf[x] = wfall_lut[fft_mag_sim[bin % 64]];
        }
    } else {
        float aMax = 0.5f;
        for(int i=2; i<FFT_SIZE/2; i++) if(vRealFFT[i] > aMax) aMax = vRealFFT[i];

        for(int x=0; x<width; x++) {
            int bin = (x * (FFT_SIZE/2)) / width;
            if (bin < 2) bin = 2;
            float mag = vRealFFT[bin];
            int cIdx = (int)((mag * g_WaterfallGain / aMax) * 255.0f);
            if(cIdx > 255) cIdx = 255;
            newRowBuf[x] = wfall_lut[cIdx];
        }
    }

    // Write the row into every ring slot the head moved over this frame. The newest row
    // lands at g_WfallHead, the next-newest at g_WfallHead+1, and so on. If the head did
    // not move (rowsToAdvance == 0) the newest row is refreshed in place, which is what
    // the original per-frame code did.
    int rowsToFill = (rowsToAdvance > 0) ? rowsToAdvance : 1;
    for (int r = 0; r < rowsToFill; r++) {
        int idx = g_WfallHead + r;
        if (idx >= height) idx -= height;
        memcpy(&wfall_fb[idx * width], newRowBuf, width * sizeof(uint32_t));
    }

    // Clean the refreshed slots in D-Cache
    // (removed: the ring is non-cacheable and the D-Cache is disabled, so this walked
    //  60 cache lines per frame for nothing)

    // 3. Draw Circular Buffer to Screen using DMA2D (Two chunks)
    uint32_t back_fb_addr = hLtdcHandler.LayerCfg[0].FBStartAdress;
    uint32_t* screen_ptr = (uint32_t*)(back_fb_addr + topY * 480 * 4);
    
    // Part A: From Head to Bottom of buffer
    int rowsA = height - g_WfallHead;
    CopyBlockDMA2D(&wfall_fb[g_WfallHead * width], screen_ptr, width, rowsA);
    
    // Part B: Wrap around from top of buffer to (Head - 1)
    if (g_WfallHead > 0) {
        int rowsB = g_WfallHead;
        CopyBlockDMA2D(wfall_fb, &screen_ptr[rowsA * width], width, rowsB);
    }
}

static void drawPCMF1() {
    int startY = UI_VIZ_TOP;
    int height = UI_VIZ_BOTTOM - UI_VIZ_TOP; // 200 lines
    uint32_t* back_fb = (uint32_t*)hLtdcHandler.LayerCfg[0].FBStartAdress;
    
    // PCM-F1 Constants
    const int BIT_WIDTH = 3;
    const int BITS_PER_LINE = 137;
    const int TOTAL_WIDTH = BITS_PER_LINE * BIT_WIDTH; // 411
    const int X_OFFSET = (480 - TOTAL_WIDTH) / 2;
    
    // Each line needs 6 mono samples (3 stereo frames).
    // 200 lines * 3 frames = 600 stereo frames (1200 mono samples).
    int ringReadIdx = (g_PCMF1_RingIdx - 600 + PCMF1_RING_SIZE) % PCMF1_RING_SIZE;
    int monoReadIdx = 0;
    
    uint8_t bits[137];

    // Stage the band in internal SRAM and push it out with DMA2D bursts.
    // Drawing straight into the SDRAM framebuffer costs ~126 cycles PER STORE (measured:
    // 82,200 stores = 50.6 ms per frame), because each single-beat CPU write waits for a
    // full FMC/SDRAM round trip. The DMA2D reaches ~122 MB/s on the same memory, so the
    // rows are built in SRAM1 (.bss lives at 0x20010000 - see the linker script) and copied
    // out in batches. Batch boundaries land on row multiples so one burst copy covers each.
    // The bit loop never writes the margins (x < 34 or x > 444), so clearing the stage once
    // per frame keeps them black; previously they just retained whatever was already there.
    #define PCMF1_STAGE_ROWS 8
    static uint32_t pcmStage[PCMF1_STAGE_ROWS * 480];
    memset(pcmStage, 0, sizeof(pcmStage));

    for (int y = 0; y < height; y++) {
        int batchRow = y % PCMF1_STAGE_ROWS;
        uint32_t *dest_row = &pcmStage[batchRow * 480];
        
        memset(bits, 0, sizeof(bits));
        // Sync pattern: 0 1 0 1
        bits[0]=0; bits[1]=1; bits[2]=0; bits[3]=1; 
        // Control: 1 1 1 1 0
        bits[132]=1; bits[133]=1; bits[134]=1; bits[135]=1; bits[136]=0;

        uint16_t w[6], q_bits[6];
        for(int i = 0; i < 6; i++) {
            int16_t samp;
            if (monoReadIdx % 2 == 0) {
                samp = g_PCMF1_RingL[ringReadIdx];
            } else {
                samp = g_PCMF1_RingR[ringReadIdx];
                ringReadIdx = (ringReadIdx + 1) % PCMF1_RING_SIZE;
            }
            w[i] = (samp >> 2) & 0x3FFF; // 14-bit
            q_bits[i] = samp & 0x03;      // 2-bit
            monoReadIdx++;
        }
        
        uint16_t p = w[0]^w[1]^w[2]^w[3]^w[4]^w[5];
        // Q parity calculation (LSbs interleaved)
        uint16_t q = (q_bits[0] << 12) | (q_bits[1] << 10) | (q_bits[2] << 8) |
                    (q_bits[3] << 6)  | (q_bits[4] << 4)  | (q_bits[5] << 2);
        
        // Interleave logic (history of 128 lines)
        int hist_idx = global_enc_line % 128;
        for(int i=0; i<6; i++) enc_hist_w[hist_idx][i] = w[i];
        enc_hist_p[hist_idx] = p;
        enc_hist_q[hist_idx] = q;

        // Pack interleaved words
        uint16_t words_to_pack[7];
        words_to_pack[0] = enc_hist_w[(global_enc_line - 0   + 128) % 128][0];
        words_to_pack[1] = enc_hist_w[(global_enc_line - 16  + 128) % 128][1];
        words_to_pack[2] = enc_hist_w[(global_enc_line - 32  + 128) % 128][2];
        words_to_pack[3] = enc_hist_w[(global_enc_line - 48  + 128) % 128][3];
        words_to_pack[4] = enc_hist_w[(global_enc_line - 64  + 128) % 128][4];
        words_to_pack[5] = enc_hist_w[(global_enc_line - 80  + 128) % 128][5];
        words_to_pack[6] = enc_hist_p[(global_enc_line - 96  + 128) % 128];
        // words_to_pack[7] = enc_hist_q[(global_enc_line - 112 + 128) % 128]; // Q is at bits 118+

        for (int w_idx=0; w_idx<7; w_idx++) {
            for(int b=0; b<14; b++) {
                bits[4+(w_idx*14)+b] = ((words_to_pack[w_idx]>>(13-b))&1);
            }
        }

        uint16_t crc = crc16_ccitt(bits, 4, 98);
        for (int b=0; b<16; b++) bits[102+b] = ((crc>>(15-b))&1);
        
        // Final bits (Q area)
        uint16_t line_q = enc_hist_q[(global_enc_line - 112 + 128) % 128];
        for (int b=0; b<14; b++) bits[118+b] = ((line_q>>(13-b))&1);

        global_enc_line++;

        // Draw bits (into the SRAM stage - see the staging note above).
        // Pointer walk with no per-pixel index arithmetic, and runs of equal colour filled
        // as one span. The [CAL] line in the boot log shows execution here is
        // INSTRUCTION-limited, not memory-limited: three identical store loops measure
        // 14 (stack) / 31 (SRAM) / 38 (SDRAM) cycles per iteration, so the destination
        // memory costs only ~7 cycles and the real lever is executing fewer instructions
        // per pixel. The previous code recomputed X_OFFSET + b*BIT_WIDTH + px for every
        // one of the 411 stores in a row.
        {
            uint32_t* p = dest_row + X_OFFSET;
            int b = 0;
            while (b < BITS_PER_LINE) {
                uint32_t color = bits[b] ? LCD_COLOR_WHITE : LCD_COLOR_BLACK;
                int end = b + 1;
                while (end < BITS_PER_LINE &&
                       ((bits[end] ? LCD_COLOR_WHITE : LCD_COLOR_BLACK) == color)) {
                    end++;
                }
                int n = (end - b) * BIT_WIDTH;
                for (int i = 0; i < n; i++) p[i] = color;
                p += n;
                b = end;
            }
        }

        // Push the finished batch with a single burst copy. 200 rows / 8 = 25 transfers.
        if (batchRow == PCMF1_STAGE_ROWS - 1 || y == height - 1) {
            CopyBlockDMA2D(pcmStage,
                            back_fb + ((startY + y - batchRow) * 480),
                            480, batchRow + 1);
        }
    }
}

static void drawVU() {
    int w = g_ShowFSKEncode ? 200 : 400; 
    int h = 12; int x = 40;
    int yL = UI_HEADER_H + 5; int yR = UI_HEADER_H + 20;

    // Logarithmic (dB) Scaling for "Sensitive" Meters
    // Range: -70dB to +3dB (Headroom for FSK pinning)
    // Using log10f(rms + offset) for stability. 0dB = 1.0f (Target)
    float dbL = 20.0f * log10f((peakL * g_VUGain) / g_AudioGain + 0.000001f);
    float dbR = 20.0f * log10f((peakR * g_VUGain) / g_AudioGain + 0.000001f);
    
    // Calibration: map -60dB -> 0%, 0dB -> 90%, +6dB -> 100%
    // This ensures headroom and prevents pinning.
    const float minDb = -60.0f;
    const float maxDb = 6.0f;
    
    float normL = (dbL - minDb) / (maxDb - minDb);
    if (normL < 0) normL = 0.0f; 
    if (normL > 1.0f) normL = 1.0f;
    float normR = (dbR - minDb) / (maxDb - minDb);
    if (normR < 0) normR = 0.0f; 
    if (normR > 1.0f) normR = 1.0f;

    int lL = (int)(normL * w);
    int rL = (int)(normR * w);
    
    uint32_t* back_fb = (uint32_t*)hLtdcHandler.LayerCfg[0].FBStartAdress;

    if (g_EnablePeakHold) {
        // Attack Logic: Keep instant response in draw loop
        if ((float)lL >= g_VUPeaks[0]) {
            g_VUPeaks[0] = (float)lL;
            g_VUPeakHoldCount[0] = g_PeakHoldFrames; 
        }
        
        if ((float)rL >= g_VUPeaks[1]) {
            g_VUPeaks[1] = (float)rL;
            g_VUPeakHoldCount[1] = g_PeakHoldFrames;
        }
    }

    // Draw L Channel (Green)
    if(lL > 0) FillRectDMA2D(back_fb, x, yL, lL, h, LCD_COLOR_GREEN);
    // Draw L Peak (Green, 4px wide, CPU)
    if(g_EnablePeakHold && g_VUPeaks[0] > 0) {
        int pxBase = x + (int)g_VUPeaks[0];
        for(int py=0; py<h; py++) {
            uint32_t* row = &back_fb[(yL + py) * 480 + pxBase];
            for(int px=0; px<4; px++) row[px] = LCD_COLOR_GREEN;
        }
    }

    // Draw R Channel (Red)
    if(rL > 0) FillRectDMA2D(back_fb, x, yR, rL, h, LCD_COLOR_RED);
    // Draw R Peak (Red, 4px wide, CPU)
    if(g_EnablePeakHold && g_VUPeaks[1] > 0) {
        int pxBase = x + (int)g_VUPeaks[1];
        for(int py=0; py<h; py++) {
            uint32_t* row = &back_fb[(yR + py) * 480 + pxBase];
            for(int px=0; px<4; px++) row[px] = LCD_COLOR_RED;
        }
    }
}

// --- FSK Buffering State Reset ---
// This ensures that when encoding starts, we immediately buffer Sec 0
static uint32_t g_lastGenSec = 0xFFFFFFFF;
static int g_repeatCount = 0;
void FSK_Reset_Buffering_State(void) {
    g_lastGenSec = 0xFFFFFFFF;
    g_repeatCount = 0;
    // Also clear the FIFO to prevent stale audio from previous runs
    g_FSK_FIFO_ReadIdx = 0;
    g_FSK_FIFO_WriteIdx = 0;
}

static void UpdateFSKEncode(void) {
    if (!g_IsEncoding) return;
    
    // Auto-Stop Check
    if (g_EncodeSeconds >= g_EncodeDuration * 60) {
        g_IsEncoding = false;
        addFSKDisplayString("\n### ENCODING COMPLETE\n");
        return;
    }

    // Update real-time clock for UI display
    uint32_t now = HAL_GetTick();
    if (now - g_LastEncodeTick >= 1000) {
        g_LastEncodeTick = now;
        g_EncodeSeconds++;
    }

    // FIFO Management: Buffer ahead
    uint32_t used = (g_FSK_FIFO_WriteIdx >= g_FSK_FIFO_ReadIdx) ? 
                    (g_FSK_FIFO_WriteIdx - g_FSK_FIFO_ReadIdx) :
                    (FSK_FIFO_SIZE - (g_FSK_FIFO_ReadIdx - g_FSK_FIFO_WriteIdx));
    
    // Fill the buffer when we have at least 66000 empty spots in the FIFO
    // A 1-second block at 300 baud is roughly 49600 samples.
    if (used <= (FSK_FIFO_SIZE - 66000)) {
        uint32_t secToGen;
        if (g_lastGenSec == 0xFFFFFFFF) {
            secToGen = 0;
            g_repeatCount = 1;
        } else {
            if (g_repeatCount < 4) {
                secToGen = g_lastGenSec;
                g_repeatCount++;
            } else {
                secToGen = g_lastGenSec + 1;
                g_repeatCount = 1;
            }
        }
        
        if (secToGen < g_EncodeDuration * 60) {
            g_lastGenSec = secToGen;
            
            char dctBuf[48];
            snprintf(dctBuf, sizeof(dctBuf), "DCT0%c_01_aaaaaaaaaa_%04d_%04d\n", g_EncodeSide, (int)secToGen, (int)secToGen);
            addFSKDisplayString(dctBuf);
            
            // 65536 is absolutely required to prevent buffer truncation at 300 baud!
            // Map the colossal 131KB temporary block generator to unused external SDRAM at 0xC0380000
            int16_t* txBuf = (int16_t*)0xC0380000; 
            size_t samplesGenerated = FSK_Modem_GenerateTX(&g_TxModem, dctBuf, txBuf, 65536);
            if (samplesGenerated > 0) {
                for(size_t i=0; i<samplesGenerated; i++) {
                    FSK_FIFO_Push(txBuf[i]);
                }
                printf("FSK: Buffered %d samples for Sec %d\n", (int)samplesGenerated, (int)secToGen);
            }
        }
    }
}

static void drawFSKText(void) {
    BSP_LCD_SetTextColor(LCD_COLOR_DARKGREEN);
    BSP_LCD_SetBackColor(LCD_COLOR_BLACK);
    BSP_LCD_SetFont(&Font12);
    // WAIT for any previous DMA2D operations to finish before CPU writes text
    while (hdma2d.Instance->CR & DMA2D_CR_START);

    BSP_LCD_SetTextColor(LCD_COLOR_GREEN); // Use bright green for high visibility
    BSP_LCD_SetBackColor(LCD_COLOR_BLACK);
    BSP_LCD_SetFont(&Font12);
    
    int startY = UI_VIZ_TOP + 40;
    int endY = UI_VIZ_BOTTOM;
    int lineHeight = 12;
    
    // Split screen logic: FSK Log on left (0-240), Stats on right (240-480)
    int wrapCount = 34; // Adjusted for Font12 (7px wide, 240/7 = 34)

    // Draw Vertical Separator
    uint32_t* back_fb = (uint32_t*)hLtdcHandler.LayerCfg[0].FBStartAdress;
    for(int i=startY; i<endY; i++) back_fb[i*480 + splitX] = 0xFF555555;

    // --- Left Side: FSK Log ---
    static int logicalLineStarts[128]; // Stack safety (static)
    int logicalLineCount = 0;
    int currentLineLen = 0;

    vTaskSuspendAll();
    int textLen = g_FSKTextLen;
    // Snapshot the text for rendering so we can release the scheduler early
    static char textSnap[2048];
    memcpy(textSnap, g_FSKText, textLen);
    xTaskResumeAll();

    logicalLineStarts[0] = 0;
    logicalLineCount = 1;

    for (int i = 0; i < textLen; i++) {
        char c = textSnap[i];
        currentLineLen++;
        if (c == '\n' || currentLineLen >= wrapCount) {
            if (logicalLineCount < 128) logicalLineStarts[logicalLineCount++] = i + 1;
            currentLineLen = 0;
        }
    }
    if (logicalLineCount > 0 && logicalLineStarts[logicalLineCount-1] >= textLen && textLen > 0) logicalLineCount--;

    int y = startY;
    BSP_LCD_SetFont(&Font12);
    
    // 1. Draw Static Header (Current Mapped Track)
    if (g_CurrentMappedRecord[0] != '\0') {
        BSP_LCD_SetTextColor(LCD_COLOR_YELLOW); // Highlights the mapped record
        BSP_LCD_DisplayStringAt(10, y, (uint8_t*)g_CurrentMappedRecord, LEFT_MODE);
        y += lineHeight;
        // Draw a small separator line
        FillRectDMA2D(back_fb, 10, y + 2, splitX - 20, 1, 0xFF555555);
        y += 6;
    }
    
    // 2. Draw Scrolling FSK Log
    BSP_LCD_SetTextColor(LCD_COLOR_GREEN);
    int availableHeight = endY - y;
    int scrollLinesToShow = availableHeight / lineHeight;
    if (scrollLinesToShow > 11) scrollLinesToShow = 11; // Safety limit
    
    int linesToShow = (logicalLineCount > scrollLinesToShow) ? scrollLinesToShow : logicalLineCount;
    int startLineIdx = logicalLineCount - linesToShow;
    
    for (int l = 0; l < linesToShow; l++) {
        int charStart = logicalLineStarts[startLineIdx + l];
        int charEnd = (startLineIdx + l + 1 < logicalLineCount) ? logicalLineStarts[startLineIdx + l + 1] : textLen;
        int len = charEnd - charStart;
        if (len <= 0) continue;
        
        char lineBuf[64];
        if (len > 60) len = 60;
        memcpy(lineBuf, &textSnap[charStart], len);
        lineBuf[len] = '\0';
        
        // Clean line endings
        for(int k=0; k<len; k++) if(lineBuf[k] == '\r' || lineBuf[k] == '\n') lineBuf[k] = '\0';

        if (lineBuf[0] != '\0') {
            BSP_LCD_DisplayStringAt(10, y, (uint8_t*)lineBuf, LEFT_MODE);
        }
        y += lineHeight;
    }

    // --- Right Side: TapeStats or FSK Encode Panel ---
    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    y = startY;
    int statsX = splitX + 10;
    
    if (g_ShowFSKEncode) {
        // --- FSK Encode Panel (Optimized Layout) ---
        y = UI_VIZ_TOP + 5; // Start earlier to save space
        
        // Row 1: Baud Rate [ < ] [ BAUD ] [ > ]
        BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
        BSP_LCD_DisplayStringAt(statsX, y + 8, (uint8_t*)"Baud:", LEFT_MODE);
        
        int bx = statsX + 45;
        // Left Arrow
        BSP_LCD_DrawRect(bx, y, 58, 30);
        BSP_LCD_DisplayStringAt(bx + (58 - 7)/2, y + 8, (uint8_t*)"<", LEFT_MODE); bx += 63;
        // Baud Value (Center)
        BSP_LCD_DrawRect(bx, y, 58, 30);
        char bBuf[16]; snprintf(bBuf, sizeof(bBuf), "%d%s", (int)g_BaudRate, g_FSKProportionalMode ? "*" : "");
        BSP_LCD_DisplayStringAt(bx + (58 - strlen(bBuf)*7)/2, y + 8, (uint8_t*)bBuf, LEFT_MODE); bx += 63;
        // Right Arrow
        BSP_LCD_DrawRect(bx, y, 58, 30);
        BSP_LCD_DisplayStringAt(bx + (58 - 7)/2, y + 8, (uint8_t*)">", LEFT_MODE);
        y += 40;
        
        // Row 2: Side Selection [SIDE A] [SIDE B]
        BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
        BSP_LCD_DisplayStringAt(statsX, y + 8, (uint8_t*)"Side:", LEFT_MODE);
        bx = statsX + 45;
        // Side A
        BSP_LCD_SetTextColor(g_EncodeSide == 'A' ? LCD_COLOR_GREEN : 0xFF555555);
        BSP_LCD_DrawRect(bx, y, 58, 30);
        BSP_LCD_DisplayStringAt(bx + 11, y + 8, (uint8_t*)"A", LEFT_MODE); bx += 63;
        // Side B
        BSP_LCD_SetTextColor(g_EncodeSide == 'B' ? LCD_COLOR_GREEN : 0xFF555555);
        BSP_LCD_DrawRect(bx, y, 58, 30);
        BSP_LCD_DisplayStringAt(bx + 11, y + 8, (uint8_t*)"B", LEFT_MODE);
        
        y += 40;
        
        // Duration Buttons
        int durations[] = {45, 90, 120, 240};
        const char* dLabels[] = {"45M", "90M", "120M", "240M"};
        bx = statsX;
        for(int i=0; i<4; i++) {
            bool active = g_IsEncoding && g_EncodeDuration == durations[i];
            BSP_LCD_SetTextColor(active ? LCD_COLOR_YELLOW : (g_IsEncoding ? 0xFF555555 : LCD_COLOR_WHITE));
            BSP_LCD_DrawRect(bx, y, 50, 30);
            BSP_LCD_DisplayStringAt(bx + (50 - strlen(dLabels[i])*7)/2, y + 8, (uint8_t*)dLabels[i], LEFT_MODE);
            bx += 58;
        }
        y += 40;
        
        if (g_IsEncoding) {
            BSP_LCD_SetTextColor(LCD_COLOR_ORANGE);
            char pBuf[32];
            int mins = g_EncodeSeconds / 60;
            int secs = g_EncodeSeconds % 60;
            snprintf(pBuf, sizeof(pBuf), "PROG: %02d:%02d / %d:00", mins, secs, g_EncodeDuration);
            BSP_LCD_DisplayStringAt(statsX, y, (uint8_t*)pBuf, LEFT_MODE);
            y += 15;
            BSP_LCD_SetTextColor(LCD_COLOR_RED);
            BSP_LCD_DrawRect(statsX, y, 190, 25);
            BSP_LCD_DisplayStringAt(statsX + 40, y + 5, (uint8_t*)"STOP ENCODING", LEFT_MODE);
        }

    } else {
        // --- Original TapeStats ---
        char sBuf[64];
        
        int snrInt = (int)g_Modem.lastSNR;
        int snrDec = (int)((g_Modem.lastSNR - snrInt) * 100);
        if(snrDec < 0) snrDec = -snrDec;
        
        // Speed Offset Calculation
        float speedOffset = 0;
        if (g_Modem.lastMeasuredBaud > 0) {
            speedOffset = (g_Modem.lastMeasuredBaud - g_BaudRate) * 100.0f / g_BaudRate;
        }
        int offInt = (int)speedOffset;
        int offDec = (int)((speedOffset - offInt) * 10);
        if(offDec < 0) offDec = -offDec;
        if(offInt < 0) offInt = -offInt;
        char sign = (speedOffset >= 0) ? '+' : '-';

        snprintf(sBuf, sizeof(sBuf), "Baud: %d%s (%c%d.%d%%) | SNR: %d.%02d", 
                 (int)g_Modem.lastMeasuredBaud, g_FSKProportionalMode ? "*" : "",
                 sign, (int)offInt, (int)offDec, (int)snrInt, (int)snrDec);
        BSP_LCD_DisplayStringAt(statsX, y, (uint8_t*)sBuf, LEFT_MODE); y += lineHeight;

        snprintf(sBuf, sizeof(sBuf), "Side: %c | Stops: %d", g_TapeStats.currentSide, g_TapeStats.totalStops);
        BSP_LCD_DisplayStringAt(statsX, y, (uint8_t*)sBuf, LEFT_MODE); y += lineHeight;

        snprintf(sBuf, sizeof(sBuf), "Mode: %s", g_TapeStats.isDctMode ? "DCT" : "Generic");
        BSP_LCD_SetTextColor(g_TapeStats.isDctMode ? LCD_COLOR_CYAN : LCD_COLOR_MAGENTA);
        BSP_LCD_DisplayStringAt(statsX, y, (uint8_t*)sBuf, LEFT_MODE); y += lineHeight + 4;

        BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
        int h = g_TapeStats.lastTotalTime / 3600;
        int m = (g_TapeStats.lastTotalTime % 3600) / 60;
        int s = g_TapeStats.lastTotalTime % 60;
        snprintf(sBuf, sizeof(sBuf), "Total: %d (%02d:%02d:%02d)", g_TapeStats.logLineCount, h, m, s);
        BSP_LCD_DisplayStringAt(statsX, y, (uint8_t*)sBuf, LEFT_MODE); y += lineHeight;
        
        snprintf(sBuf, sizeof(sBuf), "Errors: %d", g_TapeStats.dataErrors);
        BSP_LCD_SetTextColor(g_TapeStats.dataErrors > 0 ? LCD_COLOR_RED : LCD_COLOR_GREEN);
        BSP_LCD_DisplayStringAt(statsX, y, (uint8_t*)sBuf, LEFT_MODE); y += lineHeight + 4;
        
        BSP_LCD_SetTextColor(LCD_COLOR_YELLOW);
        float sideAPerc = (g_TapeStats.sideALineCount > 0) ? ((float)g_TapeStats.sideAErrors * 100.0f / (float)g_TapeStats.sideALineCount) : 0.0f;
        int saInt = (int)sideAPerc; int saDec = (int)((sideAPerc - saInt) * 100); if(saDec < 0) saDec = -saDec;
        snprintf(sBuf, sizeof(sBuf), "Side A: %d/%d (%d.%02d%%)", g_TapeStats.sideAErrors, g_TapeStats.sideALineCount, saInt, saDec);
        BSP_LCD_DisplayStringAt(statsX, y, (uint8_t*)sBuf, LEFT_MODE); y += lineHeight;

        float sideBPerc = (g_TapeStats.sideBLineCount > 0) ? ((float)g_TapeStats.sideBErrors * 100.0f / (float)g_TapeStats.sideBLineCount) : 0.0f;
        int sbInt = (int)sideBPerc; int sbDec = (int)((sideBPerc - sbInt) * 100); if(sbDec < 0) sbDec = -sbDec;
        snprintf(sBuf, sizeof(sBuf), "Side B: %d/%d (%d.%02d%%)", g_TapeStats.sideBErrors, g_TapeStats.sideBLineCount, sbInt, sbDec);
        BSP_LCD_DisplayStringAt(statsX, y, (uint8_t*)sBuf, LEFT_MODE); y += lineHeight + 4;

        BSP_LCD_SetTextColor(LCD_COLOR_CYAN);
        snprintf(sBuf, sizeof(sBuf), "Format Err: L=%d N=%d", g_TapeStats.dataLengthErrors, g_TapeStats.dataErrors);
        BSP_LCD_DisplayStringAt(statsX, y, (uint8_t*)sBuf, LEFT_MODE);
        y += lineHeight;

        // --- Metadata HUD ---
        if (g_HasMetadata) {
            y += 4; 
            BSP_LCD_SetTextColor(LCD_COLOR_ORANGE);
            
            char* filename = strrchr(g_CurrentTrack.sourcePath, '/');
            if (!filename) filename = strrchr(g_CurrentTrack.sourcePath, '\\');
            if (filename) filename++; else filename = g_CurrentTrack.sourcePath;

            char displayBuf[160];
            snprintf(displayBuf, sizeof(displayBuf), "FILE: %s", filename);

            int remain = strlen(displayBuf);
            char* ptr = displayBuf;
            while (remain > 0 && y < 272 - lineHeight) {
                char chunk[32];
                int take = (remain > 22) ? 22 : remain; // Harder wrap for right side
                strncpy(chunk, ptr, take);
                chunk[take] = '\0';
                BSP_LCD_DisplayStringAt(statsX, y, (uint8_t*)chunk, LEFT_MODE);
                y += lineHeight; ptr += take; remain -= take;
        }
    }
    
    // No more global resume here, it's handled inside the logical blocks
    }
}

static void initButtons() {
    buttonCount = 0; int bY = 230, bW = 58, bG = 8;
    // Buttons 0-4
    buttons[buttonCount++] = (Button){10, bY, bW, 30, "SPEC", toggleSpectrum, LCD_COLOR_BLUE, &g_ShowSpectrum};
    buttons[buttonCount++] = (Button){10+(bW+bG), bY, bW, 30, "VU", toggleVU, LCD_COLOR_BLUE, &g_ShowVUMeter};
    buttons[buttonCount++] = (Button){10+(bW+bG)*2, bY, bW, 30, vu_gain_texts[vu_gain_idx], cycleVUGain, LCD_COLOR_MAGENTA, &g_GainAlwaysActive};
    buttons[buttonCount++] = (Button){10+(bW+bG)*3, bY, bW, 30, "WFALL", toggleWaterfall, LCD_COLOR_BLUE, &g_ShowWaterfall};
    buttons[buttonCount++] = (Button){10+(bW+bG)*4, bY, bW, 30, "FSK", toggleFSK, LCD_COLOR_YELLOW, &g_ShowFSK};
    
    // FSKe replacement for SIM when FSK is active
    if (g_ShowFSK) {
        const char* fskLabel = "FSKenc";
        buttons[buttonCount++] = (Button){10+(bW+bG)*5, bY, bW, 30, fskLabel, toggleSim, LCD_COLOR_BROWN, &g_ShowFSKEncode};
    } else {
        buttons[buttonCount++] = (Button){10+(bW+bG)*5, bY, bW, 30, "SIM", toggleSim, LCD_COLOR_BROWN, &g_SimulationMode};
    }
    
    // Button 6
    buttons[buttonCount++] = (Button){10+(bW+bG)*6, bY, bW, 30, "IN:MIC", toggleInput, LCD_COLOR_CYAN, &g_InputLineIn};
}

static void handleTouch() {
    TS_StateTypeDef ts; if(!ts_enabled) return;
    // BSP_TS_GetState() is a BLOCKING I2C transaction and measured ~7.6 ms of every frame.
    // The UI already debounces accepted touches by 200 ms, so polling every 3rd frame is
    // invisible to the user and reclaims most of that time.
    static uint8_t tsPollSkip = 0;
    if ((++tsPollSkip % 3) != 0) return;
    BSP_TS_GetState(&ts);
    if(ts.touchDetected) {
        static uint32_t lastT = 0; if(HAL_GetTick() - lastT < 200) return;
        lastT = HAL_GetTick();
        
        // 1. Header Zone (Top 30px) - 3 Buttons (Left, Center, Right)
        if (ts.touchY[0] < UI_VIZ_TOP) {
            int headerZone = ts.touchX[0] / 160;
            if (headerZone == 0) {
                // Left Button: Toggle between System Stats and Wi-Fi Info
                g_HeaderView = (g_HeaderView + 1) % 2;
                printf("[UI] Header Left Tapped -> HeaderView: %d\r\n", g_HeaderView);
            } else if (headerZone == 1) {
                // Center Button: Toggle Response Behavior (Fast vs Slow)
                g_EnableAesthetics = !g_EnableAesthetics;
                printf("[UI] Header Center Tapped -> Aesthetics (Resp): %d\r\n", g_EnableAesthetics);
            } else if (headerZone == 2) {
                // Right Button: Toggle FSK Proportional Tape-Speed Scaling Mode
                g_FSKProportionalMode = !g_FSKProportionalMode;
                initFSKModems();
                char mHzTxt[16], sHzTxt[16];
                FmtFixed(mHzTxt, sizeof(mHzTxt), g_Modem.cfg.freqMark, 1);
                FmtFixed(sHzTxt, sizeof(sHzTxt), g_Modem.cfg.freqSpace, 1);
                printf("[UI] Header Right Tapped -> FSK Tape Scaling: %s (Baud: %d, M: %s Hz, S: %s Hz)\r\n", 
                       g_FSKProportionalMode ? "ACTIVE (Proportional 1200Hz base)" : "INACTIVE (Bell Standards)",
                       (int)g_BaudRate, mHzTxt, sHzTxt);
                if (g_ShowFSK) {
                    char msg[64];
                    if (g_FSKProportionalMode) {
                        snprintf(msg, sizeof(msg), "\n[BAUD: %d* (TAPE SCALE)]\n", (int)g_BaudRate);
                    } else {
                        snprintf(msg, sizeof(msg), "\n[BAUD: %d (STD BELL)]\n", (int)g_BaudRate);
                    }
                    addFSKDisplayString(msg);
                }
            }
            return;
        }
        
        // 2. Visualizer Zone (Middle)
        if (ts.touchY[0] >= UI_VIZ_TOP && ts.touchY[0] < UI_VIZ_BOTTOM) {
            int zone = ts.touchX[0] / 160;
            if (zone == 0) { // Left third
                if (g_ShowFSK) {
                    vTaskSuspendAll();
                    memset(g_FSKText, 0, sizeof(g_FSKText));
                    g_FSKTextLen = 0;
                    memset(&g_TapeStats, 0, sizeof(g_TapeStats));
                    g_TapeStats.currentSide = 'A';
                    g_CurrentLineIdx = 0;
                    xTaskResumeAll();
                } else if (g_ShowSpectrum) {
                    g_SpectrumMode = (g_SpectrumMode + 1) % SPECTRUM_MODES;
                    printf("[UI] Spectrum chart -> %d%s\r\n", g_SpectrumMode,
                           (g_SpectrumMode == SPECTRUM_MODE_SCOPE) ? " (waveform)" : "");
                }
            } else if (zone == 1 && !g_ShowFSKEncode) { // Middle third: Toggle Peak Hold (DISABLED if FSKe panel is open)
                g_EnablePeakHold = !g_EnablePeakHold;
                if (g_EnablePeakHold) {
                    memset(g_SpectrumPeaks, 0, sizeof(g_SpectrumPeaks));
                    memset(g_VUPeaks, 0, sizeof(g_VUPeaks));
                }
            } else if (zone == 2 || (zone == 1 && g_ShowFSKEncode)) { // Right + Overlap: FSK Encode Panel Interactions
                // Right third freezes the spectrum charts. Waterfall keeps its PCM-F1 toggle
                // and FSK keeps the encode panel on this zone, so this is gated on the view.
                if (zone == 2 && g_ShowSpectrum && !g_ShowWaterfall) {
                    g_SpecHold = !g_SpecHold;
                    printf("[UI] Spectrum HOLD: %d\r\n", (int)g_SpecHold);
                    return;
                }
                if (g_ShowWaterfall) {
                    g_ShowPCMF1 = !g_ShowPCMF1;
                    updateActiveGain();
                    return;
                }
                if (g_ShowFSK) {
                    if (g_ShowFSKEncode) {
                        int statsX = splitX + 10;
                        int tx = ts.touchX[0];
                        int ty = ts.touchY[0];
                        int ry = ty - (UI_VIZ_TOP + 5); // Relative Y from Panel Start
                        
                        // 1. Baud Rate [ < ] BAUD [ > ] (ry ~ 0-30)
                        if (ry >= 0 && ry <= 30) {
                            if (tx >= statsX + 45 && tx <= statsX + 45 + 58) { // Left arrow
                                g_BaudIdx = (g_BaudIdx + 2) % 3;
                            } else if (tx >= statsX + 45 + 126 && tx <= statsX + 45 + 126 + 58) { // Right arrow
                                g_BaudIdx = (g_BaudIdx + 1) % 3;
                            }
                            g_BaudRate = g_BaudRates[g_BaudIdx];
                            initFSKModems(); // Sync both RX and TX
                        }
                        // 2. Side Selection [SIDE A] [SIDE B] (ry ~ 40-70)
                        else if (ry >= 40 && ry <= 70) {
                            if (tx >= statsX + 45 && tx <= statsX + 45 + 58) g_EncodeSide = 'A';
                            else if (tx >= statsX + 45 + 63 && tx <= statsX + 45 + 63 + 58) g_EncodeSide = 'B';
                        }
                        // 3. Durations (ry ~ 80-150)
                        else if (ry >= 80 && ry <= 150) {
                            int dx = tx - statsX;
                            if (dx >= 0 && dx < 224) {
                                if (g_IsEncoding) {
                                    if (ry >= 115) { // STOP button area (y += 40 from 80 = 120)
                                        g_IsEncoding = false;
                                        addFSKDisplayString("\n### ENCODING STOPPED\n");
                                    }
                                } else {
                                    if (dx < 54) g_EncodeDuration = 45;
                                    else if (dx < 112) g_EncodeDuration = 90;
                                    else if (dx < 170) g_EncodeDuration = 120;
                                    else g_EncodeDuration = 240;
                                    
                                    g_IsEncoding = true;
                                    g_SimulationMode = false; // Disable sim for live view
                                    g_EncodeSeconds = 0;
                                    g_LastEncodeTick = HAL_GetTick();
                                    
                                    // Force Audio Output State
                                    BSP_AUDIO_OUT_SetVolume(100);
                                    BSP_AUDIO_OUT_SetMute(AUDIO_MUTE_OFF);
                                    
                                    // Trigger immediate buffering of Sec 0
                                    extern void FSK_Reset_Buffering_State(void);
                                    FSK_Reset_Buffering_State();
                                    
                                    // Reset RX modem state to prevent stale carrier logs
                                    FSK_Modem_Init(&g_Modem, g_Modem.cfg); 
                                    
                                    char msg[64];
                                    snprintf(msg, sizeof(msg), "\n### STARTING %d MIN DCT (SIDE %c)\n", g_EncodeDuration, g_EncodeSide);
                                    addFSKDisplayString(msg);
                                }
                            }
                        }
                    } else {
                        cycleBaudRate();
                    }
                }
            }
            return;
        }

        // 2. Check Buttons
        for(int i = 0; i < buttonCount; i++) {
            Button* b = &buttons[i];
            if(ts.touchX[0] >= b->x && ts.touchX[0] <= b->x + b->w && ts.touchY[0] >= b->y && ts.touchY[0] <= b->y + b->h) {
                if(b->onClick) b->onClick(); 
                break;
            }
        }
    }
}

static void toggleWaterfall() { g_ShowWaterfall = !g_ShowWaterfall; g_SpecHold = false; if(g_ShowWaterfall) { g_ShowSpectrum = false; g_ShowPCMF1 = false; if(g_ShowFSK) { g_ShowFSK = false; g_ShowFSKEncode = false; } } initButtons(); updateActiveGain(); }
static void toggleSpectrum() { g_ShowSpectrum = !g_ShowSpectrum; g_SpecHold = false; if(g_ShowSpectrum) { g_ShowWaterfall = false; if(g_ShowFSK) { g_ShowFSK = false; g_ShowFSKEncode = false; } } initButtons(); updateActiveGain(); }
static void toggleVU() {
    g_ShowVUMeter = !g_ShowVUMeter;
    updateActiveGain();
}
static void toggleSim() { 
    if (g_ShowFSK) {
        g_ShowFSKEncode = !g_ShowFSKEncode;
    } else {
        g_SimulationMode = !g_SimulationMode; 
        fftIdx = 0; 
    }
    initButtons();
}

static void toggleFSK() {
    g_ShowFSK = !g_ShowFSK;
    if (g_ShowFSK) {
        g_ShowWaterfall = false;
        g_ShowSpectrum = false;
        // Reset text for fresh start
        memset(g_FSKText, 0, sizeof(g_FSKText));
        g_FSKTextLen = 0;
        memset(&g_TapeStats, 0, sizeof(g_TapeStats));
        g_TapeStats.currentSide = 'A';
        g_CurrentLineIdx = 0;
        initFSKModems();
        FSK_FIFO_Reset();
    } else {
        g_ShowFSKEncode = false; // Hide panel when FSK is off
        g_IsEncoding = false;    // Stop any active encoding
    }
    initButtons(); // Refresh button labels (SIM -> FSKe)
}

extern int16_t playback_buffer[AUDIO_BUFFER_SIZE];

static void Visualizer_InitAudio() {
    static bool first_init = true;
    if (!first_init) {
        BSP_AUDIO_IN_Stop(CODEC_PDWN_SW);
        BSP_AUDIO_OUT_Stop(CODEC_PDWN_SW);
    }
    first_init = false;
    
    uint16_t dev = g_InputLineIn ? INPUT_DEVICE_INPUT_LINE_1 : INPUT_DEVICE_DIGITAL_MICROPHONE_2;
    
    printf("[AUDIO] Calling BSP_AUDIO_IN_OUT_Init...\r\n");
    if (BSP_AUDIO_IN_OUT_Init(dev, OUTPUT_DEVICE_HEADPHONE, SAMPLING_FREQ, 16, 2) == AUDIO_OK) {
        printf("[AUDIO] Init OK. Starting streams...\r\n");
        
        memset(playback_buffer, 0, sizeof(playback_buffer));
        BSP_AUDIO_OUT_SetOutputMode(OUTPUT_DEVICE_HEADPHONE);
        BSP_AUDIO_OUT_SetVolume(90);
        BSP_AUDIO_OUT_SetMute(AUDIO_MUTE_OFF);
        // BSP_AUDIO_OUT_Play size is in BYTES.
        BSP_AUDIO_OUT_Play((uint16_t*)playback_buffer, AUDIO_BUFFER_SIZE * 2);
        
        BSP_AUDIO_IN_Record((uint16_t*)audio_buffer, AUDIO_BUFFER_SIZE);
        g_AudioGain = g_InputLineIn ? g_LineInGain : g_MicGain;
    } else {
        printf("[AUDIO] Init FAILED!\r\n");
    }
}

static void toggleInput() {
    g_InputLineIn = !g_InputLineIn;
    Visualizer_InitAudio();
    buttons[6].text = g_InputLineIn ? "IN:LINE" : "IN:MIC";
}

static void cycleVUGain() {
    vu_gain_idx = (vu_gain_idx + 1) % 5;
    updateActiveGain();
    buttons[2].text = vu_gain_texts[vu_gain_idx];
}

float Visualizer_GetMeterGain(void) {
    return vu_gain_vals[vu_gain_idx];
}

static uint32_t Color565ToARGB(uint16_t rgb565) {
    uint32_t r = (rgb565 >> 11) & 0x1F; uint32_t g = (rgb565 >> 5) & 0x3F; uint32_t b = rgb565 & 0x1F;
    return 0xFF000000 | (((r*255)/31) << 16) | (((g*255)/63) << 8) | ((b*255)/31);
}
static void initFSKModems(void) {
    if (g_BaudRate < 300.0f) g_BaudRate = 1200.0f; // Safety
    
    if (g_FSKProportionalMode) {
        // Proportional Tape-Speed Scaling Mode:
        // Assume base tape was recorded at 1200 baud with Mark=1200Hz, Space=2200Hz.
        // Frequencies scale down proportionally with playback speed (e.g. 600 baud -> 600Hz/1100Hz).
        float ratio = g_BaudRate / 1200.0f;
        g_Modem.cfg.freqMark = 1200.0f * ratio;
        g_Modem.cfg.freqSpace = 2200.0f * ratio;
    } else {
        // Standard PC decoders (like minimodem) expect specific Bell standards for different speeds!
        if (g_BaudRate == 300.0f) {
            // Bell 103 (300 baud standard)
            g_Modem.cfg.freqMark = 1270.0f;
            g_Modem.cfg.freqSpace = 1070.0f;
        } else {
            // Bell 202 (1200 baud standard)
            g_Modem.cfg.freqMark = 1200.0f;
            g_Modem.cfg.freqSpace = 2200.0f;
        }
    }
    g_Modem.cfg.baudRate = g_BaudRate;
    g_Modem.cfg.sampleRate = 12000.0f;
    g_Modem.cfg.noiseFloor = 0.2f;
    g_Modem.cfg.invert = false;
    FSK_Modem_Init(&g_Modem, g_Modem.cfg);
    
    FSK_Config txCfg = g_Modem.cfg;
    txCfg.sampleRate = 48000.0f;
    FSK_Modem_Init(&g_TxModem, txCfg);
    
    char mHzTxt[16], sHzTxt[16];
    FmtFixed(mHzTxt, sizeof(mHzTxt), g_Modem.cfg.freqMark, 1);
    FmtFixed(sHzTxt, sizeof(sHzTxt), g_Modem.cfg.freqSpace, 1);
    printf("FSK: Modems Init to %d baud (Mark: %s Hz, Space: %s Hz, TapeScale: %s, RX=12k, TX=48k)\r\n",
           (int)g_BaudRate, mHzTxt, sHzTxt,
           g_FSKProportionalMode ? "ON" : "OFF");
}

static void cycleBaudRate(void) {
    g_BaudIdx = (g_BaudIdx + 1) % 3; // Fixed: 3 entries, not 5
    g_BaudRate = g_BaudRates[g_BaudIdx];
    initFSKModems();
    
    // Clear text area and print new baud
    g_FSKTextLen = 0;
    g_FSKText[0] = '\0';
    
    char msg[32];
    snprintf(msg, sizeof(msg), "[BAUD: %d%s]\n", (int)g_BaudRate, g_FSKProportionalMode ? "*" : "");
    addFSKDisplayString(msg);
}

static void FillRectDMA2D(uint32_t* fb, int x, int y, int w, int h, uint32_t color) {
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > 480) w = 480 - x;
    if (y + h > 272) h = 272 - y;
    if (w <= 0 || h <= 0) return;

    // WAIT for previous operation at the START
    while (hdma2d.Instance->CR & DMA2D_CR_START);

    hdma2d.Instance->OPFCCR = DMA2D_OUTPUT_ARGB8888;
    hdma2d.Instance->OOR = 480 - w;
    hdma2d.Instance->OMAR = (uint32_t)&fb[y * 480 + x];
    hdma2d.Instance->NLR = (w << 16) | h;
    hdma2d.Instance->OCOLR = color;
    
    // Start Register-to-Memory fill
    hdma2d.Instance->CR = DMA2D_R2M | DMA2D_CR_START;
}

static void CopyBlockDMA2D(uint32_t* src, uint32_t* dst, int width, int height) {
    while (hdma2d.Instance->CR & DMA2D_CR_START);
    // This is the one place a DMA master reads data the CPU has just written: the waterfall
    // ring rows filled by the memcpy in drawWaterfall(). The ring lives in SDRAM, so drain
    // outstanding CPU writes before the DMA2D reads them, or the newest line of the
    // waterfall can lag by one frame. Kept unconditionally so the ordering does not depend
    // on whichever MPU attribute region 1 happens to use.
    __DSB();
    hdma2d.Instance->CR = DMA2D_M2M;
    hdma2d.Instance->OPFCCR = DMA2D_OUTPUT_ARGB8888;
    hdma2d.Instance->FGPFCCR = DMA2D_INPUT_ARGB8888;
    hdma2d.Instance->FGMAR = (uint32_t)src;
    hdma2d.Instance->OMAR = (uint32_t)dst;
    hdma2d.Instance->FGOR = 0;
    hdma2d.Instance->OOR = 480 - width;
    hdma2d.Instance->NLR = (width << 16) | height;
    hdma2d.Instance->CR |= DMA2D_CR_START;
}

void Visualizer_GetFSKText(char* outBuf, uint16_t maxLen) {
    if (!outBuf || maxLen == 0) return;
    vTaskSuspendAll();
    // 1. Prioritize g_FSKText scroll buffer (matches exactly what the LCD screen renders)
    if (g_FSKTextLen > 0) {
        if (g_FSKTextLen < maxLen) {
            memcpy(outBuf, g_FSKText, g_FSKTextLen);
            outBuf[g_FSKTextLen] = '\0';
        } else {
            uint16_t offset = g_FSKTextLen - (maxLen - 1);
            memcpy(outBuf, g_FSKText + offset, maxLen - 1);
            outBuf[maxLen - 1] = '\0';
        }
    } else {
        outBuf[0] = '\0';
        uint16_t curLen = 0;
        int startIdx = (g_RxLineCount < MAX_RX_LINES) ? 0 : g_RxLineHead;
        for (int i = 0; i < g_RxLineCount; i++) {
            int idx = (startIdx + i) % MAX_RX_LINES;
            int lineLen = strlen(g_RxLines[idx]);
            if (curLen + lineLen + 2 < maxLen) {
                memcpy(outBuf + curLen, g_RxLines[idx], lineLen);
                curLen += lineLen;
                outBuf[curLen++] = '\n';
                outBuf[curLen] = '\0';
            }
        }
        if (g_CurrentLineIdx > 0 && curLen + g_CurrentLineIdx + 1 < maxLen) {
            memcpy(outBuf + curLen, g_CurrentLineBuf, g_CurrentLineIdx);
            curLen += g_CurrentLineIdx;
            outBuf[curLen] = '\0';
        }
    }
    xTaskResumeAll();
}

void Visualizer_GetStatsText(char* outBuf, uint16_t maxLen) {
    if (!outBuf || maxLen == 0) return;
    vTaskSuspendAll();
    snprintf(outBuf, maxLen, "Baud: %d | Side: %c | Total: %d | Errors: %d", 
             (int)g_BaudRate, g_TapeStats.currentSide, g_TapeStats.logLineCount, g_TapeStats.dataErrors);
    xTaskResumeAll();
}

void Visualizer_GetLastLine(char* outBuf, uint16_t maxLen) {
    if (!outBuf || maxLen == 0) return;
    vTaskSuspendAll();
    if (g_ReadyLineBuf[0] != '\0') {
        strncpy(outBuf, g_ReadyLineBuf, maxLen - 1);
        outBuf[maxLen - 1] = '\0';
    } else if (g_CurrentLineIdx > 0 && g_CurrentLineBuf[0] != '\0') {
        strncpy(outBuf, g_CurrentLineBuf, maxLen - 1);
        outBuf[maxLen - 1] = '\0';
    } else {
        outBuf[0] = '\0';
    }
    xTaskResumeAll();
}

double Visualizer_GetMeasuredBaud(void) {
    return (double)g_Modem.lastMeasuredBaud;
}

double Visualizer_GetSpeedError(void) {
    if (g_Modem.lastMeasuredBaud > 0 && g_BaudRate > 0) {
        return (double)((g_Modem.lastMeasuredBaud - g_BaudRate) * 100.0f / g_BaudRate);
    }
    return 0.0;
}

bool Visualizer_IsDCTMode(void) {
    return g_TapeStats.isDctMode;
}

void Visualizer_SetDCTMode(bool enabled) {
    g_TapeStats.isDctMode = enabled;
}

void Visualizer_ResetFSK(void) {
    vTaskSuspendAll();
    memset(g_FSKText, 0, sizeof(g_FSKText));
    g_FSKTextLen = 0;
    g_RxLineCount = 0;
    g_RxLineHead = 0;
    for (int i = 0; i < MAX_RX_LINES; i++) g_RxLines[i][0] = '\0';
    memset(&g_TapeStats, 0, sizeof(g_TapeStats));
    g_TapeStats.currentSide = 'A';
    g_CurrentLineIdx = 0;
    g_ReadyLineBuf[0] = '\0';
    g_LineReady = false;
    xTaskResumeAll();
}

bool Visualizer_IsProportionalMode(void) {
    return g_FSKProportionalMode;
}

void Visualizer_SetProportionalMode(bool enabled) {
    if (g_FSKProportionalMode != enabled) {
        g_FSKProportionalMode = enabled;
        initFSKModems();
    }
}

void Visualizer_TransmitFSKText(const char* text) {
    if (!text) return;
    addFSKDisplayString(text);
}

void Visualizer_GetStatsSnapshot(TapeStatsSnapshot* outSnapshot) {
    if (!outSnapshot) return;
    vTaskSuspendAll();
    outSnapshot->logLineCount = g_TapeStats.logLineCount;
    outSnapshot->dataErrors = g_TapeStats.dataErrors;
    outSnapshot->dataLengthErrors = g_TapeStats.dataLengthErrors;
    outSnapshot->invalidCharacterErrors = g_TapeStats.invalidCharacterErrors;
    outSnapshot->totalStops = g_TapeStats.totalStops;
    outSnapshot->sideAErrors = g_TapeStats.sideAErrors;
    outSnapshot->sideALineCount = g_TapeStats.sideALineCount;
    outSnapshot->sideBErrors = g_TapeStats.sideBErrors;
    outSnapshot->sideBLineCount = g_TapeStats.sideBLineCount;
    outSnapshot->currentSide = g_TapeStats.currentSide;
    outSnapshot->isDctMode = g_TapeStats.isDctMode;
    outSnapshot->lastTotalTime = g_TapeStats.lastTotalTime;
    
    outSnapshot->carrier = g_Modem.carrier;
    outSnapshot->lastSNR = g_Modem.lastSNR;
    outSnapshot->lastMeasuredBaud = g_Modem.lastMeasuredBaud;
    if (g_Modem.lastMeasuredBaud > 0.0f && g_BaudRate > 0.0f) {
        outSnapshot->speedError = (g_Modem.lastMeasuredBaud - g_BaudRate) * 100.0f / g_BaudRate;
    } else {
        outSnapshot->speedError = 0.0f;
    }
    
    outSnapshot->hasMetadata = g_HasMetadata;
    if (g_HasMetadata) {
        const char* p = g_CurrentTrack.sourcePath;
        const char* f1 = strrchr(p, '/');
        const char* f2 = strrchr(p, '\\');
        if (f1) p = f1 + 1;
        else if (f2) p = f2 + 1;
        strncpy(outSnapshot->metaFile, p, sizeof(outSnapshot->metaFile) - 1);
        outSnapshot->metaFile[sizeof(outSnapshot->metaFile) - 1] = '\0';
        strncpy(outSnapshot->metaHash, g_CurrentTrack.hash, sizeof(outSnapshot->metaHash) - 1);
        outSnapshot->metaHash[sizeof(outSnapshot->metaHash) - 1] = '\0';
        outSnapshot->metaDuration = g_CurrentTrack.duration;
        outSnapshot->metaBitrate = g_CurrentTrack.bitrate;
    } else {
        outSnapshot->metaFile[0] = '\0';
        outSnapshot->metaHash[0] = '\0';
        outSnapshot->metaDuration = 0;
        outSnapshot->metaBitrate = 0;
    }
    
    if (g_ReadyLineBuf[0] != '\0') {
        strncpy(outSnapshot->lastLine, g_ReadyLineBuf, sizeof(outSnapshot->lastLine) - 1);
        outSnapshot->lastLine[sizeof(outSnapshot->lastLine) - 1] = '\0';
    } else if (g_CurrentLineIdx > 0 && g_CurrentLineBuf[0] != '\0') {
        strncpy(outSnapshot->lastLine, g_CurrentLineBuf, sizeof(outSnapshot->lastLine) - 1);
        outSnapshot->lastLine[sizeof(outSnapshot->lastLine) - 1] = '\0';
    } else {
        outSnapshot->lastLine[0] = '\0';
    }
    xTaskResumeAll();
}

void Visualizer_SetBaudRate(float baud) {
    if (baud == 300.0f || baud == 600.0f || baud == 1200.0f) {
        g_BaudRate = baud;
        if (baud == 300.0f) g_BaudIdx = 0;
        else if (baud == 600.0f) g_BaudIdx = 1;
        else g_BaudIdx = 2;
        initFSKModems();
    }
}


