#ifndef VISUALIZER_APP_H
#define VISUALIZER_APP_H

#include <stdint.h>
#include "main.h"

// --- Audio Configuration ---
#include <stdbool.h>

#define FFT_SIZE 512
#define RX_DECIMATION 4

// Audio Config
#define AUDIO_BUFFER_SIZE  4096
#define SAMPLING_FREQ      48000

// UI Constants
#define LCD_FB_START_ADDRESS ((uint32_t)0xC0000000)
#define LCD_FB_OFFSET        (1024 * 1024) // 1MB offset for back buffer

// Colors
#define UI_COLOR_BG           LCD_COLOR_BLACK
#define UI_COLOR_FRAME        LCD_COLOR_DARKGRAY
#define UI_COLOR_HEADER_BG    LCD_COLOR_BLUE
#define UI_COLOR_HEADER_TEXT  LCD_COLOR_WHITE
#define UI_COLOR_BUTTON_IDLE  LCD_COLOR_GRAY
#define UI_COLOR_BUTTON_ACTIVE LCD_COLOR_GREEN
#define UI_COLOR_BUTTON_TEXT  LCD_COLOR_BLACK

// Button Structure
typedef struct {
    int x;
    int y;
    int w;
    int h;
    const char* text;  // Changed from label to text to match .c usage
    void (*onClick)(void);
    uint32_t color;    // Changed from int/uint16_t to uint32_t for ARGB
    bool* toggleMode;  // Changed to pointer to bool to controls global state
} Button;

// Global State
extern bool g_ShowVUMeter;
extern bool g_ShowWaterfall;
extern bool g_ShowSpectrum;
extern bool g_ShowFSK;
extern bool g_ShowFSKEncode;
extern bool g_SimulationMode; 
extern bool g_InputLineIn;
extern bool g_ShowPCMF1;
extern bool g_EnableAesthetics;
extern bool g_FSKProportionalMode;
extern volatile bool g_IsEncoding;
extern int g_HeaderView; // 0: System Stats, 1: Wi-Fi Status/IP
extern float g_BaudRate;
extern int current_cpu_load;

// Audio context needed for switching inputs
extern int16_t audio_buffer[AUDIO_BUFFER_SIZE];

// API
void Visualizer_Init(void);
void Visualizer_Update(void);
void Visualizer_ProcessAudio(int16_t* inBuf, uint32_t samples);
void FSK_Reset_Buffering_State(void);
void addFSKDisplayString(const char* str);

// FSK FIFO & Web Telemetry APIs
void FSK_FIFO_Push(int16_t sample);
int16_t FSK_FIFO_Pop(void);
void FSK_FIFO_Reset(void);

typedef struct {
    int logLineCount;
    int dataErrors;
    int dataLengthErrors;
    int invalidCharacterErrors;
    int totalStops;
    int sideAErrors;
    int sideALineCount;
    int sideBErrors;
    int sideBLineCount;
    char currentSide;
    bool isDctMode;
    int lastTotalTime;
    
    // Modem diagnostics
    bool carrier;
    float lastSNR;
    float lastMeasuredBaud;
    float speedError;
    
    // Track metadata
    bool hasMetadata;
    char metaFile[64];
    char metaHash[16];
    int metaDuration;
    int metaBitrate;
    char lastLine[64];
} TapeStatsSnapshot;

void Visualizer_GetStatsSnapshot(TapeStatsSnapshot* outSnapshot);
void Visualizer_SetBaudRate(float baud);

// Current meter gain (x0.5..x8 button), independent of which view is showing.
// Also scales the mic monitor level feeding the headphone output.
float Visualizer_GetMeterGain(void);

void Visualizer_GetFSKText(char* outBuf, uint16_t maxLen);
void Visualizer_GetStatsText(char* outBuf, uint16_t maxLen);
void Visualizer_GetLastLine(char* outBuf, uint16_t maxLen);
double Visualizer_GetMeasuredBaud(void);
double Visualizer_GetSpeedError(void);
bool Visualizer_IsDCTMode(void);
void Visualizer_SetDCTMode(bool enabled);
bool Visualizer_IsProportionalMode(void);
void Visualizer_SetProportionalMode(bool enabled);
void Visualizer_ResetFSK(void);
void Visualizer_TransmitFSKText(const char* text);

#endif // VISUALIZER_APP_H
