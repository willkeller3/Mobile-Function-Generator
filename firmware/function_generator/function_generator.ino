#include <math.h>
#include "pinDefinitions.h"
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

/* ----------------------------------------------------------
SECTION 1: PINS AND CONSTANTS DEFINITIONS
---------------------------------------------------------- */
// Button Pin Definitions
#define BTN_SELECT  0 // Select Button for Selecting Waveform
#define BTN_BACK    1 // Back Button for Toggling Display Mode

// OLED (Adafruit 160x80 TFT) header. SDCS is tied high on the board.
#define TFT_SCK   6
#define TFT_MOSI  5
#define TFT_MISO  12 // Not wired to the display; MbedSPI just needs a pin assigned
#define TFT_CS    4
#define TFT_RST   3
#define TFT_DC    2

// DAC+Pot+LED Pin Definitions
#define DAC_CS      A1 // Chip Select for DAC
#define DAC_SCK     13 // Serial Clock for DAC
#define DAC_SDI     A0 // Serial Data In for DAC
#define POT_FREQ    A7 // Frequency Potentiometer
#define POT_AMP     A6 // Amplitude Potentiometer
#define POT_OFFSET  A5 // Offset Potentiometer
const uint8_t LED_PINS[4] = {7, 8, 9, 10}; // LED Pins for under OLED LEDs to display current waveform.

// Waveform Names 
enum Wave { WAVE_DEFAULT, WAVE_TRIANGLE, WAVE_SQUARE, WAVE_SINE };
const char *WAVE_CMDS[4]  = {"SAW", "TRIANGLE", "SQUARE", "SINE"};

// Screen Modes
enum Screen { SCREEN_SELECT, SCREEN_DISPLAY }; // SELECT to change waveform, DISPLAY to view waveform and characteristics

const uint32_t UPDATE_RATE = 100'000; // How often the I2S peripheral sends a new sample to the DAC
const int      BUF_FRAMES  = 128; // Samples per I2S buffer, 1.28 ms of output at 100 kHz
const int      TABLE_BITS  = 10; // Bits of Table
const int      TABLE_SIZE  = 1 << TABLE_BITS; // Simple modular table size: 2^{TABLE_BITS}
const uint16_t DAC_MID     = 2'048; // Middle DAC Code, outputs 0 V

// Minimum or Maximum Amplitude, DC Offset, and Frequency
const float FREQ_MIN   = 1.0; // Minimum Frequency
const float FREQ_MAX   = 10'000.0; // Maximum Frequency
const float VPP_MAX    = 5.0; // Maximum Voltage (V)
const float OFFSET_MAX = 2.5; // Maxium ±2.5 V DC Offset

// Constants to Smooth Potentiometers and Debounce Buttons
const unsigned long DEBOUNCE_MS = 25;
const unsigned long POT_MS      = 5;
const unsigned long PRINT_MS    = 200;
const float POT_SMOOTH = 0.2;
const float POT_HYST   = 4;
const float SLOT_HYST  = 80;
const float OFFSET_DEADZONE = 0.02;

// Calibration from hardware-in-the-loop testing, fluctuate with tempurature and runtime
// DC: DMM readings at -2 to +2 V fit measured = CAL_GAIN * set + CAL_OFFSET_V
const float CAL_GAIN     = 0.99935;
const float CAL_OFFSET_V = -0.00197;
// Sine roll-off: the measured response fits the output filter (2nd order, f0 and Q below)
// times the DAC's sample-and-hold, within 0.1% from 100 Hz to 10 kHz
const float FILTER_F0 = 20600.0;
const float FILTER_Q  = 0.745;

// OLED layout and colors
const int SCREEN_W = 160;
const int SCREEN_H = 80;
const int8_t COL_START = 26; // Panel offsets tuned on prototype
const int8_t ROW_START = 1;
const unsigned long FRAME_MS = 50; // ~20 frames per second

char arbName[9] = "DEFAULT"; // Name of the waveform in the Default slot, set by ARB NAME
const char *DISPLAY_NAMES[4] = {arbName, "TRIANGLE", "SQUARE", "SINE"};
const int QUAD_OF_WAVE[4] = {3, 2, 1, 0}; // Quadrant above each LED: sine top left, square top right, triangle bottom left, default bottom right

const uint16_t GRID_COLOR   = 0x39E7;
const uint16_t DIM_COLOR    = 0x7BEF;
const uint16_t TRACE_COLOR  = ST77XX_GREEN;
const uint16_t SELECT_COLOR = ST77XX_RED;
const uint16_t TITLE_COLOR  = ST77XX_YELLOW;

const int PLOT_X = 4, PLOT_W = 152, PLOT_TOP = 10, PLOT_H = 48;
const int PLOT_BOT = PLOT_TOP + PLOT_H - 1;
const int PLOT_DIVS = 4;
const int PREVIEW_CYCLES = 2;
const int QW = 80, QH = 40;


/* ----------------------------------------------------------
SECTION 2: GLOBAL STATE
---------------------------------------------------------- */
// Store Tables as 16-bit integers
int16_t tables[4][TABLE_SIZE];

// Arbitrary waveform: uploads go into whichever Default buffer isn't playing, then swap in
int16_t arbBuf[TABLE_SIZE];
const int16_t *tablePtr[4] = {tables[0], tables[1], tables[2], tables[3]};
int16_t *arbStaging = arbBuf;
int arbCount = -1; // Samples received so far, -1 when no upload is in progress
unsigned long arbLastMs = 0; // Time of the last ARB line, pauses the screen during an upload

// Written by the loop(), read by the interrupt, defined as global variables here
volatile uint32_t tuningWord = 0;
volatile int32_t  gain       = 0;
volatile int32_t  offsetCode = 0;
volatile bool     outputOn   = false; // Activated once waveform selected
const int16_t *volatile activeTable = tables[0];

// Used only by the I2S buffer refill
uint32_t phase = 0;
uint32_t i2sBuf[2][BUF_FRAMES]; // Two buffers: I2S plays one while the other is refilled
uint8_t  nextBuf = 0; // Buffer that will play next

// Defining Buttons
struct Button {
  uint8_t pin;
  bool last;
  bool stable;
  unsigned long changedAt;
};
Button btnSelect = {BTN_SELECT, false, false, 0};
Button btnBack   = {BTN_BACK,   false, false, 0};


// Defining highlighted waveforms and active waveform
Screen screen   = SCREEN_SELECT;
int highlighted = WAVE_DEFAULT;
int activeWave  = WAVE_DEFAULT;

// Current Frequency, Amplitude, DC Offset
float potFreq, potAmp, potOffset;
float appliedFreq = -1'000, appliedAmp = -1'000, appliedOffset = -1'000;
float freqHz = 0, ampVpp = 0, offsetV = 0;
bool statusChanged = true;

bool remote = false;
char rxBuf[200];
uint8_t rxLen = 0;

/* ----------------------------------------------------------
SECTION 3: WAVEFORM TABLES
---------------------------------------------------------- */
void buildTables() {
  for (int i = 0; i < TABLE_SIZE; i++) {
    float p = (float)i / TABLE_SIZE;
    float saw  = 2.0f * p - 1.0f;
    float tri  = (p < 0.5f) ? 4.0f * p - 1.0f : 3.0f - 4.0f * p;
    float sq   = (p < 0.5f) ? 1.0f : -1.0f;
    float sine = sinf(2.0f * PI * p);
    tables[WAVE_DEFAULT][i]  = (int16_t)(32'767 * saw);
    tables[WAVE_TRIANGLE][i] = (int16_t)(32'767 * tri);
    tables[WAVE_SQUARE][i]   = (int16_t)(32'767 * sq);
    tables[WAVE_SINE][i]     = (int16_t)(32'767 * sine);
  }
}


/* ----------------------------------------------------------
SECTION 4: STREAMING SAMPLES TO THE DAC OVER I2S
---------------------------------------------------------- */
// Previously a timer interrupt wrote each sample to the DAC over SPI. The Mbed core briefly
// disables all interrupts inside functions like Serial.available() and millis(), which delayed
// updates by up to 20 us and dropped about 1.4% of them, lowering the output frequency.
// The I2S peripheral streams samples from RAM on its own clock, derived from the crystal,
// so every DAC update lands exactly 10 us apart no matter what the processor is doing.
// I2S pins map onto the existing DAC wiring: SCK -> DAC SCK, SDOUT -> DAC SDI, LRCK -> DAC CS.

uint32_t nrfPin(int arduinoPin) {
  return (uint32_t)digitalPinToPinName(arduinoPin);
}

// One I2S frame is two 16-bit halves (left and right). LRCK acts as the DAC's chip select,
// so the same DAC word goes in both halves and whichever half has CS low carries it.
uint32_t dacFrame(uint16_t code) {
  uint32_t word = 0x3000 | code; // MCP4921: write, unbuffered VREF, 1x gain, output on
  return (word << 16) | word;
}

// Same DDS math as the old interrupt, now run for a whole buffer at a time
void fillBuffer(uint32_t *buf) {
  for (int i = 0; i < BUF_FRAMES; i++) {
    phase += tuningWord;
    uint16_t code = DAC_MID;
    if (outputOn) {
      int32_t s = activeTable[phase >> (32 - TABLE_BITS)];
      code = constrain(DAC_MID + offsetCode + ((gain * s) >> 15), 0, 4095);
    }
    buf[i] = dacFrame(code);
  }
}

/* ----------------------------------------------------------
SECTION 5: I2S SETUP AND BUFFER REFILL INTERRUPT
---------------------------------------------------------- */
// Replaces the TIMER4 interrupt. The processor now only refills a buffer every 1.28 ms,
// so a delay of up to about a millisecond no longer affects the output.

// TXPTRUPD fires when I2S starts playing a buffer. Refill the other one and queue it next.
void i2sHandler() {
  if (!NRF_I2S->EVENTS_TXPTRUPD) return;
  NRF_I2S->EVENTS_TXPTRUPD = 0;
  (void)NRF_I2S->EVENTS_TXPTRUPD;

  nextBuf ^= 1;
  fillBuffer(i2sBuf[nextBuf]);
  NRF_I2S->TXD.PTR = (uint32_t)i2sBuf[nextBuf];
}

void i2sInit() {
  pinMode(DAC_CS, OUTPUT);
  digitalWrite(DAC_CS, HIGH);
  pinMode(DAC_SCK, OUTPUT);
  digitalWrite(DAC_SCK, LOW);
  pinMode(DAC_SDI, OUTPUT);

  NRF_I2S->CONFIG.MODE     = I2S_CONFIG_MODE_MODE_Master;
  NRF_I2S->CONFIG.TXEN     = I2S_CONFIG_TXEN_TXEN_Enabled;
  NRF_I2S->CONFIG.RXEN     = I2S_CONFIG_RXEN_RXEN_Disabled;
  NRF_I2S->CONFIG.MCKEN    = I2S_CONFIG_MCKEN_MCKEN_Enabled;
  NRF_I2S->CONFIG.MCKFREQ  = I2S_CONFIG_MCKFREQ_MCKFREQ_32MDIV10; // 32 MHz / 10 = 3.2 MHz bit clock
  NRF_I2S->CONFIG.RATIO    = I2S_CONFIG_RATIO_RATIO_32X; // 32 bit clocks per frame: 3.2 MHz / 32 = 100 kHz
  NRF_I2S->CONFIG.SWIDTH   = I2S_CONFIG_SWIDTH_SWIDTH_16Bit; // MCP4921 takes 16-bit words
  NRF_I2S->CONFIG.ALIGN    = I2S_CONFIG_ALIGN_ALIGN_Left;
  NRF_I2S->CONFIG.FORMAT   = I2S_CONFIG_FORMAT_FORMAT_Aligned; // Data starts on the LRCK edge, like SPI after CS falls
  NRF_I2S->CONFIG.CHANNELS = I2S_CONFIG_CHANNELS_CHANNELS_Stereo;

  NRF_I2S->PSEL.MCK   = 0xFFFFFFFF; // Master clock not needed on a pin
  NRF_I2S->PSEL.SCK   = nrfPin(DAC_SCK);
  NRF_I2S->PSEL.LRCK  = nrfPin(DAC_CS);
  NRF_I2S->PSEL.SDOUT = nrfPin(DAC_SDI);
  NRF_I2S->PSEL.SDIN  = 0xFFFFFFFF;

  fillBuffer(i2sBuf[0]);
  NRF_I2S->TXD.PTR      = (uint32_t)i2sBuf[0];
  NRF_I2S->RXTXD.MAXCNT = BUF_FRAMES;

  NRF_I2S->EVENTS_TXPTRUPD = 0;
  NRF_I2S->INTENSET = I2S_INTENSET_TXPTRUPD_Msk;
  NVIC_SetVector(I2S_IRQn, (uint32_t)&i2sHandler);
  NVIC_SetPriority(I2S_IRQn, 1);
  NVIC_EnableIRQ(I2S_IRQn);

  NRF_I2S->ENABLE      = I2S_ENABLE_ENABLE_Enabled;
  NRF_I2S->TASKS_START = 1;
}

/* ----------------------------------------------------------
SECTION 6: SETTING UP CRYSTAL CLOCK
---------------------------------------------------------- */
void startCrystal() {
  NRF_CLOCK->EVENTS_HFCLKSTARTED = 0;
  NRF_CLOCK->TASKS_HFCLKSTART    = 1;
  while (!NRF_CLOCK->EVENTS_HFCLKSTARTED) {}
}

/* ----------------------------------------------------------
SECTION 7: MAIN LOOP HELPER FUNCTIONS
---------------------------------------------------------- */
bool pressed(Button &b) {
  bool down = (digitalRead(b.pin) == LOW);
  if (down != b.last) {
    b.last = down;
    b.changedAt = millis();
  }
  if (down != b.stable && millis() - b.changedAt >= DEBOUNCE_MS) {
    b.stable = down;
    return down;
  }
  return false;
}

bool onlyPressed(Button &b, Button &other) {
  bool p = pressed(b);
  return p && !other.stable;
}

void readPots() {
  static unsigned long last = 0;
  if (millis() - last < POT_MS) return;
  last = millis();
  potFreq   += POT_SMOOTH * (analogRead(POT_FREQ)   - potFreq);
  potAmp    += POT_SMOOTH * (analogRead(POT_AMP)    - potAmp);
  potOffset += POT_SMOOTH * (analogRead(POT_OFFSET) - potOffset);
}

bool potsMoved() {
  return fabsf(potFreq   - appliedFreq)   > POT_HYST ||
         fabsf(potAmp    - appliedAmp)    > POT_HYST ||
         fabsf(potOffset - appliedOffset) > POT_HYST;
}

int potToSlot(float raw, int current) {
  const float zone = 4096.0f / 4;
  if (raw > current * zone - SLOT_HYST && raw < (current + 1) * zone + SLOT_HYST) return current;
  return constrain((int)(raw / zone), 0, 3);
}

/* ----------------------------------------------------------
SECTION 8: CONVERTING SETTINGS TO DDS VALUES
---------------------------------------------------------- */
// Inverse of the measured filter + sample-and-hold gain, so a sine keeps its set amplitude up to 10 kHz
float sineCorrection(float f) {
  float x  = f / FILTER_F0;
  float re = 1.0f - x * x;
  float im = x / FILTER_Q;
  float filterGain = 1.0f / sqrtf(re * re + im * im);
  float a = PI * f / UPDATE_RATE;
  float holdGain = sinf(a) / a;
  return 1.0f / (filterGain * holdGain);
}

void loadSettings() {
  // Only sines are corrected for roll-off; saw, triangle and square keep the filter's shape as designed
  float corr = (activeWave == WAVE_SINE) ? sineCorrection(freqHz) : 1.0f;

  tuningWord = (uint32_t)(freqHz * 4294967296.0 / UPDATE_RATE);
  gain       = (int32_t)(ampVpp * corr / CAL_GAIN / VPP_MAX * 2047.5f);
  offsetCode = (int32_t)((offsetV - CAL_OFFSET_V) / CAL_GAIN / OFFSET_MAX * 2048.0f);
  statusChanged = true;
}

void applySettings() {
  appliedFreq   = potFreq;
  appliedAmp    = potAmp;
  appliedOffset = potOffset;

  freqHz  = FREQ_MIN * powf(FREQ_MAX / FREQ_MIN, potFreq / 4095.0f);
  ampVpp  = VPP_MAX * potAmp / 4095.0f;
  float x = 2.0f * potOffset / 4095.0f - 1.0f;
  if (fabsf(x) < OFFSET_DEADZONE) x = 0;
  else x = (x - copysignf(OFFSET_DEADZONE, x)) / (1.0f - OFFSET_DEADZONE);
  offsetV = OFFSET_MAX * x;
  loadSettings();
}

/* ----------------------------------------------------------
SECTION 9: SCREEN UPDATE LOGIC
---------------------------------------------------------- */

void updateSelect() {
  bool sel  = onlyPressed(btnSelect, btnBack);
  bool back = onlyPressed(btnBack, btnSelect);

  int slot = potToSlot(potFreq, highlighted);
  if (slot != highlighted) {
    highlighted = slot;
    statusChanged = true;
  }

  if (sel) {
    activeWave  = highlighted;
    activeTable = tablePtr[activeWave];
    applySettings();
    outputOn = true;
    screen = SCREEN_DISPLAY;
    statusChanged = true;
  } else if (back && outputOn) {
    screen = SCREEN_DISPLAY;
    statusChanged = true;
  }
}

void updateDisplay() {
  onlyPressed(btnSelect, btnBack);
  bool back = onlyPressed(btnBack, btnSelect);

  if (potsMoved()) applySettings();

  if (back) {
    screen = SCREEN_SELECT;
    statusChanged = true;
  }
}

/* ----------------------------------------------------------
SECTION 10: LEDs UPDATE LOGIC
---------------------------------------------------------- */
void updateLeds() {
  bool blinkOn = (millis() / 125) % 2;
  for (int i = 0; i < 4; i++) {
    bool on = (screen == SCREEN_SELECT) ? (i == highlighted && blinkOn)
                                        : (outputOn && i == activeWave);
    digitalWrite(LED_PINS[i], on ? HIGH : LOW);
  }
}


/* ----------------------------------------------------------
SECTION 11: SIMPLE SERIAL FOR REPORTING OUTPUT WAVEFORM AND DISPLAY MODE
---------------------------------------------------------- */
void printStatus() {
  static unsigned long last = 0;
  if (!statusChanged || !Serial || millis() - last < PRINT_MS) return;
  last = millis();
  statusChanged = false;

  if (screen == SCREEN_SELECT) {
    Serial.print("SELECT   highlighted: ");
    Serial.println(DISPLAY_NAMES[highlighted]);
    return;
  }
  
  // Return over Seial Display Mode, Current Waveform, Frequency, Amplitude, DC Offset
  Serial.print("DISPLAY  ");
  Serial.print(outputOn ? DISPLAY_NAMES[activeWave] : "OFF");
  Serial.print("  ");
  Serial.print(freqHz, 2);
  Serial.print(" Hz  ");
  Serial.print(ampVpp, 2);
  Serial.print(" Vpp  ");
  Serial.print(offsetV, 2);
  Serial.println(" V offset");
}


/* ----------------------------------------------------------
SECTION 12: SERIAL COMMANDS FOR AUTOMATED TESTING
---------------------------------------------------------- */
int waveFromName(const char *name) {
  if (!name) return -1;
  if (strcmp(name, "ARB") == 0) return WAVE_DEFAULT;
  for (int i = 0; i < 4; i++) {
    if (strcmp(name, WAVE_CMDS[i]) == 0) return i;
  }
  return -1;
}

// ARB BEGIN / ARB D <start> <16 values> / ARB END <checksum> / ARB NAME <text>
void runArbCommand() {
  char *sub = strtok(NULL, " ");
  if (!sub) {
    Serial.println("ERR");
    return;
  }

  if (strcmp(sub, "BEGIN") == 0) {
    arbStaging = (tablePtr[WAVE_DEFAULT] == arbBuf) ? tables[WAVE_DEFAULT] : arbBuf;
    arbCount = 0;
    arbLastMs = millis();
    Serial.println("OK ARB BEGIN");
  } else if (strcmp(sub, "D") == 0) {
    char *start = strtok(NULL, " ");
    int idx = start ? atoi(start) : -1;
    if (arbCount < 0 || idx < 0 || idx > arbCount) {
      Serial.println("ERR ARB ORDER");
      return;
    }
    uint16_t lineSum = 0;
    for (char *v = strtok(NULL, " "); v && idx < TABLE_SIZE; v = strtok(NULL, " ")) {
      int16_t val = constrain(atol(v), -32767, 32767);
      arbStaging[idx++] = val;
      lineSum += (uint16_t)val;
    }
    arbCount = max(arbCount, idx);
    arbLastMs = millis();
    Serial.print("OK ");
    Serial.print(idx);
    Serial.print(" ");
    Serial.println(lineSum);
  } else if (strcmp(sub, "END") == 0) {
    char *sum = strtok(NULL, " ");
    uint16_t check = 0;
    for (int i = 0; i < TABLE_SIZE; i++) check += (uint16_t)arbStaging[i];
    if (arbCount != TABLE_SIZE || !sum || (uint16_t)atol(sum) != check) {
      arbCount = -1;
      Serial.println("ERR ARB CHECK");
      return;
    }
    tablePtr[WAVE_DEFAULT] = arbStaging; // One pointer write, so the swap is glitch-free
    if (activeWave == WAVE_DEFAULT) activeTable = arbStaging;
    arbCount = -1;
    statusChanged = true;
    Serial.println("OK ARB LOADED");
  } else if (strcmp(sub, "NAME") == 0) {
    char *name = strtok(NULL, " ");
    if (!name) {
      Serial.println("ERR");
      return;
    }
    strncpy(arbName, name, sizeof(arbName) - 1);
    arbName[sizeof(arbName) - 1] = 0;
    statusChanged = true;
    Serial.print("OK ARB NAME ");
    Serial.println(arbName);
  } else {
    Serial.println("ERR");
  }
}

void runCommand(char *line) {
  char *cmd = strtok(line, " ");
  if (!cmd) return;

  if (strcmp(cmd, "SET") == 0) {
    int wave = waveFromName(strtok(NULL, " "));
    char *f = strtok(NULL, " ");
    char *v = strtok(NULL, " ");
    char *o = strtok(NULL, " ");
    if (wave < 0 || !f || !v || !o) {
      Serial.println("ERR");
      return;
    }
    remote  = true;
    screen  = SCREEN_DISPLAY;
    freqHz  = constrain(atof(f), FREQ_MIN, FREQ_MAX);
    ampVpp  = constrain(atof(v), 0.0f, VPP_MAX);
    offsetV = constrain(atof(o), -OFFSET_MAX, OFFSET_MAX);
    activeWave  = wave;
    activeTable = tablePtr[wave];
    loadSettings();
    outputOn = true;
    Serial.print("OK ");
    Serial.print(WAVE_CMDS[wave]);
    Serial.print(" ");
    Serial.print(freqHz, 3);
    Serial.print(" ");
    Serial.print(ampVpp, 3);
    Serial.print(" ");
    Serial.println(offsetV, 3);
  } else if (strcmp(cmd, "OFF") == 0) {
    outputOn = false;
    Serial.println("OK OFF");
  } else if (strcmp(cmd, "POTS") == 0) {
    remote = false;
    appliedFreq = -1000;
    Serial.println("OK POTS");
  } else if (strcmp(cmd, "ARB") == 0) {
    runArbCommand();
  } else {
    Serial.println("ERR");
  }
}

void readSerial() {
  while (Serial.available()) {
    char c = toupper(Serial.read());
    if (c == '\n' || c == '\r') {
      if (rxLen > 0) {
        rxBuf[rxLen] = 0;
        runCommand(rxBuf);
        rxLen = 0;
      }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
}

/* ----------------------------------------------------------
SECTION 13: OLED DISPLAY DRIVER
---------------------------------------------------------- */
// The display has its own SPI port on D2-D6, so it never shares pins with the I2S stream to the DAC.
// Frames are drawn in RAM and sent in one transfer from the main loop; the DAC timing is
// handled by I2S in hardware, so a slow screen update can't disturb the output.
// With the display unplugged the bytes simply go nowhere and everything else runs the same.

class TunedST7735 : public Adafruit_ST7735 {
public:
  TunedST7735(SPIClass *spi, int8_t cs, int8_t dc, int8_t rst) : Adafruit_ST7735(spi, cs, dc, rst) {}
  void setOffsets(int8_t col, int8_t row) { setColRowStart(col, row); }
};

arduino::MbedSPI tftSPI(TFT_MISO, TFT_MOSI, TFT_SCK);
TunedST7735 tft(&tftSPI, TFT_CS, TFT_DC, TFT_RST);
GFXcanvas16 frame(SCREEN_W, SCREEN_H);

void displayInit() {
  tft.initR(INITR_MINI160x80_PLUGIN);
  tft.setOffsets(COL_START, ROW_START); // Must come before setRotation
  tft.setRotation(1);
  tft.fillScreen(ST77XX_BLACK);
}

void sendFrame() {
  frame.byteSwap(); // TFT expects each pixel high byte first
  tft.startWrite();
  tft.setAddrWindow(0, 0, SCREEN_W, SCREEN_H);
  tftSPI.transfer(frame.getBuffer(), SCREEN_W * SCREEN_H * 2);
  tft.endWrite();
}

/* ----------------------------------------------------------
SECTION 14: OLED SCREENS
---------------------------------------------------------- */
void printAt(const char *text, int x, int y, uint16_t color) {
  frame.setTextSize(1);
  frame.setTextColor(color);
  frame.setCursor(x, y);
  frame.print(text);
}

void printRight(const char *text, int rightX, int y, uint16_t color) {
  printAt(text, rightX - (int)strlen(text) * 6, y, color);
}

void printCentered(const char *text, int cx, int y, uint16_t color) {
  printAt(text, cx - (int)strlen(text) * 3, y, color);
}

// Formats without %f, which the core's printf doesn't support
void fmtFixed(char *out, size_t len, float v, int decimals) {
  long scale = (decimals >= 2) ? 100 : (decimals == 1 ? 10 : 1);
  long n = lroundf(fabsf(v) * scale);
  const char *sign = (v < 0 && n != 0) ? "-" : "";
  if (decimals <= 0) snprintf(out, len, "%s%ld", sign, n);
  else snprintf(out, len, "%s%ld.%0*ld", sign, n / scale, decimals >= 2 ? 2 : 1, n % scale);
}

void fmtAuto(char *out, size_t len, float v) {
  int decimals = (v < 9.995f) ? 2 : (v < 999.95f ? 1 : 0);
  fmtFixed(out, len, v, decimals);
}

// Two cycles of the waveform's table, used as the icon in each quadrant
void drawGlyph(int wave, int x, int y, int w, int h, uint16_t color) {
  int mid = y + (h - 1) / 2;
  int prevY = -1;
  for (int i = 0; i < w; i++) {
    int s = tablePtr[wave][(long)(i * 2 % w) * TABLE_SIZE / w];
    int gy = mid - (long)s * ((h - 1) / 2) / 32767;
    if (prevY >= 0) frame.drawLine(x + i - 1, prevY, x + i, gy, color);
    prevY = gy;
  }
}

void drawQuadrant(int wave, bool selected) {
  int q = QUAD_OF_WAVE[wave];
  int x = (q % 2) * QW;
  int y = (q / 2) * QH;
  uint16_t frameColor = selected ? SELECT_COLOR : GRID_COLOR;
  uint16_t ink        = selected ? SELECT_COLOR : ST77XX_WHITE;

  frame.drawRect(x + 1, y + 1, QW - 2, QH - 2, frameColor);
  if (selected) frame.drawRect(x + 2, y + 2, QW - 4, QH - 4, frameColor);
  drawGlyph(wave, x + 12, y + 7, QW - 24, 16, selected ? SELECT_COLOR : ST77XX_CYAN);
  printCentered(DISPLAY_NAMES[wave], x + QW / 2, y + 28, ink);
}

void drawSelectScreen() {
  for (int w = 0; w < 4; w++) drawQuadrant(w, w == highlighted);
}

// Preview built from the same table, gain and offset the DAC uses, so clipping shows up too
void drawOutputScreen() {
  char a[12], b[12], c[12], buf[40];

  printAt(outputOn ? DISPLAY_NAMES[activeWave] : "OFF", 4, 1, TITLE_COLOR);
  if (freqHz > 0) {
    fmtAuto(a, sizeof(a), 1000.0f * PREVIEW_CYCLES / freqHz / PLOT_DIVS);
    snprintf(buf, sizeof(buf), "%sms/div", a);
    printRight(buf, 156, 1, DIM_COLOR);
  }

  for (int x = 0; x < PLOT_W; x += 3) {
    frame.drawPixel(PLOT_X + x, PLOT_TOP, GRID_COLOR);
    frame.drawPixel(PLOT_X + x, PLOT_TOP + PLOT_H / 2, GRID_COLOR);
    frame.drawPixel(PLOT_X + x, PLOT_BOT, GRID_COLOR);
  }
  for (int d = 0; d <= PLOT_DIVS; d++) {
    int x = PLOT_X + d * (PLOT_W - 1) / PLOT_DIVS;
    for (int y = PLOT_TOP; y <= PLOT_BOT; y += 3) frame.drawPixel(x, y, GRID_COLOR);
  }

  if (outputOn) {
    int prevY = -1;
    for (int i = 0; i < PLOT_W; i++) {
      int idx = (long)i * PREVIEW_CYCLES * TABLE_SIZE / PLOT_W % TABLE_SIZE;
      int32_t code = constrain(DAC_MID + offsetCode + ((gain * tablePtr[activeWave][idx]) >> 15), 0, 4095);
      int y = PLOT_BOT - (long)code * (PLOT_H - 1) / 4095;
      if (prevY >= 0) frame.drawLine(PLOT_X + i - 1, prevY, PLOT_X + i, y, TRACE_COLOR);
      prevY = y;
    }
  }

  fmtAuto(a, sizeof(a), freqHz);
  fmtFixed(b, sizeof(b), ampVpp, 2);
  snprintf(buf, sizeof(buf), "%sHz %sVpp", a, b);
  printAt(buf, 4, 61, ST77XX_CYAN);
  fmtFixed(c, sizeof(c), offsetV, 2);
  snprintf(buf, sizeof(buf), "OFS %sV", c);
  printAt(buf, 4, 71, ST77XX_CYAN);
  printRight("BACK<", 156, 71, DIM_COLOR);
}

void renderFrame() {
  static unsigned long last = 0;
  if (millis() - last < FRAME_MS) return;
  if (arbCount >= 0 && millis() - arbLastMs < 1000) return; // Don't block USB with screen updates mid-upload
  last = millis();
  frame.fillScreen(ST77XX_BLACK);
  if (screen == SCREEN_SELECT) drawSelectScreen();
  else drawOutputScreen();
  sendFrame();
}


/* ----------------------------------------------------------
SECTION 15: SETUP LOGIC
---------------------------------------------------------- */
void setup() {
  startCrystal(); // Start crystal clock first, since the I2S clock is derived from it
  i2sInit(); // Start streaming to the DAC, 0 V until user selects waveform
  displayInit(); // OLED on its own SPI port (D2-D6)

  // Initialize LEDs and Buttons
  pinMode(BTN_SELECT, INPUT_PULLUP); // Select Button
  pinMode(BTN_BACK, INPUT_PULLUP); // Back Button
  for (int i = 0; i < 4; i++) {
    pinMode(LED_PINS[i], OUTPUT); // Selected Waveform LEDs under OLED Display
  }

  buildTables(); // Build Waveform Tables

  // Initialize Potentiometers and ADC
  analogReadResolution(12); // Set ADC to 12-bit mode
  potFreq   = analogRead(POT_FREQ);
  potAmp    = analogRead(POT_AMP);
  potOffset = analogRead(POT_OFFSET);
  highlighted = potToSlot(potFreq, WAVE_DEFAULT);

  Serial.begin(115200); // Begin Serial Communication
}

/* ----------------------------------------------------------
SECTION 16: MAIN LOOP, SIMPLIFIED BY HELPER FUNCTIONS
---------------------------------------------------------- */
void loop() {
  readSerial();

  if (!remote) {
    // 1. Read Potentiometers
    readPots();

    // 2. Determine Current Screen Mode
    if (screen == SCREEN_SELECT) {
      updateSelect(); // Update Waveform Type/Selected Waveform
    }
    else {
      updateDisplay(); // Update displayed waveform on screen
    }

    // 3. Print Status through Serial
    printStatus();
  }

  // 4. Update LEDs under OLED Screen regardless of whether OLED is connected
  updateLeds();

  // 5. Draw and send the next OLED frame (runs whether or not the OLED is attached)
  renderFrame();
}