// ============================================================================
//  Soldering Iron Controller — STM32F103 + MAX6675 + C245   v0.6
//
//  Heater control is TIME-PROPORTIONAL and time-multiplexed with the
//  thermocouple read, in a repeating frame (FRAME_MS):
//
//   |<-- SETTLE -->|<---- CONVERT (heater OFF) ---->|<------ HEAT window ------>|
//   | heater OFF   | MAX6675 converting, heater OFF | read temp -> burst ON      |
//   |   10 ms      |            230 ms              | (current measured here)    |
//
//  The MAX6675 converts continuously and takes 170-220 ms per conversion, so a
//  short 10 ms pause is not enough: the value you read would still come from a
//  conversion that started while the heater was on.  We therefore restart the
//  conversion (dummy read) after the settle time and keep the heater OFF for
//  the whole conversion before taking the real reading.
// ============================================================================
#include <Arduino.h>
#include <math.h>
#include <U8g2lib.h>
#include <PID_v1.h>
#include <RotaryEncoder.h>
#include <FlashStorage_STM32.h>
#include <max6675.h>

// ============================================================================
//  PINS
// ============================================================================
#define MAX6675_MISO PA6
#define MAX6675_SCK PA5
#define MAX6675_CS PA4

#define VIN_PIN PA0
#define I_PIN PA3
#define HANDLE_SENSE_PIN PA8
#define ENABLE_PIN PB5 // "enable" button

#define ENC_SW_PIN PB4
#define ENC_DT_PIN PB3
#define ENC_CLK_PIN PA15

#define LED_R_PIN PB12
#define LED_G_PIN PB13
#define LED_B_PIN PB14
#define CTRL_PIN PB0 // heater MOSFET (plain on/off, no PWM timer used)
#define BUZZ_PIN PB15

// ============================================================================
//  CONSTANTS
// ============================================================================
#define VERSION "v0.6"
#define TIPMAX 8
#define TIPNAMELENGTH 7
#define TIPNAME "C245-i"
#define DEG "\xc2\xb0" // UTF-8 degree sign

#define TEMP_MIN 150
#define TEMP_MAX 450
#define TEMP_DEFAULT 275
#define TEMP_SLEEP 150
#define TEMP_BOOST 50
#define TEMP_STEP 5

#define TIME2SLEEP 5   // minutes
#define TIME2OFF 15    // minutes
#define TIMEOFBOOST 40 // seconds

#define SMOOTHIE 0.6f // EMA factor, one sample per frame (~0.8 s)

// ---- Control frame timing -------------------------------------------------
#define FRAME_MS 800         // one sense+heat cycle
#define TEMP_SETTLE_MS 10    // heater-off settle time before touching the MAX6675
#define MAX6675_CONV_MS 230  // heater stays OFF this long (conversion is 170-220 ms)
#define I_MEAS_DELAY_MS 20   // heater-on settle before measuring current
#define MIN_ON_MS 25         // bursts shorter than this are skipped
#define HEAT_WINDOW_MS (FRAME_MS - TEMP_SETTLE_MS - MAX6675_CONV_MS)
#define DUTY_FRAME_MAX (255.0 * HEAT_WINDOW_MS / FRAME_MS) // max duty (of frame)
#define HEATER_ON_LEVEL HIGH // CTRL_PIN level that turns the heater ON

#define TIP_FAULT_COUNT 2 // consecutive bad reads before "tip missing"

// ---- Debug ----------------------------------------------------------------
// While DEBUG is ON the "tip missing" error and the supply-voltage check are
// disabled.  Runtime setting: Setup -> Debug.
#define DEBUG_DEFAULT true

// ---- Power / current sensing: 0.01 ohm shunt read DIRECTLY by the 12-bit ADC
#define SHUNT_OHMS 0.1f
#define I_AMP_ENABLE false // false = shunt straight to ADC (gain 1). Set true
                           // later when a shunt amplifier is added.
#define I_AMP_GAIN 80.0f   // amplifier gain, only used if I_AMP_ENABLE
#define I_AMP_GAIN_EFF (I_AMP_ENABLE ? I_AMP_GAIN : 1.0f)
#define ADC_VREF 3.3f
#define ADC_MAX 4095.0f
#define VIN_DIV 0.09f     // supply voltage divider ratio
#define V_FALLBACK 24.0f  // used for power maths only in debug if VIN reads ~0
#define I_SAMPLE_US 2000  // current/voltage averaging window
// Heater is switched fully ON during a burst, so this is the full-on current
// (V / R_tip, ~10 A for 24 V on 2.5 ohm).  Set a little above your maximum.
#define CURRENT_LIMIT 12.0f
#define VOLTAGE_MAX 26.0f
#define VOLTAGE_MIN 5.0f
#define TIP_R_NOMINAL 2.5f // ohm, only for the very first power estimate

#define POWER_DEFAULT 65 // W
#define POWER_MIN 10
#define POWER_MAX_ABS 100
#define POWER_STEP 5

#define BEEP_ENABLE true
#define PID_ENABLE true
#define DEFAULT_BUZZ_MS 200

#define LONG_PRESS_TIME 650
#define DEBOUNCE_TIME 30
#define DRAW_INTERVAL 100 // ms between main-screen refreshes

// Logic levels
#define STAND_ACTIVE_LEVEL HIGH  // HANDLE_SENSE level when iron is on stand
#define ENABLE_ACTIVE_LEVEL HIGH // ENABLE_PIN level when pressed

// ============================================================================
//  MODES
//   OFF   = cold standby (heater off, screen shows STBY)  <- boot state
//   SLEEP = warm sleep at SleepTemp
//   RUN   = heating to set temp, HOLD = at temp, BOOST = set temp + boost
//
//   Boot -> OFF.  OFF/SLEEP --(enable / encoder press)--> RUN
//   RUN/HOLD <-> BOOST (encoder press)
//   RUN/HOLD/BOOST --(stand or idle timer)--> SLEEP --(off timer)--> OFF
//   Any fault / tip missing -> OFF
// ============================================================================
#define MODE_OFF 0
#define MODE_SLEEP 1
#define MODE_RUN 2
#define MODE_HOLD 3
#define MODE_BOOST 4

#define FAULT_NONE 0
#define FAULT_OVERCURRENT 1
#define FAULT_VOLTAGE 2

// ============================================================================
//  DATA STRUCTURES  (layout unchanged from v0.6 -> saved settings are kept)
// ============================================================================
struct Settings
{
  uint32_t signature;
  uint16_t DefaultTemp;
  uint16_t SleepTemp;
  uint8_t BoostTemp;
  uint8_t time2sleep;
  uint8_t time2off;
  uint8_t timeOfBoost;
  uint8_t MainScrType;
  bool PIDenable;
  bool beepEnable;
  uint8_t CurrentTip;
  uint8_t NumberOfTips;
  int16_t TempOffset[TIPMAX];
  char TipName[TIPMAX][TIPNAMELENGTH];
  uint8_t MaxPower;
  bool debugMode;
};

// ============================================================================
//  FORWARD DECLARATIONS
// ============================================================================
void rotaryISR();
void setRotary(int rmin, int rmax, int rstep, int rvalue);
int getRotary();
void handleButton();
void processButton();
void handleEnableButton();
void ROTARYCheck();
void SLEEPCheck();
void FaultCheck();
void TipCheck();
void SENSORCheck();
void Thermostat();
void ControlTick();
void controlReset();
void controlEnable(bool en);
void setMode(uint8_t m);
void wakeUp();
void LED_Handler();
void BUZZ(long duration = DEFAULT_BUZZ_MS, int buzzcount = 1);
void loadSettings();
void saveSettings();

void MainScreen();
void SetupScreen();
void GeneralScreen();
void TipScreen();
void TempScreen();
void TimerScreen();
void PowerScreen();
void CalibrationScreen();
void ChangeTipScreen();
void AddTipScreen();
void DeleteTipScreen();
void InfoScreen();
void MessageScreen(const char *Items[], uint8_t numberOfItems);
uint8_t MenuScreen(const char *Items[], uint8_t numberOfItems, uint8_t selected);
uint16_t InputScreen(const char *Items[]);
uint8_t InputNameScreen();

// ============================================================================
//  DISPLAY + ENCODER + SENSOR
// ============================================================================
U8G2_SH1106_128X64_NONAME_F_HW_I2C u8g(U8G2_R0);
RotaryEncoder encoder(ENC_CLK_PIN, ENC_DT_PIN, RotaryEncoder::LatchMode::FOUR3);
MAX6675 thermocouple(MAX6675_SCK, MAX6675_CS, MAX6675_MISO);

// ============================================================================
//  MENU STRINGS
// ============================================================================
const char *SetupItems[] = {"Setup Menu", "Tip Settings", "Temp Settings",
                            "Timers", "General", "Buzzer", "Power",
                            "Information", "Debug", "Return"};
const char *TipItems[] = {"Tip:", "Change Tip", "Calibrate Tip",
                          "Rename Tip", "Delete Tip", "Add new Tip", "Return"};
const char *TempItems[] = {"Temp Settings", "Default Temp", "Sleep Temp",
                           "Boost Temp", "Return"};
const char *TimerItems[] = {"Timer Settings", "Sleep Timer", "Off Timer",
                            "Boost Timer", "Return"};
const char *ControlTypeItems[] = {"Control Type", "Direct", "PID"};
const char *SureItems[] = {"Are you sure?", "No", "Yes"};
const char *BuzzerItems[] = {"Buzzer", "Disable", "Enable"};
const char *DebugItems[] = {"Debug Mode", "Off", "On"};
const char *DefaultTempItems[] = {"Default Temp", "deg C"};
const char *SleepTempItems[] = {"Sleep Temp", "deg C"};
const char *BoostTempItems[] = {"Boost Temp", "deg C"};
const char *MaxPowerItems[] = {"Max Power", "Watts"};
const char *SleepTimerItems[] = {"Sleep Timer", "Minutes"};
const char *OffTimerItems[] = {"Off Timer", "Minutes"};
const char *BoostTimerItems[] = {"Boost Timer", "Seconds"};
const char *DeleteMessage[] = {"Warning", "Cannot delete", "your last tip!"};
const char *OverVOLTmessage[] = {"VOLTAGE FAULT", "DISCONNECT"};
const char *OverCURRmessage[] = {"OVER CURRENT", "AUTO CUTOFF"};
const char *TipMissingMessage[] = {"TIP MISSING!", "Check tip &", "connection."};
const char *MaxTipMessage[] = {"Max tips reached"};

// ============================================================================
//  GLOBAL STATE
// ============================================================================
uint8_t mode = MODE_OFF; // boots into cold standby

// Temperature pipeline
float SmoothedTEMP = 0;
double Input = 0, Output = 0, Setpoint = 0;
double CurrentTemp = 0;
uint16_t SetTemp = TEMP_DEFAULT;
uint16_t gap = 0;
bool tempInit = false;
bool tipOK = false;
uint8_t tipFaultCount = 0;

// Power
float VOLTAGE = 0;       // supply voltage, measured with heater OFF
float CURRENT = 0;       // last heater-on current (A)
float POWER = 0;         // last heater-on power (W)
float iOffsetV = 0;      // zero-current offset of the shunt input (V)
bool iSaturated = false;
float pOnEst = 0;        // measured power while heater fully ON (W)
double powerCap = DUTY_FRAME_MAX; // max duty (0-255, fraction of frame)
uint8_t lastDuty = 0;    // duty commanded this frame (0-255)

// Tips
char TipName[TIPMAX][TIPNAMELENGTH];
int16_t tipTrim[TIPMAX];
int16_t activeTrim = 0;
uint8_t CurrentTip = 0;
uint8_t NumberOfTips = 1;

// User settings
uint16_t DefaultTemp = TEMP_DEFAULT;
uint16_t SleepTemp = TEMP_SLEEP;
uint8_t BoostTemp = TEMP_BOOST;
uint8_t time2sleep = TIME2SLEEP;
uint8_t time2off = TIME2OFF;
uint8_t timeOfBoost = TIMEOFBOOST;
uint8_t MainScrType = 1;
uint8_t MaxPower = POWER_DEFAULT;
bool PIDenable = PID_ENABLE;
bool beepEnable = BEEP_ENABLE;
bool debugMode = DEBUG_DEFAULT;

// Timing
uint32_t sleepmillis = 0;
uint32_t boostmillis = 0;
uint32_t buzzerPreviousMillis = 0;
uint8_t goneSeconds = 0;

volatile bool userActivity = false; // resets idle timer, never wakes
volatile uint8_t faultPending = FAULT_NONE;

// ============================================================================
//  PID
// ============================================================================
// Starting values for a ~1 Hz control frame -- tune on the bench.
// Output = 0..255 = fraction of the frame the heater is ON.
double aggKp = 20, aggKi = 0.3, aggKd = 8;
double consKp = 10, consKi = 0.25, consKd = 6;
PID ctrl(&Input, &Output, &Setpoint, aggKp, aggKi, aggKd, DIRECT);
bool pidActive = false;

// ============================================================================
//  EEPROM
// ============================================================================
const uint32_t EEPROM_IDENT = 0xBEEFDEB1;
Settings settings;

// ============================================================================
//  HEATER + CONTROL ENGINE
// ============================================================================
enum Phase : uint8_t
{
  PH_SETTLE, // heater off, waiting for things to settle
  PH_CONVERT, // heater off, MAX6675 doing a clean conversion
  PH_HEAT    // read done, heater burst + power measurement
};

Phase phase = PH_SETTLE;
bool controlEnabled = false;
bool heaterOn = false;
bool iMeasured = false;
uint32_t frameStart = 0;
uint32_t phaseStart = 0;
uint32_t onMs = 0;

void heaterPin(bool on)
{
  digitalWrite(CTRL_PIN, on ? HEATER_ON_LEVEL : !HEATER_ON_LEVEL);
  heaterOn = on;
}

float supplyV(float measured)
{
  return (debugMode && measured < VOLTAGE_MIN) ? V_FALLBACK : measured;
}

float readSupplyVoltage()
{
  uint32_t sv = 0;
  for (uint8_t i = 0; i < 8; i++)
    sv += analogRead(VIN_PIN);
  return (((float)sv / 8.0f) * ADC_VREF / ADC_MAX) / VIN_DIV;
}

// Supply voltage with the heater OFF + voltage fault (disabled in debug)
void measureIdleVoltage()
{
  VOLTAGE = readSupplyVoltage();

  if (!debugMode)
  {
    static uint8_t vCount = 0;
    if (VOLTAGE >= VOLTAGE_MAX || (VOLTAGE > 0.5f && VOLTAGE <= VOLTAGE_MIN))
    {
      if (++vCount >= 3)
      {
        vCount = 0;
        faultPending = FAULT_VOLTAGE;
      }
    }
    else
      vCount = 0;
  }
}

// Zero-current offset of the shunt input. Call with heater OFF.
void calibrateCurrentOffset()
{
  heaterPin(false);
  delay(20);
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 64; i++)
  {
    sum += analogRead(I_PIN);
    delay(1);
  }
  iOffsetV = ((float)sum / 64.0f) * ADC_VREF / ADC_MAX;
}

// Heater is fully ON here, so this is the real full-on current and power.
// I = V_shunt / 0.01 ohm   (divided by the amplifier gain if enabled)
void measureOnPower()
{
  uint32_t t0 = micros();
  uint32_t si = 0, sv = 0;
  uint16_t n = 0;
  while ((uint32_t)(micros() - t0) < I_SAMPLE_US)
  {
    si += analogRead(I_PIN);
    sv += analogRead(VIN_PIN);
    n++;
  }
  if (!n)
    return;

  float adcI = (float)si / n;
  float adcV = (float)sv / n;
  iSaturated = (adcI >= 4000.0f);

  float vI = adcI * ADC_VREF / ADC_MAX;
  float amps = ((vI - iOffsetV) / I_AMP_GAIN_EFF) / SHUNT_OHMS;
  CURRENT = (amps < 0) ? 0 : amps;

  float vOn = supplyV((adcV * ADC_VREF / ADC_MAX) / VIN_DIV);
  POWER = vOn * CURRENT;

  if (POWER > 2.0f)
    pOnEst = (pOnEst <= 0) ? POWER : pOnEst + 0.5f * (POWER - pOnEst);
}

// Max-power limiter: average power = P_on * duty  ->  duty cap = MaxPower / P_on
void updatePowerLimit()
{
  float p = pOnEst;
  if (p <= 0)
  {
    float v = supplyV(VOLTAGE);
    if (v > VOLTAGE_MIN)
      p = (v * v) / TIP_R_NOMINAL; // first guess until a burst is measured
  }

  double cap = (p > 0) ? (255.0 * MaxPower / p) : DUTY_FRAME_MAX;
  if (cap > DUTY_FRAME_MAX)
    cap = DUTY_FRAME_MAX;
  if (cap < 2.0)
    cap = 2.0;

  powerCap = cap;
  ctrl.SetOutputLimits(0, powerCap); // also gives PID anti-windup
}

void controlReset()
{
  heaterPin(false);
  lastDuty = 0;
  onMs = 0;
  Output = 0;
  if (pidActive)
  {
    ctrl.SetMode(MANUAL);
    pidActive = false;
  }
  phase = PH_SETTLE;
  frameStart = phaseStart = millis();
}

void controlEnable(bool en)
{
  controlEnabled = en;
  if (en)
    controlReset();
  else
  {
    heaterPin(false);
    lastDuty = 0;
    onMs = 0;
    Output = 0;
  }
}

// Non-blocking state machine. Call as often as possible (loop, BUZZ, ...).
void ControlTick()
{
  if (!controlEnabled)
    return;

  if (faultPending != FAULT_NONE)
  {
    heaterPin(false);
    return;
  }

  uint32_t now = millis();

  switch (phase)
  {
  case PH_SETTLE:
    // heater has been OFF since the end of the last frame
    if (now - phaseStart >= TEMP_SETTLE_MS)
    {
      thermocouple.readCelsius(); // dummy read: aborts the conversion that ran
                                  // with the heater ON and starts a clean one
      measureIdleVoltage();
      phase = PH_CONVERT;
      phaseStart = millis();
    }
    break;

  case PH_CONVERT:
    // heater stays OFF for the whole conversion
    if (now - phaseStart >= MAX6675_CONV_MS)
    {
      SENSORCheck();  // clean reading
      Thermostat();   // decides onMs for this frame
      phase = PH_HEAT;
      phaseStart = millis();
      iMeasured = false;
      if (onMs > 0)
        heaterPin(true);
    }
    break;

  case PH_HEAT:
    if (heaterOn)
    {
      uint32_t t = now - phaseStart;

      if (!iMeasured && t >= I_MEAS_DELAY_MS)
      {
        measureOnPower();
        iMeasured = true;

        static uint8_t ocCount = 0;
        if (CURRENT >= CURRENT_LIMIT || iSaturated)
        {
          heaterPin(false);
          onMs = 0;
          if (++ocCount >= 2)
          {
            ocCount = 0;
            faultPending = FAULT_OVERCURRENT;
          }
        }
        else
          ocCount = 0;
      }

      if (heaterOn && t >= onMs)
        heaterPin(false);
    }

    if (now - frameStart >= FRAME_MS)
    {
      heaterPin(false);
      frameStart = now;
      phaseStart = now;
      phase = PH_SETTLE;
    }
    break;
  }
}

// ============================================================================
//  MODE HANDLING  (single place for all transitions)
// ============================================================================
void setMode(uint8_t m)
{
  if (m == mode)
    return;
  mode = m;

  switch (m)
  {
  case MODE_OFF:
    heaterPin(false);
    onMs = 0;
    Output = 0;
    lastDuty = 0;
    break;
  case MODE_RUN:
    sleepmillis = millis();
    userActivity = true;
    break;
  case MODE_BOOST:
    boostmillis = millis();
    break;
  default:
    break;
  }
}

void wakeUp() { setMode(MODE_RUN); }

// ============================================================================
//  ROTARY ENCODER
// ============================================================================
int16_t rotaryMin = TEMP_MIN;
int16_t rotaryMax = TEMP_MAX;
int16_t rotaryStep = TEMP_STEP;
int16_t rotaryOffset = 0;
int16_t rotaryBaseValue = 0;

void rotaryISR() { encoder.tick(); }

void setRotary(int rmin, int rmax, int rstep, int rvalue)
{
  rotaryMin = rmin;
  rotaryMax = rmax;
  rotaryStep = rstep;
  rotaryBaseValue = rvalue;
  rotaryOffset = encoder.getPosition();
}

int getRotary()
{
  int16_t delta = (int16_t)(encoder.getPosition() - rotaryOffset);
  int16_t value = rotaryBaseValue + delta * rotaryStep;
  if (value < rotaryMin)
  {
    value = rotaryMin;
    rotaryOffset = encoder.getPosition();
    rotaryBaseValue = rotaryMin;
  }
  else if (value > rotaryMax)
  {
    value = rotaryMax;
    rotaryOffset = encoder.getPosition();
    rotaryBaseValue = rotaryMax;
  }
  return value;
}

// ============================================================================
//  BUTTONS
// ============================================================================
enum BtnState
{
  BTN_IDLE,
  BTN_PRESSED,
  BTN_HELD
};
BtnState btnState = BTN_IDLE;
uint32_t btnPressTime = 0;
bool shortPress = false;
bool longPress = false;
bool globalButtonHandling = true;

void handleButton()
{
  static uint32_t lastDebounce = 0;
  bool pressed = !digitalRead(ENC_SW_PIN);
  uint32_t now = millis();

  switch (btnState)
  {
  case BTN_IDLE:
    if (pressed && (now - lastDebounce > DEBOUNCE_TIME))
    {
      btnPressTime = now;
      btnState = BTN_PRESSED;
    }
    break;

  case BTN_PRESSED:
    if (!pressed)
    {
      lastDebounce = now;
      if (now - btnPressTime >= DEBOUNCE_TIME)
        shortPress = true;
      btnState = BTN_IDLE;
    }
    else if (now - btnPressTime >= LONG_PRESS_TIME)
    {
      longPress = true;
      btnState = BTN_HELD;
    }
    break;

  case BTN_HELD:
    if (!pressed)
    {
      lastDebounce = now;
      btnState = BTN_IDLE;
    }
    break;
  }
}

void processButton()
{
  if (!globalButtonHandling)
    return;

  if (shortPress)
  {
    shortPress = false;
    BUZZ(40, 1);
    userActivity = true;

    if (mode == MODE_OFF || mode == MODE_SLEEP)
    {
      wakeUp();
      return;
    }
    setMode(mode == MODE_BOOST ? MODE_RUN : MODE_BOOST);
  }

  if (longPress)
  {
    longPress = false;
    BUZZ(120, 2);
    SetupScreen();
  }
}

// Dedicated ENABLE button (rising edge): wakes from standby / sleep
void handleEnableButton()
{
  static bool last = (digitalRead(ENABLE_PIN) == ENABLE_ACTIVE_LEVEL);
  static uint32_t lastChange = 0;

  bool now = (digitalRead(ENABLE_PIN) == ENABLE_ACTIVE_LEVEL);
  if (now != last && (millis() - lastChange) > DEBOUNCE_TIME)
  {
    lastChange = millis();
    last = now;
    if (now && (mode == MODE_SLEEP || mode == MODE_OFF))
    {
      BUZZ(100, 1);
      wakeUp();
    }
  }
}

// ============================================================================
//  BUZZER  (keeps the control engine running while it waits)
// ============================================================================
void BUZZ(long duration, int buzzcount)
{
  if (!beepEnable)
    return;
  int i = 0;
  bool run = true;
  buzzerPreviousMillis = millis() - (unsigned long)duration;
  while (run)
  {
    ControlTick();
    unsigned long now = millis();
    if (now - buzzerPreviousMillis >= (unsigned long)duration)
    {
      digitalWrite(BUZZ_PIN, !digitalRead(BUZZ_PIN));
      buzzerPreviousMillis = now;
      if (digitalRead(BUZZ_PIN) == HIGH)
        i++;
    }
    if (i == buzzcount && digitalRead(BUZZ_PIN) == LOW)
      run = false;
  }
  digitalWrite(BUZZ_PIN, LOW);
}

// ============================================================================
//  SENSOR  (MAX6675 returns NAN when thermocouple is open / tip missing)
// ============================================================================
void SENSORCheck()
{
  float raw = thermocouple.readCelsius();
  bool valid = !isnan(raw) && raw >= 0.0f && raw <= 1023.75f;

  if (!valid)
  {
    if (tipFaultCount < 255)
      tipFaultCount++;
    if (tipFaultCount >= TIP_FAULT_COUNT)
    {
      tipOK = false;
      tempInit = false;
    }
    return; // never let NAN into the filter
  }

  tipFaultCount = 0;
  tipOK = true;

  if (!tempInit)
  {
    SmoothedTEMP = raw;
    tempInit = true;
  }
  else
    SmoothedTEMP += SMOOTHIE * (raw - SmoothedTEMP);

  CurrentTemp = SmoothedTEMP + activeTrim;
}

// ============================================================================
//  THERMOSTAT  (called once per frame; only decides the burst length onMs)
// ============================================================================
void Thermostat()
{
  updatePowerLimit();

  if (mode == MODE_OFF || !tipOK || CurrentTemp > TEMP_MAX + 30)
  {
    Output = 0;
    lastDuty = 0;
    onMs = 0;
    if (pidActive)
    {
      ctrl.SetMode(MANUAL);
      pidActive = false;
    }
    return;
  }

  if (!pidActive)
  {
    ctrl.SetMode(AUTOMATIC);
    pidActive = true;
  }

  switch (mode)
  {
  case MODE_SLEEP:
    Setpoint = SleepTemp;
    break;
  case MODE_BOOST:
    Setpoint = SetTemp + BoostTemp;
    break;
  default:
    Setpoint = SetTemp;
    break;
  }
  if (Setpoint > TEMP_MAX)
    Setpoint = TEMP_MAX;

  Input = CurrentTemp;
  gap = (uint16_t)fabsf((float)(Setpoint - Input));

  if (PIDenable)
  {
    bool nearTarget = (gap < 15);
    ctrl.SetTunings(
        nearTarget ? consKp : aggKp,
        nearTarget ? consKi : aggKi,
        nearTarget ? consKd : aggKd);
    ctrl.Compute();
  }
  else
  {
    Output = (Input < Setpoint) ? powerCap : 0; // simple on/off
  }

  if (mode == MODE_RUN && gap <= 3)
    mode = MODE_HOLD;
  else if (mode == MODE_HOLD && gap >= 6)
    mode = MODE_RUN;

  if (isnan(Output) || Output < 0)
    Output = 0;
  if (Output > powerCap)
    Output = powerCap;

  lastDuty = (uint8_t)(Output + 0.5);
  onMs = (uint32_t)(Output * FRAME_MS / 255.0 + 0.5);
  if (onMs > HEAT_WINDOW_MS)
    onMs = HEAT_WINDOW_MS;
  if (onMs < MIN_ON_MS)
    onMs = 0;
}

// ============================================================================
//  FAULT / TIP CHECKS  (UI part, called from loop)
// ============================================================================
void FaultCheck()
{
  if (faultPending == FAULT_NONE)
    return;

  uint8_t f = faultPending;
  faultPending = FAULT_NONE;

  bool was = controlEnabled;
  controlEnable(false);
  setMode(MODE_OFF);
  if (f == FAULT_OVERCURRENT)
    MessageScreen(OverCURRmessage, 2);
  else
    MessageScreen(OverVOLTmessage, 2);
  shortPress = false;
  longPress = false;
  sleepmillis = millis();
  controlEnable(was);
}

void TipCheck()
{
  static bool shown = false;

  if (tipOK)
  {
    shown = false;
    return;
  }
  if (debugMode || shown) // disabled in debug mode
    return;

  shown = true;
  bool was = controlEnabled;
  controlEnable(false);
  setMode(MODE_OFF);
  MessageScreen(TipMissingMessage, 3);
  shortPress = false;
  longPress = false;
  sleepmillis = millis();
  controlEnable(was);
}

// ============================================================================
//  ROTARY CHECK
// ============================================================================
void ROTARYCheck()
{
  static uint16_t lastSet = 0;
  SetTemp = (uint16_t)getRotary();
  if (SetTemp != lastSet)
  {
    lastSet = SetTemp;
    userActivity = true;
  }

  if (mode == MODE_BOOST && timeOfBoost)
  {
    goneSeconds = (uint8_t)((millis() - boostmillis) / 1000);
    if (goneSeconds >= timeOfBoost)
    {
      setMode(MODE_RUN);
      BUZZ(200, 1);
    }
  }
}

// ============================================================================
//  SLEEP CHECK  (wake-up is ONLY by the enable button / encoder press)
// ============================================================================
void SLEEPCheck()
{
  bool onStand = (digitalRead(HANDLE_SENSE_PIN) == STAND_ACTIVE_LEVEL);
  bool active = (mode == MODE_RUN || mode == MODE_HOLD || mode == MODE_BOOST);

  if (userActivity)
  {
    userActivity = false;
    sleepmillis = millis();
  }
  uint32_t idleMin = (millis() - sleepmillis) / 60000UL;

  if (active && (onStand || (time2sleep > 0 && idleMin >= time2sleep)))
  {
    setMode(MODE_SLEEP);
    if (onStand)
      BUZZ(150, 1);
    else
      BUZZ(400, 2);
  }
  else if (mode == MODE_SLEEP && time2off > 0 && idleMin >= time2off)
  {
    setMode(MODE_OFF);
    BUZZ(600, 1);
  }
}

// ============================================================================
//  LED HANDLER  (common-anode: LOW = on)
// ============================================================================
void LED_Handler()
{
  bool r = HIGH, g = HIGH, b = HIGH;
  switch (mode)
  {
  case MODE_OFF:
    b = LOW; // blue   = cold standby
    break;
  case MODE_SLEEP:
    r = LOW; // purple = warm sleep
    b = LOW;
    break;
  case MODE_RUN:
    r = LOW; // red    = heating
    break;
  case MODE_HOLD:
    g = LOW; // green  = at temperature
    break;
  case MODE_BOOST:
    r = LOW; // yellow = boost
    g = LOW;
    break;
  default:
    break;
  }
  digitalWrite(LED_R_PIN, r);
  digitalWrite(LED_G_PIN, g);
  digitalWrite(LED_B_PIN, b);
}

// ============================================================================
//  MAIN SCREEN
// ============================================================================
void MainScreen()
{
  uint8_t pwmPct = (uint8_t)((uint16_t)lastDuty * 100 / 255);
  bool atLimit = (lastDuty > 0 && (double)lastDuty + 2.0 >= powerCap);

  u8g.firstPage();
  do
  {
    u8g.setFont(u8g2_font_9x15_tf);
    u8g.setFontPosTop();

    // ── Top bar ─────────────────────────────────────────────────────────
    u8g.setCursor(0, 0);
    u8g.print(TipName[CurrentTip]);

    u8g.setCursor(90, 0);
    switch (mode)
    {
    case MODE_OFF:
      u8g.print(F("STBY"));
      break;
    case MODE_SLEEP:
      u8g.setCursor(81, 0);
      u8g.print(F("SLEEP"));
      break;
    case MODE_BOOST:
      u8g.setCursor(85, 0);
      u8g.print(F("BOOST"));
      break;
    case MODE_HOLD:
      u8g.print(F("HOLD"));
      break;
    case MODE_RUN:
      u8g.print(F("HEAT"));
      break;
    default:
      u8g.print(F("-----"));
      break;
    }

    u8g.drawHLine(0, 14, 128);

    // ── Centre: large current temperature ───────────────────────────────
    u8g.setFont(u8g2_font_fub25_tf);
    u8g.setFontPosTop();

    if (!tipOK)
    {
      u8g.setCursor(35, 17);
      u8g.print(F("---"));
    }
    else if (CurrentTemp > TEMP_MAX)
    {
      u8g.setCursor(35, 17);
      u8g.print(F("OVT"));
    }
    else
    {
      uint16_t t = (CurrentTemp < 0) ? 0 : (uint16_t)CurrentTemp;
      u8g.setCursor((t < 10) ? 100 : (t < 100) ? 68 : 48, 17);
      u8g.print(t);
    }

    u8g.setFont(u8g2_font_9x15_tf);
    u8g.setFontPosTop();
    u8g.setCursor(106, 30);
    u8g.print(DEG "C");

    // ── Bottom bar ───────────────────────────────────────────────────────
    u8g.drawHLine(0, 48, 128);

    // Max power setting
    u8g.setCursor(0, 51);
    u8g.print((uint16_t)MaxPower);
    u8g.print(F("W"));

    u8g.setCursor(0, 18);
    u8g.print(F("PWR"));
    u8g.setCursor(0, 33);

    if (atLimit)
    {
      u8g.drawButtonUTF8(0, 34, U8G2_BTN_INV, 5, 1, 1, "MAX");
    }
    else if (pwmPct == 0)
    {
      u8g.drawButtonUTF8(0, 34, U8G2_BTN_INV, 5, 1, 1, "OFF");
    }
    else
    {
      u8g.print(pwmPct);
      u8g.print(F("%"));
    }

    // SET temp
    u8g.setCursor(43, 51);
    u8g.print(F("SET:"));
    u8g.setCursor((SetTemp < 100) ? 89 : 80, 51);
    u8g.print(SetTemp);
    u8g.print(DEG "C");

    // Boost countdown
    if (mode == MODE_BOOST && timeOfBoost > 0)
    {
      u8g.setCursor(50, 0);
      u8g.print((int)timeOfBoost - (int)goneSeconds);
      u8g.print(F("s"));
    }

  } while (u8g.nextPage());
}

// ============================================================================
//  MENU SCREEN
// ============================================================================
uint8_t MenuScreen(const char *Items[], uint8_t numberOfItems, uint8_t selected)
{
  bool isTipScreen = (strcmp(Items[0], "Tip:") == 0);
  uint8_t lastselected = selected;
  int8_t arrow = selected ? 1 : 0;

  setRotary(0, numberOfItems - 2, 1, selected);
  bool lastbutton = !digitalRead(ENC_SW_PIN);

  do
  {
    selected = (uint8_t)getRotary();
    arrow = (int8_t)constrain(arrow + selected - lastselected, 0, 2);
    lastselected = selected;

    u8g.firstPage();
    do
    {
      u8g.setFont(u8g2_font_9x15_tf);
      u8g.setFontPosTop();
      u8g.drawStr(0, 0, Items[0]);
      if (isTipScreen)
        u8g.drawStr(54, 0, TipName[CurrentTip]);
      u8g.drawStr(0, 16 * (arrow + 1), ">");
      for (uint8_t i = 0; i < 3; i++)
      {
        uint8_t idx = selected + i + 1 - arrow;
        if (idx < numberOfItems)
          u8g.drawStr(12, 16 * (i + 1), Items[idx]);
      }
    } while (u8g.nextPage());

    if (lastbutton && digitalRead(ENC_SW_PIN))
    {
      delay(10);
      lastbutton = false;
    }
  } while (digitalRead(ENC_SW_PIN) || lastbutton);

  BUZZ(60, 1);
  return selected;
}

// ============================================================================
//  MESSAGE SCREEN  (waits for press AND release so the press that dismisses
//  it cannot also wake the iron)
// ============================================================================
void MessageScreen(const char *Items[], uint8_t numberOfItems)
{
  bool lastbutton = !digitalRead(ENC_SW_PIN);
  u8g.firstPage();
  do
  {
    u8g.drawHLine(0, 0, 128);
    u8g.drawHLine(0, 63, 128);
    u8g.drawVLine(0, 0, 64);
    u8g.drawVLine(127, 0, 64);
    u8g.setFont(u8g2_font_9x15_tf);
    u8g.setFontPosTop();
    for (uint8_t i = 0; i < numberOfItems; i++)
      u8g.drawStr(4, 4 + i * 15, Items[i]);
  } while (u8g.nextPage());
  do
  {
    if (lastbutton && digitalRead(ENC_SW_PIN))
    {
      delay(10);
      lastbutton = false;
    }
  } while (digitalRead(ENC_SW_PIN) || lastbutton);

  while (!digitalRead(ENC_SW_PIN))
    delay(5);
  delay(20);
  btnState = BTN_IDLE;
  shortPress = false;
  longPress = false;
}

// ============================================================================
//  INPUT SCREEN
// ============================================================================
uint16_t InputScreen(const char *Items[])
{
  bool lastbutton = !digitalRead(ENC_SW_PIN);
  uint16_t value = 0;
  do
  {
    value = (uint16_t)getRotary();
    u8g.firstPage();
    do
    {
      u8g.setFont(u8g2_font_9x15_tf);
      u8g.setFontPosTop();
      u8g.drawStr(0, 0, Items[0]);
      u8g.setCursor(0, 32);
      u8g.print(F("> "));
      if (value == 0)
        u8g.print(F("Disabled"));
      else
      {
        u8g.print(value);
        u8g.print(F(" "));
        u8g.print(Items[1]);
      }
    } while (u8g.nextPage());
    if (lastbutton && digitalRead(ENC_SW_PIN))
    {
      delay(10);
      lastbutton = false;
    }
  } while (digitalRead(ENC_SW_PIN) || lastbutton);
  return value;
}

// ============================================================================
//  INPUT NAME SCREEN
// ============================================================================
uint8_t InputNameScreen()
{
  uint8_t value = 65;
  for (uint8_t digit = 0; digit < TIPNAMELENGTH - 1; digit++)
  {
    bool lastbutton = !digitalRead(ENC_SW_PIN);
    setRotary(32, 95, 1, 65);
    do
    {
      value = (uint8_t)getRotary();
      u8g.firstPage();
      do
      {
        u8g.setFont(u8g2_font_9x15_tf);
        u8g.setFontPosTop();
        u8g.drawStr(0, 0, "Rename Tip");
        u8g.setCursor(0, 32);
        for (uint8_t i = 0; i < digit; i++)
          u8g.print(TipName[CurrentTip][i]);
        u8g.print((char)value);
        u8g.setCursor(9 * digit, 48);
        u8g.print(F("^"));
      } while (u8g.nextPage());
      if (lastbutton && digitalRead(ENC_SW_PIN))
      {
        delay(10);
        lastbutton = false;
      }
    } while (digitalRead(ENC_SW_PIN) || lastbutton);
    TipName[CurrentTip][digit] = (char)value;
    delay(10);
  }
  TipName[CurrentTip][TIPNAMELENGTH - 1] = 0;
  return value;
}

// ============================================================================
//  INFO SCREEN  (control engine is off while in Setup -> heater OFF)
// ============================================================================
void InfoScreen()
{
  bool exiting = false;
  uint32_t lastRead = 0;
  shortPress = false;
  longPress = false;
  globalButtonHandling = false;

  while (!exiting)
  {
    handleButton();

    if (millis() - lastRead >= 250)
    {
      lastRead = millis();
      SENSORCheck();
      VOLTAGE = readSupplyVoltage();
    }

    u8g.firstPage();
    do
    {
      handleButton();
      u8g.setFont(u8g2_font_6x12_tf);
      u8g.setFontPosTop();

      u8g.setCursor(0, 0);
      u8g.print(F("FW:" VERSION));
      if (debugMode)
        u8g.print(F(" DBG:ON"));
      else
        u8g.print(F(" DBG:OFF"));

      u8g.setCursor(0, 12);
      u8g.print(F("RAW:"));
      u8g.print((int)SmoothedTEMP);
      u8g.print(F(" TMP:"));
      if (tipOK)
        u8g.print((int)CurrentTemp);
      else
        u8g.print(F("NOTIP"));
      u8g.print(F(" T:"));
      u8g.print((int)activeTrim);

      u8g.setCursor(0, 24);
      u8g.print(F("V:"));
      u8g.print(VOLTAGE, 1);
      u8g.print(F(" I:"));
      u8g.print(CURRENT, 1);
      u8g.print(F("A P:"));
      u8g.print((int)POWER);
      u8g.print(F("W"));

      u8g.setCursor(0, 36);
      u8g.print(F("CAP:"));
      u8g.print((int)(powerCap * 100.0 / 255.0));
      u8g.print(F("% POn:"));
      u8g.print((int)pOnEst);
      u8g.print(F("W"));

      u8g.setCursor(0, 48);
      u8g.print(F("MODE:"));
      switch (mode)
      {
      case MODE_OFF:
        u8g.print(F("STBY"));
        break;
      case MODE_SLEEP:
        u8g.print(F("SLEEP"));
        break;
      case MODE_RUN:
        u8g.print(F("RUN"));
        break;
      case MODE_HOLD:
        u8g.print(F("HOLD"));
        break;
      case MODE_BOOST:
        u8g.print(F("BOOST"));
        break;
      }
      u8g.print(tipOK ? F(" TIP:OK") : F(" TIP:--"));
    } while (u8g.nextPage());

    if (shortPress || longPress)
      exiting = true;
  }

  globalButtonHandling = true;
  shortPress = false;
  longPress = false;
}

// ============================================================================
//  CHANGE / DELETE / ADD TIP
// ============================================================================
void ChangeTipScreen()
{
  uint8_t selected = CurrentTip;
  uint8_t lastselected = selected;
  int8_t arrow = selected ? 1 : 0;
  setRotary(0, NumberOfTips - 1, 1, selected);
  bool lastbutton = !digitalRead(ENC_SW_PIN);

  do
  {
    selected = (uint8_t)getRotary();
    arrow = (int8_t)constrain(arrow + selected - lastselected, 0, 2);
    lastselected = selected;
    u8g.firstPage();
    do
    {
      u8g.setFont(u8g2_font_9x15_tf);
      u8g.setFontPosTop();
      u8g.drawStr(0, 0, "Select Tip");
      u8g.drawStr(0, 16 * (arrow + 1), ">");
      for (uint8_t i = 0; i < 3; i++)
      {
        uint8_t idx = selected + i - arrow;
        if (idx < NumberOfTips)
          u8g.drawStr(12, 16 * (i + 1), TipName[idx]);
      }
    } while (u8g.nextPage());
    if (lastbutton && digitalRead(ENC_SW_PIN))
    {
      delay(10);
      lastbutton = false;
    }
  } while (digitalRead(ENC_SW_PIN) || lastbutton);

  BUZZ(60, 1);
  CurrentTip = selected;
  activeTrim = tipTrim[CurrentTip];
  pOnEst = 0; // different tip -> re-measure power
}

void DeleteTipScreen()
{
  if (NumberOfTips == 1)
  {
    MessageScreen(DeleteMessage, 3);
    return;
  }
  if (!MenuScreen(SureItems, 3, 0))
    return;

  if (CurrentTip == NumberOfTips - 1)
  {
    CurrentTip--;
  }
  else
  {
    for (uint8_t i = CurrentTip; i < NumberOfTips - 1; i++)
    {
      memcpy(TipName[i], TipName[i + 1], TIPNAMELENGTH);
      tipTrim[i] = tipTrim[i + 1];
    }
  }
  NumberOfTips--;
  activeTrim = tipTrim[CurrentTip];
  pOnEst = 0;
}

void AddTipScreen()
{
  if (NumberOfTips >= TIPMAX)
  {
    MessageScreen(MaxTipMessage, 1);
    return;
  }
  CurrentTip = NumberOfTips++;
  tipTrim[CurrentTip] = 0;
  activeTrim = 0;
  pOnEst = 0;
  InputNameScreen();
}

void TipScreen()
{
  uint8_t sel = 0;
  bool repeat = true;
  while (repeat)
  {
    sel = MenuScreen(TipItems, 7, sel);
    switch (sel)
    {
    case 0:
      ChangeTipScreen();
      break;
    case 1:
      CalibrationScreen();
      break;
    case 2:
      InputNameScreen();
      break;
    case 3:
      DeleteTipScreen();
      break;
    case 4:
      AddTipScreen();
      break;
    default:
      repeat = false;
      break;
    }
  }
}

// ============================================================================
//  TEMP / TIMER / GENERAL / POWER SCREENS
// ============================================================================
void TempScreen()
{
  uint8_t sel = 0;
  bool repeat = true;
  while (repeat)
  {
    sel = MenuScreen(TempItems, 5, sel);
    switch (sel)
    {
    case 0:
      setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, DefaultTemp);
      DefaultTemp = InputScreen(DefaultTempItems);
      break;
    case 1:
      setRotary(20, 200, TEMP_STEP, SleepTemp);
      SleepTemp = InputScreen(SleepTempItems);
      break;
    case 2:
      setRotary(10, 100, 5, BoostTemp);
      BoostTemp = (uint8_t)InputScreen(BoostTempItems);
      break;
    default:
      repeat = false;
      break;
    }
  }
}

void TimerScreen()
{
  uint8_t sel = 0;
  bool repeat = true;
  while (repeat)
  {
    sel = MenuScreen(TimerItems, 5, sel);
    switch (sel)
    {
    case 0:
      setRotary(0, 30, 1, time2sleep);
      time2sleep = (uint8_t)InputScreen(SleepTimerItems);
      break;
    case 1:
      setRotary(0, 60, 5, time2off);
      time2off = (uint8_t)InputScreen(OffTimerItems);
      break;
    case 2:
      setRotary(0, 180, 10, timeOfBoost);
      timeOfBoost = (uint8_t)InputScreen(BoostTimerItems);
      break;
    default:
      repeat = false;
      break;
    }
  }
}

void GeneralScreen()
{
  uint8_t sel = PIDenable ? 1 : 0;
  sel = MenuScreen(ControlTypeItems, 3, sel);
  PIDenable = (sel == 1);
}

// Enter the desired maximum heater power (W). Applied by the power limiter.
void PowerScreen()
{
  setRotary(POWER_MIN, POWER_MAX_ABS, POWER_STEP, MaxPower);
  MaxPower = (uint8_t)InputScreen(MaxPowerItems);
}

// ============================================================================
//  SETUP SCREEN  (control engine disabled -> heater OFF inside menus)
// ============================================================================
void SetupScreen()
{
  controlEnable(false);
  uint16_t savedTemp = SetTemp;
  uint8_t sel = 0;
  bool repeat = true;

  while (repeat)
  {
    sel = MenuScreen(SetupItems, 10, sel);
    switch (sel)
    {
    case 0:
      TipScreen();
      break;
    case 1:
      TempScreen();
      break;
    case 2:
      TimerScreen();
      break;
    case 3:
      GeneralScreen();
      break;
    case 4:
      beepEnable = (bool)MenuScreen(BuzzerItems, 3, (uint8_t)beepEnable);
      break;
    case 5:
      PowerScreen();
      break;
    case 6:
      InfoScreen();
      break;
    case 7:
      debugMode = (bool)MenuScreen(DebugItems, 3, (uint8_t)debugMode);
      break;
    default:
      repeat = false;
      break;
    }
  }

  saveSettings();
  userActivity = true; // reset idle timer only; does NOT wake from standby
  SetTemp = savedTemp;
  setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, SetTemp);
  faultPending = FAULT_NONE;
  controlEnable(true);
}

// ============================================================================
//  CALIBRATION SCREEN  (heats to default temp so you can compare against a
//  reference thermometer; press = save, long press = cancel)
// ============================================================================
void CalibrationScreen()
{
  globalButtonHandling = false;
  shortPress = false;
  longPress = false;

  uint8_t prevMode = mode;
  uint16_t prevSet = SetTemp;
  mode = MODE_RUN;
  SetTemp = DefaultTemp;

  setRotary(-200, 200, 1, (int)tipTrim[CurrentTip]);
  controlEnable(true);

  bool exiting = false;
  uint32_t lastDraw = 0;
  int16_t trim = tipTrim[CurrentTip];

  while (!exiting)
  {
    handleButton();
    ControlTick();
    FaultCheck();

    trim = (int16_t)getRotary();
    activeTrim = trim; // live preview

    if (millis() - lastDraw >= DRAW_INTERVAL)
    {
      lastDraw = millis();
      int16_t dispTemp = (int16_t)(SmoothedTEMP + trim);
      if (dispTemp < 0)
        dispTemp = 0;

      u8g.firstPage();
      do
      {
        u8g.setFont(u8g2_font_9x15_tf);
        u8g.setFontPosTop();

        u8g.setCursor(0, 0);
        u8g.print(TipName[CurrentTip]);
        u8g.setCursor(62, 0);
        u8g.print(F("CALIBRATE"));
        u8g.drawHLine(0, 14, 128);

        u8g.setFont(u8g2_font_fub25_tf);
        u8g.setFontPosTop();
        if (!tipOK)
        {
          u8g.setCursor(0, 17);
          u8g.print(F("---"));
        }
        else
        {
          if (dispTemp < 10)
            u8g.setCursor(36, 17);
          else if (dispTemp < 100)
            u8g.setCursor(18, 17);
          else
            u8g.setCursor(0, 17);
          u8g.print(dispTemp);
        }

        u8g.setFont(u8g2_font_9x15_tf);
        u8g.setFontPosTop();
        u8g.setCursor(82, 17);
        u8g.print(DEG "C now");

        u8g.drawHLine(0, 44, 128);
        u8g.setCursor(0, 48);
        u8g.print(F("Trim:"));
        if (trim >= 0)
          u8g.print(F("+"));
        u8g.print((int)trim);

        u8g.setCursor(80, 48);
        u8g.print(F("Prs=save"));
      } while (u8g.nextPage());
    }

    if (shortPress)
    {
      shortPress = false;
      tipTrim[CurrentTip] = trim;
      activeTrim = trim;
      saveSettings();
      BUZZ(80, 2);
      exiting = true;
    }

    if (longPress)
    {
      longPress = false;
      activeTrim = tipTrim[CurrentTip]; // cancel
      exiting = true;
    }
  }

  controlEnable(false); // back to menu context: heater OFF
  mode = prevMode;
  SetTemp = prevSet;
  shortPress = false;
  longPress = false;
  globalButtonHandling = true;
  setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, SetTemp);
}

// ============================================================================
//  LOAD / SAVE SETTINGS
// ============================================================================
void loadSettings()
{
  EEPROM.get(0, settings);

  if (settings.signature != EEPROM_IDENT)
  {
    memset(&settings, 0, sizeof(settings));
    settings.signature = EEPROM_IDENT;
    settings.DefaultTemp = TEMP_DEFAULT;
    settings.SleepTemp = TEMP_SLEEP;
    settings.BoostTemp = TEMP_BOOST;
    settings.time2sleep = TIME2SLEEP;
    settings.time2off = TIME2OFF;
    settings.timeOfBoost = TIMEOFBOOST;
    settings.MainScrType = 1;
    settings.PIDenable = PID_ENABLE;
    settings.beepEnable = BEEP_ENABLE;
    settings.CurrentTip = 0;
    settings.NumberOfTips = 1;
    settings.MaxPower = POWER_DEFAULT;
    settings.debugMode = DEBUG_DEFAULT;
    for (uint8_t i = 0; i < TIPMAX; i++)
    {
      settings.TempOffset[i] = 0;
      strncpy(settings.TipName[i], TIPNAME, TIPNAMELENGTH);
      settings.TipName[i][TIPNAMELENGTH - 1] = 0;
    }
    EEPROM.put(0, settings);
    EEPROM.commit();
  }

  DefaultTemp = settings.DefaultTemp;
  SleepTemp = settings.SleepTemp;
  BoostTemp = settings.BoostTemp;
  time2sleep = settings.time2sleep;
  time2off = settings.time2off;
  timeOfBoost = settings.timeOfBoost;
  MainScrType = settings.MainScrType;
  PIDenable = settings.PIDenable;
  beepEnable = settings.beepEnable;
  CurrentTip = settings.CurrentTip;
  NumberOfTips = settings.NumberOfTips;
  MaxPower = settings.MaxPower;
  debugMode = settings.debugMode;

  memcpy(tipTrim, settings.TempOffset, sizeof(tipTrim));
  memcpy(TipName, settings.TipName, sizeof(TipName));

  // Sanity checks
  if (NumberOfTips < 1 || NumberOfTips > TIPMAX)
    NumberOfTips = 1;
  if (CurrentTip >= NumberOfTips)
    CurrentTip = 0;
  if (DefaultTemp < TEMP_MIN || DefaultTemp > TEMP_MAX)
    DefaultTemp = TEMP_DEFAULT;
  if (MaxPower < POWER_MIN || MaxPower > POWER_MAX_ABS)
    MaxPower = POWER_DEFAULT;
  for (uint8_t i = 0; i < TIPMAX; i++)
    TipName[i][TIPNAMELENGTH - 1] = 0;

  activeTrim = tipTrim[CurrentTip];
}

void saveSettings()
{
  settings.signature = EEPROM_IDENT;
  settings.DefaultTemp = DefaultTemp;
  settings.SleepTemp = SleepTemp;
  settings.BoostTemp = BoostTemp;
  settings.time2sleep = time2sleep;
  settings.time2off = time2off;
  settings.timeOfBoost = timeOfBoost;
  settings.MainScrType = MainScrType;
  settings.PIDenable = PIDenable;
  settings.beepEnable = beepEnable;
  settings.CurrentTip = CurrentTip;
  settings.NumberOfTips = NumberOfTips;
  settings.MaxPower = MaxPower;
  settings.debugMode = debugMode;

  memcpy(settings.TempOffset, tipTrim, sizeof(tipTrim));
  memcpy(settings.TipName, TipName, sizeof(TipName));

  EEPROM.put(0, settings);
  EEPROM.commit();
}

// ============================================================================
//  SETUP
// ============================================================================
void setup()
{
  // Heater OFF before anything else
  pinMode(CTRL_PIN, OUTPUT);
  heaterPin(false);

  pinMode(VIN_PIN, INPUT_ANALOG);
  pinMode(I_PIN, INPUT_ANALOG);
  pinMode(HANDLE_SENSE_PIN, INPUT_PULLDOWN);
  pinMode(ENABLE_PIN, INPUT_PULLDOWN);
  pinMode(BUZZ_PIN, OUTPUT);
  pinMode(ENC_DT_PIN, INPUT_PULLUP);
  pinMode(ENC_CLK_PIN, INPUT_PULLUP);
  pinMode(ENC_SW_PIN, INPUT_PULLUP);
  pinMode(LED_R_PIN, OUTPUT);
  pinMode(LED_G_PIN, OUTPUT);
  pinMode(LED_B_PIN, OUTPUT);
  pinMode(PB2, OUTPUT);
  pinMode(PC13, OUTPUT);

  digitalWrite(BUZZ_PIN, LOW);
  digitalWrite(PC13, HIGH);

  analogReadResolution(12);

  u8g.setBusClock(400000); // faster refresh = less blocking time
  u8g.begin();
  u8g.enableUTF8Print();

  loadSettings();

  ctrl.SetSampleTime(FRAME_MS - 20); // Compute() runs once per frame
  ctrl.SetOutputLimits(0, DUTY_FRAME_MAX);
  ctrl.SetMode(MANUAL);
  pidActive = false;

  calibrateCurrentOffset(); // heater is off

  attachInterrupt(digitalPinToInterrupt(ENC_DT_PIN), rotaryISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_CLK_PIN), rotaryISR, CHANGE);

  SetTemp = DefaultTemp;
  setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, DefaultTemp);

  // Prime the temperature reading (heater is off, MAX6675 needs ~220 ms)
  for (uint8_t i = 0; i < 3 && !tipOK; i++)
  {
    delay(250);
    SENSORCheck();
  }
  VOLTAGE = readSupplyVoltage();

  mode = MODE_OFF; // cold standby: heater stays OFF until enable is pressed
  sleepmillis = millis();

  controlEnable(true);
  BUZZ(300, 2);
}

// ============================================================================
//  LOOP
// ============================================================================
void loop()
{
  static uint32_t lastDraw = 0;

  ControlTick();

  handleButton();
  processButton();
  handleEnableButton();
  ROTARYCheck();
  SLEEPCheck();
  FaultCheck();
  TipCheck();

  ControlTick();

  if (millis() - lastDraw >= DRAW_INTERVAL)
  {
    lastDraw = millis();
    MainScreen();
  }

  LED_Handler();

  // heartbeat on the on-board LED
  digitalWrite(PC13, (millis() / 500) & 1);
}
