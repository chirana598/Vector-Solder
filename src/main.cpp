// ============================================================================
//  Soldering Iron Controller — STM32F103 + MAX6675 + C245   v0.8 (FreeRTOS)
//
//  platformio.ini:
//    lib_deps = stm32duino/STM32duino FreeRTOS
//               olikraus/U8g2, br3ttb/PID, mathertel/RotaryEncoder,
//               khoih-prog/FlashStorage_STM32, adafruit/MAX6675 library
//
//  TASKS
//   Control (prio 4)  800 ms sense/heat frame. ONLY task that touches the
//                     MAX6675, the ADC, the PID and the heater-ON edge.
//                     Feeds the hardware watchdog.
//   Logic   (prio 3)  10 ms: buttons, enable button, sleep/off/boost timers,
//                     stand sensor, LED.
//   Buzzer  (prio 3)  plays beeps from a queue (BUZZ() never blocks).
//   UI      (prio 2)  display, menus, rotary encoder, flash saves.
//
//  Frame (Control task):
//   | SETTLE 10 ms | CONVERT 230 ms (heater OFF) | read, PID, heater burst |
//
//  Any task may cut the heater instantly (heaterCut()).  Only the Control
//  task ever switches it ON, and only when heaterPermitted() is true.
// ============================================================================
#include <Arduino.h>
#include <STM32FreeRTOS.h>
#include <IWatchdog.h>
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
#define ENABLE_PIN PB5

#define ENC_SW_PIN PB4
#define ENC_DT_PIN PB3
#define ENC_CLK_PIN PA15

#define LED_R_PIN PB12
#define LED_G_PIN PB13
#define LED_B_PIN PB14
#define CTRL_PIN PB0 // heater MOSFET, plain on/off (needs a gate pull-down!)
#define BUZZ_PIN PB15

// ============================================================================
//  CONSTANTS
// ============================================================================
#define VERSION "v0.8"
#define TIPMAX 8
#define TIPNAMELENGTH 7
#define TIPNAME "C245-i"
#define DEG "\xc2\xb0"

#define TEMP_MIN 150
#define TEMP_MAX 450
#define TEMP_DEFAULT 275
#define TEMP_SLEEP 150
#define TEMP_BOOST 50
#define TEMP_STEP 5

#define TIME2SLEEP 5   // minutes
#define TIME2OFF 15    // minutes
#define TIMEOFBOOST 40 // seconds

#define SMOOTHIE 0.6f

// ---- RTOS ----------------------------------------------------------------
#define WATCHDOG_ENABLE 1 // set 0 while debugging over SWD
#define WATCHDOG_US 2000000UL
#define STACK_CONTROL 384 // words
#define STACK_LOGIC 256
#define STACK_BUZZER 128
#define STACK_UI 768
#define PRIO_CONTROL 4
#define PRIO_LOGIC 3
#define PRIO_BUZZER 3
#define PRIO_UI 2

// ---- Control frame timing --------------------------------------------------
#define FRAME_MS 800
#define TEMP_SETTLE_MS 10
#define MAX6675_CONV_MS 230 // heater OFF for the whole conversion (170-220 ms)
#define I_MEAS_DELAY_MS 20
#define MIN_ON_MS 25
#define HEAT_WINDOW_MS (FRAME_MS - TEMP_SETTLE_MS - MAX6675_CONV_MS - 10)
#define DUTY_FRAME_MAX (255.0 * HEAT_WINDOW_MS / FRAME_MS)
#define HEATER_ON_LEVEL HIGH

#define TIP_FAULT_COUNT 2

// ---- Debug ----------------------------------------------------------------
// Debug ON: "tip missing" screen and supply-voltage check are disabled.
#define DEBUG_DEFAULT true

// ---- Power / current sensing: 0.01 ohm shunt read DIRECTLY by the 12-bit ADC
#define SHUNT_OHMS 0.01f
#define I_AMP_ENABLE false // amplifier compensation kept but inactive
#define I_AMP_GAIN 80.0f
#define I_AMP_GAIN_EFF (I_AMP_ENABLE ? I_AMP_GAIN : 1.0f)
#define ADC_VREF 3.3f
#define ADC_MAX 4095.0f
#define VIN_DIV 0.09f
#define V_FALLBACK 24.0f
#define I_SAMPLE_US 2000
#define CURRENT_LIMIT 12.0f // full-on current (V/R) is ~10 A at 24 V
#define VOLTAGE_MAX 26.0f
#define VOLTAGE_MIN 5.0f
#define TIP_R_NOMINAL 2.5f

#define POWER_DEFAULT 65
#define POWER_MIN 10
#define POWER_MAX_ABS 100
#define POWER_STEP 5

#define BEEP_ENABLE true
#define PID_ENABLE true

#define LONG_PRESS_TIME 650
#define DEBOUNCE_TIME 30
#define DRAW_INTERVAL 100

#define STAND_ACTIVE_LEVEL HIGH
#define ENABLE_ACTIVE_LEVEL HIGH

// ============================================================================
//  MODES
//   OFF = cold standby (heater off, shown "STBY")  <- boot state
//   SLEEP = warm sleep at SleepTemp ; RUN / HOLD / BOOST = active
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
//  DATA STRUCTURES  (layout unchanged -> saved settings are kept)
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

// One consistent snapshot of the Control task's data for the UI
struct Telemetry
{
  float raw;
  float temp;
  bool tipOK;
  float volt;
  float amps;
  float watts;
  float pOn;
  uint8_t duty;
  uint8_t cap;
};

struct BuzzCmd
{
  uint16_t ms;
  uint8_t count;
};

// ============================================================================
//  FORWARD DECLARATIONS
// ============================================================================
void BUZZ(long duration = 200, int buzzcount = 1);
void setMode(uint8_t m);
void heaterCut();
void menuEnter();
void menuExit();
void buttonFlush();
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
//  HARDWARE OBJECTS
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
const char *WdtMessage[] = {"WDT RESET!", "Control hung,", "heater cut."};
const char *MaxTipMessage[] = {"Max tips reached"};

// ============================================================================
//  SHARED STATE  (see ownership comments)
// ============================================================================
// -- mode: written via setMode()/modeCAS() only
volatile uint8_t mode = MODE_OFF;

// -- settings: written by UI, read by other tasks
volatile uint16_t SetTemp = TEMP_DEFAULT;
volatile uint16_t SleepTemp = TEMP_SLEEP;
volatile uint8_t BoostTemp = TEMP_BOOST;
volatile uint8_t MaxPower = POWER_DEFAULT;
volatile bool PIDenable = PID_ENABLE;
volatile bool debugMode = DEBUG_DEFAULT;
volatile int16_t activeTrim = 0;
uint16_t DefaultTemp = TEMP_DEFAULT;
uint8_t time2sleep = TIME2SLEEP;
uint8_t time2off = TIME2OFF;
uint8_t timeOfBoost = TIMEOFBOOST;
uint8_t MainScrType = 1;
bool beepEnable = BEEP_ENABLE;

// -- tips (UI only)
char TipName[TIPMAX][TIPNAMELENGTH];
int16_t tipTrim[TIPMAX];
uint8_t CurrentTip = 0;
uint8_t NumberOfTips = 1;

// -- Control task private
float SmoothedTEMP = 0;
double Input = 0, Output = 0, Setpoint = 0;
double CurrentTemp = 0;
uint16_t gap = 0;
bool tempInit = false;
uint8_t tipFaultCount = 0;
float VOLTAGE = 0, CURRENT = 0, POWER = 0;
float iOffsetV = 0;
bool iSaturated = false;
float pOnEst = 0;
double powerCap = DUTY_FRAME_MAX;
uint8_t lastDuty = 0;
uint32_t onMs = 0;
bool pidActive = false;
volatile bool tipOK = false;
volatile bool pOnReset = false; // UI asks Control to forget pOnEst (tip change)

// -- inter-task flags
volatile bool heaterOn = false;
volatile uint8_t menuDepth = 0;      // >0: heater forbidden (menus/messages)
volatile bool calibActive = false;   // calibration may heat while in a menu
volatile uint8_t faultPending = FAULT_NONE;
volatile bool setupRequested = false;
volatile bool userActivity = false;
volatile bool uiOwnsButton = false;  // Info/Calibration consume button events
volatile uint32_t sleepmillis = 0;
volatile uint32_t boostmillis = 0;
volatile uint8_t goneSeconds = 0;
bool wdtResetFlag = false;

Telemetry tele = {0, 0, false, 0, 0, 0, 0, 0, 255};

// -- RTOS handles
TaskHandle_t controlTaskHandle = NULL;
QueueHandle_t buzzerQueue = NULL;

// ============================================================================
//  PID  (output 0..255 = fraction of the frame the heater is ON)
//  Starting values for ~1 Hz control -- tune on the bench.
// ============================================================================
double aggKp = 20, aggKi = 0.3, aggKd = 8;
double consKp = 10, consKi = 0.25, consKd = 6;
PID ctrl(&Input, &Output, &Setpoint, aggKp, aggKi, aggKd, DIRECT);

// ============================================================================
//  EEPROM
// ============================================================================
const uint32_t EEPROM_IDENT = 0xBEEFDEB1;
Settings settings;

// ============================================================================
//  SMALL HELPERS
// ============================================================================
static inline TickType_t tms(uint32_t ms)
{
  TickType_t t = pdMS_TO_TICKS(ms);
  return t ? t : 1;
}

static inline void wdtFeed()
{
#if WATCHDOG_ENABLE
  IWatchdog.reload();
#endif
}

Telemetry teleGet()
{
  Telemetry t;
  taskENTER_CRITICAL();
  t = tele;
  taskEXIT_CRITICAL();
  return t;
}

bool takeEvent(volatile bool &flag)
{
  bool v;
  taskENTER_CRITICAL();
  v = flag;
  flag = false;
  taskEXIT_CRITICAL();
  return v;
}

// Last-resort halt: heater is off, PC13 blinks fast
void fatalHalt()
{
  digitalWrite(CTRL_PIN, !HEATER_ON_LEVEL);
  for (;;)
  {
    digitalWrite(PC13, !digitalRead(PC13));
    for (volatile uint32_t i = 0; i < 300000; i++)
    {
    }
  }
}

extern "C" void vApplicationStackOverflowHook(TaskHandle_t, char *)
{
  fatalHalt();
}

// ============================================================================
//  HEATER
// ============================================================================
void heaterWrite(bool on)
{
  digitalWrite(CTRL_PIN, on ? HEATER_ON_LEVEL : !HEATER_ON_LEVEL);
  heaterOn = on;
}

// Callable from ANY task: heater off now, and abort the Control task's burst
void heaterCut()
{
  digitalWrite(CTRL_PIN, !HEATER_ON_LEVEL);
  heaterOn = false;
  if (controlTaskHandle)
    xTaskNotifyGive(controlTaskHandle);
}

bool heaterPermitted()
{
  return faultPending == FAULT_NONE &&
         (menuDepth == 0 || calibActive) &&
         mode != MODE_OFF && tipOK;
}

// ============================================================================
//  MODE HANDLING
// ============================================================================
void setMode(uint8_t m)
{
  bool changed = false;
  taskENTER_CRITICAL();
  if (mode != m)
  {
    mode = m;
    changed = true;
  }
  taskEXIT_CRITICAL();
  if (!changed)
    return;

  switch (m)
  {
  case MODE_OFF:
    heaterCut();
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

// Atomic conditional change (used for RUN <-> HOLD so the Control task never
// overwrites a mode change made by the Logic/UI tasks)
bool modeCAS(uint8_t from, uint8_t to)
{
  bool ok = false;
  taskENTER_CRITICAL();
  if (mode == from)
  {
    mode = to;
    ok = true;
  }
  taskEXIT_CRITICAL();
  return ok;
}

void wakeUp() { setMode(MODE_RUN); }

// ============================================================================
//  MENU / BUTTON OWNERSHIP
// ============================================================================
void menuEnter()
{
  taskENTER_CRITICAL();
  menuDepth++;
  taskEXIT_CRITICAL();
  heaterCut();
}

void menuExit()
{
  taskENTER_CRITICAL();
  if (menuDepth)
    menuDepth--;
  taskEXIT_CRITICAL();
}

// ============================================================================
//  BUTTONS  (Logic task owns the state machine)
// ============================================================================
enum BtnState
{
  BTN_IDLE,
  BTN_PRESSED,
  BTN_HELD
};
volatile BtnState btnState = BTN_IDLE;
uint32_t btnPressTime = 0;
volatile bool shortPress = false;
volatile bool longPress = false;

// Forces "held" so the release of the press that closed a menu/message
// produces no event (cannot wake or boost the iron).
void buttonFlush()
{
  taskENTER_CRITICAL();
  btnState = BTN_HELD;
  shortPress = false;
  longPress = false;
  taskEXIT_CRITICAL();
}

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

void processButton() // Logic task, only when no menu is active
{
  if (takeEvent(shortPress))
  {
    BUZZ(40, 1);
    userActivity = true;
    if (mode == MODE_OFF || mode == MODE_SLEEP)
      wakeUp();
    else
      setMode(mode == MODE_BOOST ? MODE_RUN : MODE_BOOST);
  }

  if (takeEvent(longPress))
  {
    BUZZ(120, 2);
    menuEnter(); // released by SetupScreen() when it exits
    setupRequested = true;
  }
}

void handleEnableButton()
{
  static bool last = (digitalRead(ENABLE_PIN) == ENABLE_ACTIVE_LEVEL);
  static uint32_t lastChange = 0;

  bool now = (digitalRead(ENABLE_PIN) == ENABLE_ACTIVE_LEVEL);
  if (now != last && (millis() - lastChange) > DEBOUNCE_TIME)
  {
    lastChange = millis();
    last = now;
    if (now && menuDepth == 0 && (mode == MODE_SLEEP || mode == MODE_OFF))
    {
      BUZZ(100, 1);
      wakeUp();
    }
  }
}

// ============================================================================
//  BUZZER  (queue + task, never blocks the caller)
// ============================================================================
void BUZZ(long duration, int buzzcount)
{
  if (!beepEnable || !buzzerQueue)
    return;
  BuzzCmd c;
  c.ms = (uint16_t)duration;
  c.count = (uint8_t)buzzcount;
  xQueueSend(buzzerQueue, &c, 0);
}

void BuzzerTask(void *)
{
  BuzzCmd c;
  for (;;)
  {
    if (xQueueReceive(buzzerQueue, &c, portMAX_DELAY) == pdTRUE)
    {
      for (uint8_t i = 0; i < c.count; i++)
      {
        digitalWrite(BUZZ_PIN, HIGH);
        vTaskDelay(tms(c.ms));
        digitalWrite(BUZZ_PIN, LOW);
        if (i + 1 < c.count)
          vTaskDelay(tms(c.ms));
      }
    }
  }
}

// ============================================================================
//  CONTROL TASK: sensor, power, thermostat
// ============================================================================
void SENSORCheck()
{
  float raw = thermocouple.readCelsius(); // NAN when thermocouple is open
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

// Supply voltage with heater OFF; fault only while the iron is active
void measureIdleVoltage()
{
  VOLTAGE = readSupplyVoltage();

  static uint8_t vCount = 0;
  if (!debugMode && mode != MODE_OFF &&
      (VOLTAGE >= VOLTAGE_MAX || (VOLTAGE > 0.5f && VOLTAGE <= VOLTAGE_MIN)))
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

void calibrateCurrentOffset() // call with heater OFF (before scheduler)
{
  heaterWrite(false);
  delay(20);
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 64; i++)
  {
    sum += analogRead(I_PIN);
    delay(1);
  }
  iOffsetV = ((float)sum / 64.0f) * ADC_VREF / ADC_MAX;
}

// Heater fully ON: real full-on current and power.  I = V_shunt / 0.01 ohm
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

// avg power = P_on * duty  ->  duty cap = MaxPower / P_on
void updatePowerLimit()
{
  if (pOnReset)
  {
    pOnReset = false;
    pOnEst = 0;
  }

  float p = pOnEst;
  if (p <= 0)
  {
    float v = supplyV(VOLTAGE);
    if (v > VOLTAGE_MIN)
      p = (v * v) / TIP_R_NOMINAL;
  }

  double cap = (p > 0) ? (255.0 * MaxPower / p) : DUTY_FRAME_MAX;
  if (cap > DUTY_FRAME_MAX)
    cap = DUTY_FRAME_MAX;
  if (cap < 2.0)
    cap = 2.0;

  powerCap = cap;
  ctrl.SetOutputLimits(0, powerCap); // also anti-windup
}

void Thermostat()
{
  updatePowerLimit();

  if (!heaterPermitted() || CurrentTemp > TEMP_MAX + 30)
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

  uint8_t m = mode;
  switch (m)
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

  if (gap <= 3)
    modeCAS(MODE_RUN, MODE_HOLD);
  else if (gap >= 6)
    modeCAS(MODE_HOLD, MODE_RUN);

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

void publishTelemetry()
{
  Telemetry t;
  t.raw = SmoothedTEMP;
  t.temp = (float)CurrentTemp;
  t.tipOK = tipOK;
  t.volt = VOLTAGE;
  t.amps = CURRENT;
  t.watts = POWER;
  t.pOn = pOnEst;
  t.duty = lastDuty;
  t.cap = (uint8_t)powerCap;
  taskENTER_CRITICAL();
  tele = t;
  taskEXIT_CRITICAL();
}

// One heater burst. Heater is switched ON here and nowhere else.
void runBurst()
{
  if (onMs == 0 || !heaterPermitted())
    return;

  ulTaskNotifyTake(pdTRUE, 0); // clear stale "cut" notifications
  heaterWrite(true);
  if (!heaterPermitted()) // closes the race with a cut that arrived just now
  {
    heaterWrite(false);
    return;
  }

  // let the current settle, unless someone cuts the heater meanwhile
  if (ulTaskNotifyTake(pdTRUE, tms(I_MEAS_DELAY_MS)))
  {
    heaterWrite(false);
    return;
  }

  measureOnPower();

  static uint8_t ocCount = 0;
  if (CURRENT >= CURRENT_LIMIT || iSaturated)
  {
    heaterWrite(false);
    if (++ocCount >= 2)
    {
      ocCount = 0;
      faultPending = FAULT_OVERCURRENT;
    }
    return;
  }
  ocCount = 0;

  int32_t remaining = (int32_t)onMs - I_MEAS_DELAY_MS - (I_SAMPLE_US / 1000);
  if (remaining > 0)
    ulTaskNotifyTake(pdTRUE, tms((uint32_t)remaining)); // returns early on cut

  heaterWrite(false);
}

void ControlTask(void *)
{
  TickType_t lastWake = xTaskGetTickCount();

  for (;;)
  {
    wdtFeed();

    // 1) SETTLE: heater OFF
    heaterWrite(false);
    vTaskDelay(tms(TEMP_SETTLE_MS));

    // dummy read: aborts the conversion that ran with the heater ON and
    // starts a clean one
    thermocouple.readCelsius();
    measureIdleVoltage();
    wdtFeed();

    // 2) CONVERT: heater stays OFF for the whole conversion
    vTaskDelay(tms(MAX6675_CONV_MS));
    wdtFeed();

    // 3) read, decide, burst
    SENSORCheck();
    Thermostat();
    publishTelemetry();

    runBurst();
    publishTelemetry();
    wdtFeed();

    heaterWrite(false);
    vTaskDelayUntil(&lastWake, tms(FRAME_MS));
  }
}

// ============================================================================
//  LOGIC TASK
// ============================================================================
void LED_Handler()
{
  bool r = HIGH, g = HIGH, b = HIGH; // common anode: LOW = on
  switch (mode)
  {
  case MODE_OFF:
    b = LOW; // blue = cold standby
    break;
  case MODE_SLEEP:
    r = LOW; // purple = warm sleep
    b = LOW;
    break;
  case MODE_RUN:
    r = LOW; // red = heating
    break;
  case MODE_HOLD:
    g = LOW; // green = at temperature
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

void SLEEPCheck()
{
  bool onStand = (digitalRead(HANDLE_SENSE_PIN) == STAND_ACTIVE_LEVEL);
  uint8_t m = mode;
  bool active = (m == MODE_RUN || m == MODE_HOLD || m == MODE_BOOST);

  if (userActivity)
  {
    userActivity = false;
    sleepmillis = millis();
  }
  uint32_t idleMin = (millis() - sleepmillis) / 60000UL;

  if (active && (onStand || (time2sleep > 0 && idleMin >= time2sleep)))
  {
    setMode(MODE_SLEEP);
    BUZZ(onStand ? 150 : 400, onStand ? 1 : 2);
  }
  else if (m == MODE_SLEEP && time2off > 0 && idleMin >= time2off)
  {
    setMode(MODE_OFF);
    BUZZ(600, 1);
  }
}

void BoostCheck()
{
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

void LogicTask(void *)
{
  TickType_t lastWake = xTaskGetTickCount();

  for (;;)
  {
    handleButton();
    handleEnableButton();

    if (menuDepth == 0)
    {
      processButton();
      SLEEPCheck();
      BoostCheck();
    }
    else if (!uiOwnsButton)
    {
      // nobody wants button events right now (plain menus poll the pin)
      shortPress = false;
      longPress = false;
    }

    LED_Handler();
    digitalWrite(PC13, (millis() / 500) & 1); // heartbeat

    vTaskDelayUntil(&lastWake, tms(10));
  }
}

// ============================================================================
//  ROTARY ENCODER  (UI task only)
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

void ROTARYCheck()
{
  static uint16_t lastSet = 0;
  uint16_t s = (uint16_t)getRotary();
  SetTemp = s;
  if (s != lastSet)
  {
    lastSet = s;
    userActivity = true;
  }
}

// ============================================================================
//  UI: faults / tip missing
// ============================================================================
void UIFaultCheck()
{
  uint8_t f = faultPending;
  if (f == FAULT_NONE)
    return;

  menuEnter(); // heater forbidden before the fault is cleared
  setMode(MODE_OFF);
  faultPending = FAULT_NONE;
  if (f == FAULT_OVERCURRENT)
    MessageScreen(OverCURRmessage, 2);
  else
    MessageScreen(OverVOLTmessage, 2);
  menuExit();
  sleepmillis = millis();
}

void UITipCheck()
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
  menuEnter();
  setMode(MODE_OFF);
  MessageScreen(TipMissingMessage, 3);
  menuExit();
  sleepmillis = millis();
}

// ============================================================================
//  MAIN SCREEN
// ============================================================================
void MainScreen()
{
  Telemetry t = teleGet();
  uint8_t m = mode;
  uint8_t duty = (m == MODE_OFF) ? 0 : t.duty;
  uint8_t pwmPct = (uint8_t)((uint16_t)duty * 100 / 255);
  bool atLimit = (duty > 0 && (uint16_t)duty + 2 >= t.cap);
  uint16_t setT = SetTemp;

  u8g.firstPage();
  do
  {
    u8g.setFont(u8g2_font_9x15_tf);
    u8g.setFontPosTop();

    // ── Top bar ─────────────────────────────────────────────────────────
    u8g.setCursor(0, 0);
    u8g.print(TipName[CurrentTip]);

    u8g.setCursor(90, 0);
    switch (m)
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

    // ── Centre: large temperature ───────────────────────────────────────
    //u8g.setFont(u8g2_font_fub25_tf);
    u8g.setFontPosTop();

    if (!t.tipOK)
    {
      u8g.setCursor(35, 17);
      u8g.print(F("---"));
    }
    else if (t.temp > TEMP_MAX)
    {
      u8g.setCursor(35, 17);
      u8g.print(F("OVT"));
    }
    else
    {
      uint16_t v = (t.temp < 0) ? 0 : (uint16_t)t.temp;
      u8g.setCursor((v < 10) ? 100 : (v < 100) ? 68 : 48, 17);
      u8g.print(v);
    }

    u8g.setFont(u8g2_font_9x15_tf);
    u8g.setFontPosTop();
    u8g.setCursor(106, 30);
    u8g.print(DEG "C");

    // ── Bottom bar ───────────────────────────────────────────────────────
    u8g.drawHLine(0, 48, 128);

    u8g.setCursor(0, 51);
    u8g.print((uint16_t)MaxPower);
    u8g.print(F("W"));

    u8g.setCursor(0, 18);
    u8g.print(F("PWR"));
    u8g.setCursor(0, 33);

    if (atLimit)
      u8g.drawButtonUTF8(0, 34, U8G2_BTN_INV, 5, 1, 1, "MAX");
    else if (pwmPct == 0)
      u8g.drawButtonUTF8(0, 34, U8G2_BTN_INV, 5, 1, 1, "OFF");
    else
    {
      u8g.print(pwmPct);
      u8g.print(F("%"));
    }

    u8g.setCursor(43, 51);
    u8g.print(F("SET:"));
    u8g.setCursor((setT < 100) ? 89 : 80, 51);
    u8g.print(setT);
    u8g.print(DEG "C");

    if (m == MODE_BOOST && timeOfBoost > 0)
    {
      u8g.setCursor(50, 0);
      u8g.print((int)timeOfBoost - (int)goneSeconds);
      u8g.print(F("s"));
    }

  } while (u8g.nextPage());
}

// ============================================================================
//  MENU SCREENS  (UI task; blocking loops are harmless in an RTOS)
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
      vTaskDelay(tms(10));
      lastbutton = false;
    }
    vTaskDelay(tms(5));
  } while (digitalRead(ENC_SW_PIN) || lastbutton);

  BUZZ(60, 1);
  return selected;
}

// Waits for press AND release, then flushes the button state machine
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
      vTaskDelay(tms(10));
      lastbutton = false;
    }
    vTaskDelay(tms(5));
  } while (digitalRead(ENC_SW_PIN) || lastbutton);

  while (!digitalRead(ENC_SW_PIN))
    vTaskDelay(tms(5));
  vTaskDelay(tms(20));
  buttonFlush();
}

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
      vTaskDelay(tms(10));
      lastbutton = false;
    }
    vTaskDelay(tms(5));
  } while (digitalRead(ENC_SW_PIN) || lastbutton);
  return value;
}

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
        vTaskDelay(tms(10));
        lastbutton = false;
      }
      vTaskDelay(tms(5));
    } while (digitalRead(ENC_SW_PIN) || lastbutton);
    TipName[CurrentTip][digit] = (char)value;
    vTaskDelay(tms(10));
  }
  TipName[CurrentTip][TIPNAMELENGTH - 1] = 0;
  return value;
}

// ============================================================================
//  INFO SCREEN  (heater is forbidden inside Setup; values from telemetry)
// ============================================================================
void InfoScreen()
{
  uiOwnsButton = true;
  buttonFlush();
  bool exiting = false;

  while (!exiting)
  {
    Telemetry t = teleGet();
    uint8_t m = mode;

    u8g.firstPage();
    do
    {
      //u8g.setFont(u8g2_font_6x12_tf);
      u8g.setFontPosTop();

      u8g.setCursor(0, 0);
      u8g.print(F("FW:" VERSION));
      if (debugMode)
        u8g.print(F(" DBG:ON"));
      else
        u8g.print(F(" DBG:OFF"));

      u8g.setCursor(0, 12);
      u8g.print(F("RAW:"));
      u8g.print((int)t.raw);
      u8g.print(F(" TMP:"));
      if (t.tipOK)
        u8g.print((int)t.temp);
      else
        u8g.print(F("NOTIP"));
      u8g.print(F(" T:"));
      u8g.print((int)activeTrim);

      u8g.setCursor(0, 24);
      u8g.print(F("V:"));
      u8g.print(t.volt, 1);
      u8g.print(F(" I:"));
      u8g.print(t.amps, 1);
      u8g.print(F("A P:"));
      u8g.print((int)t.watts);
      u8g.print(F("W"));

      u8g.setCursor(0, 36);
      u8g.print(F("CAP:"));
      u8g.print((int)((uint16_t)t.cap * 100 / 255));
      u8g.print(F("% POn:"));
      u8g.print((int)t.pOn);
      u8g.print(F("W"));

      u8g.setCursor(0, 48);
      u8g.print(F("MODE:"));
      switch (m)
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
      u8g.print(t.tipOK ? F(" TIP:OK") : F(" TIP:--"));
    } while (u8g.nextPage());

    if (takeEvent(shortPress) || takeEvent(longPress))
      exiting = true;
    vTaskDelay(tms(50));
  }

  uiOwnsButton = false;
  buttonFlush();
}

// ============================================================================
//  TIP SCREENS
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
      vTaskDelay(tms(10));
      lastbutton = false;
    }
    vTaskDelay(tms(5));
  } while (digitalRead(ENC_SW_PIN) || lastbutton);

  BUZZ(60, 1);
  CurrentTip = selected;
  activeTrim = tipTrim[CurrentTip];
  pOnReset = true; // different tip -> Control re-measures power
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
  pOnReset = true;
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
  pOnReset = true;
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
//  TEMP / TIMER / GENERAL / POWER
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

void PowerScreen()
{
  setRotary(POWER_MIN, POWER_MAX_ABS, POWER_STEP, MaxPower);
  MaxPower = (uint8_t)InputScreen(MaxPowerItems);
}

// ============================================================================
//  SETUP SCREEN
//  menuEnter() was already done by the Logic task on the long press; this
//  function releases it on exit.  The heater is forbidden for the whole time.
// ============================================================================
void SetupScreen()
{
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

  saveSettings(); // heater is off here (menuDepth > 0)
  userActivity = true;
  SetTemp = savedTemp;
  setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, SetTemp);
  menuExit();
  buttonFlush(); // the "Return" press must not wake or boost the iron
}

// ============================================================================
//  CALIBRATION SCREEN
//  Heats to the default temperature so you can compare against a reference
//  thermometer.  Press = save, long press = cancel.
// ============================================================================
void CalibrationScreen()
{
  uiOwnsButton = true;
  buttonFlush();

  uint8_t prevMode = mode;
  uint16_t prevSet = SetTemp;
  SetTemp = DefaultTemp;
  setMode(MODE_RUN);
  calibActive = true; // the only case where heating is allowed inside a menu

  setRotary(-200, 200, 1, (int)tipTrim[CurrentTip]);

  bool exiting = false;
  int16_t trim = tipTrim[CurrentTip];

  while (!exiting)
  {
    UIFaultCheck();

    trim = (int16_t)getRotary();
    activeTrim = trim; // live preview (Control applies it each frame)

    Telemetry t = teleGet();
    int16_t dispTemp = (int16_t)(t.raw + trim);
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

      //u8g.setFont(u8g2_font_fub25_tf);
      u8g.setFontPosTop();
      if (!t.tipOK)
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

    if (takeEvent(shortPress))
    {
      calibActive = false;
      heaterCut(); // heater OFF before the flash write
      tipTrim[CurrentTip] = trim;
      activeTrim = trim;
      saveSettings();
      BUZZ(80, 2);
      exiting = true;
    }
    else if (takeEvent(longPress))
    {
      activeTrim = tipTrim[CurrentTip]; // cancel
      exiting = true;
    }

    vTaskDelay(tms(50));
  }

  calibActive = false;
  heaterCut();
  setMode(prevMode);
  SetTemp = prevSet;
  uiOwnsButton = false;
  buttonFlush();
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
  EEPROM.commit(); // stalls the whole MCU briefly: heater must be OFF here
}

// ============================================================================
//  UI TASK
// ============================================================================
void UITask(void *)
{
  if (wdtResetFlag)
  {
    menuEnter();
    MessageScreen(WdtMessage, 3);
    menuExit();
  }

  TickType_t lastWake = xTaskGetTickCount();

  for (;;)
  {
    if (setupRequested)
    {
      setupRequested = false;
      SetupScreen();
    }

    ROTARYCheck();
    UIFaultCheck();
    UITipCheck();
    MainScreen();

    vTaskDelayUntil(&lastWake, tms(DRAW_INTERVAL));
  }
}

// ============================================================================
//  SETUP / LOOP
// ============================================================================
void setup()
{
  // Heater OFF before anything else
  pinMode(CTRL_PIN, OUTPUT);
  heaterWrite(false);

#if WATCHDOG_ENABLE
  wdtResetFlag = IWatchdog.isReset(true);
#endif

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

  u8g.setBusClock(400000);
  u8g.begin();
  u8g.enableUTF8Print();

  loadSettings();

  ctrl.SetSampleTime(FRAME_MS - 20); // Compute() runs once per frame
  ctrl.SetOutputLimits(0, DUTY_FRAME_MAX);
  ctrl.SetMode(MANUAL);
  pidActive = false;

  calibrateCurrentOffset();

  attachInterrupt(digitalPinToInterrupt(ENC_DT_PIN), rotaryISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_CLK_PIN), rotaryISR, CHANGE);

  SetTemp = DefaultTemp;
  setRotary(TEMP_MIN, TEMP_MAX, TEMP_STEP, DefaultTemp);

  // Prime the temperature (heater off, MAX6675 needs ~220 ms)
  for (uint8_t i = 0; i < 3 && !tipOK; i++)
  {
    delay(250);
    SENSORCheck();
  }
  VOLTAGE = readSupplyVoltage();
  publishTelemetry();

  mode = MODE_OFF; // cold standby until enable is pressed
  sleepmillis = millis();

  buzzerQueue = xQueueCreate(4, sizeof(BuzzCmd));
  if (!buzzerQueue)
    fatalHalt();

  if (xTaskCreate(ControlTask, "ctl", STACK_CONTROL, NULL, PRIO_CONTROL, &controlTaskHandle) != pdPASS)
    fatalHalt();
  if (xTaskCreate(LogicTask, "log", STACK_LOGIC, NULL, PRIO_LOGIC, NULL) != pdPASS)
    fatalHalt();
  if (xTaskCreate(BuzzerTask, "buz", STACK_BUZZER, NULL, PRIO_BUZZER, NULL) != pdPASS)
    fatalHalt();
  if (xTaskCreate(UITask, "ui", STACK_UI, NULL, PRIO_UI, NULL) != pdPASS)
    fatalHalt();

  BUZZ(300, 2);

#if WATCHDOG_ENABLE
  IWatchdog.begin(WATCHDOG_US); // fed by the Control task
#endif

  vTaskStartScheduler(); // does not return
  fatalHalt();
}

void loop()
{
  // never reached: everything runs in tasks
}