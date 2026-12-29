// =============================================================================
// Battery Cycler + EIS Combined Firmware
//   Firmware : Bat_An_20261225b      (Bat_An_YYYYMMDD + a,b,c... per release that day)
//   Board    : 2.0 "Mizuhashi"       (1.0 "Smith" = previous board; use FW 1.1 there)
//
// !!! BOARD 2.0 ONLY. The discharge DAC scale, DAC reference and shunt polarity
// !!! differ from Board 1.0.
//
// Bat_An_20261225b (2026-12-25):
//   * CC discharge corrects its own setpoint, like CC charge: about 1.5 s into each
//     discharge the INA226 error is folded into DAC-C ("[DCCAL]" line). The result
//     is reused as the starting point while the target current stays the same.
//
// Bat_An_20261225a (2026-12-25):
//   * Hardware CV trims its own setpoint: a few seconds into each CV phase the
//     average error against the ADS1115 is folded into DAC-B (see CV_TRIM_*). The
//     trim is stored in NVS, so later runs start on target. 'Z' clears it.
//   * DAC codes are rounded instead of truncated (was up to 1.2 mV low).
//
// Bat_An_20261223a (2026-12-23):
//   * Current limits raised to 3.50 A in both directions (over-current stop 3.70 A).
//   * 'F' is capped at 4.00 A so the stop stays inside the INA226's 4.09 A range.
//   * ADS1115 range on the 100 mOhm shunt widened (clipped at 2.56 A, now 5.12 A).
//
// Bat_An_20261222a (2026-12-22) — first release for Board 2.0:
//   * Discharge setpoint: CH_C_SCALE 2.00 -> 1.40 V/A (R55/R56 is now 13k/1k).
//   * DAC runs from the REF5050 (VDD reference, 0-5 V) instead of the internal
//     4.096 V reference.
//   * INA226 reads the shared 20 mOhm shunt in both directions and is the primary
//     current reading for charge AND discharge. The 100 mOhm shunt on the ADS1115
//     is a secondary reading (AUX line + redundant over-current check).
//   * Hardware CV: the in-amp-fed CV error amp regulates at the target (DAC-B =
//     target). The software PI is the backup and takes over only if the measured
//     voltage stays above target.
//   * Hardware discharge cutoff on DAC-D (LM397 + BSS138 latch), armed by
//     armDischarge(). Firmware detects the trip and keeps a slightly lower
//     software cutoff as backup.
//   * Input-voltage monitor on IO3 with soft lockout. The 5 V analog ICs only run
//     from the 12 V input, so they are brought up when it appears and
//     re-initialised after it is lost (USB alone no longer hangs at boot).
//   * INA226 ALERT opens the charge PMOS pair on over-current without the MCU.
//   * LED power-on trickle; three slow flashes on the first boot of a new build.
//
// V1.1 (2026-10-28):
//   * Loop pass count: 'L,start,end,guardV,count' (count optional; 0/absent = 50
//     for old hosts). After the last pass the sequence CONTINUES with the steps
//     after the loop instead of ending the run.
//   * ADS1115 reads are bounded (ADS_TIMEOUT_MS). The Adafruit driver waits on
//     conversionComplete() with no timeout, and a failed I2C read returns 0x01xx
//     (bit 15 clear), so an unresponsive ADS hung loop() forever — fan/outputs
//     frozen, DATA stopped, 's' ignored. Repeated failures now FAULT through the
//     normal shutdown (fan run-on included), and a failed read fails any verify.
//   * 's' is honoured during an interleaved EIS step (previously swallowed by
//     runDFT's STOP check, so the protocol kept running after the host quit).
//   * Outputs driven safe BEFORE the 3 s USB-CDC wait (they floated for 3 s).

// Hardware: ESP32-S3-WROOM-1U-N16R8 (combined cycler + EIS board)
// Cycler ICs : MCP4728 (Quad DAC), ADS1115, INA226, TMUX1136, force relay
//              (called "G6S-2" in comments; Board 2.0 fits a G6RN), reed relay,
//              AO3400A fan
// EIS  IC    : AD5941 (SPI), using the Analog Devices ad5940 driver library
//
// -----------------------------------------------------------------------------
// WHAT THIS FILE IS
// -----------------------------------------------------------------------------
// This merges two previously-separate firmwares:
//   1. Battery_cycler_V4  (I2C: DAC/ADS/INA226, single-char serial protocol)
//   2. ESP_Test_V9        (SPI: AD5941 EIS, line-based START/TEST/STOP protocol)
//
// The EIS measurement engine (runDFT, RCAL pre-sweep, coherent frequency
// snapping, impedance math, sweep/test loops) is reproduced EXACTLY from V9.
// The only changes to the EIS code are mechanical:
//   * pins remapped to the new board (SPI + AD5941 control lines below)
//   * its state enum renamed  IDLE_STATE/SWEEP_STATE/TEST_STATE
//                          -> EIS_IDLE/EIS_SWEEP/EIS_TEST  (var: eisState)
//     because V9's state variable was also named `currentState`, which
//     collides with the cycler's top-level state variable.
//   * its raw serial OUTPUT is preserved verbatim (no "MSG,"/"DATA," prefix)
//     so the existing EIS host parser keeps working unchanged.
//
// -----------------------------------------------------------------------------
// !!! REQUIRED LIBRARY FILES  !!!
// -----------------------------------------------------------------------------
// This sketch #includes "ad5940.h" and links against the Analog Devices AD5940
// driver. Place  ad5940.c  and  ad5940.h  in THIS sketch folder (same place as
// this .ino), exactly as they were in the ESP_Test_V9 project. Arduino compiles
// every .c/.cpp in the folder, so ad5940.c will be built and linked. Without
// those two files the sketch will not compile.
//
// -----------------------------------------------------------------------------
// HOW EIS MODE WORKS AT RUNTIME
// -----------------------------------------------------------------------------
//   From cycler IDLE, send  'e'  -> startEIS() runs the safe hardware handoff
//   (cycler powered down, battery verified, G6S2 opened, reed relay closed,
//   sense MUX flipped to the EIS board) and enters EIS mode.
//   While in EIS mode the main loop hands control to handleEIS(), which speaks
//   the V9 line protocol:
//        START <points> <startHz> <stopHz>   full RCAL + battery sweep
//        TEST                                 100 Hz RCAL then continuous read
//        STOP                                 halt sweep/test -> EIS idle
//        EXIT                                 leave EIS mode -> cycler IDLE
//   During EIS the cycler's DATA logging and watchdogs are suspended (all
//   cycler power paths are off; only <100 mA flows through the reed relay).
//   A battery-temperature guard still runs between EIS measurements.
// =============================================================================

#include <Wire.h>
#include <SPI.h>
#include <Adafruit_MCP4728.h>
#include <Adafruit_ADS1X15.h>
#include <math.h>
#include <Preferences.h>

// AD5941 driver (C library). CHIPSEL selects the 594x variant, as in V9.
#define CHIPSEL_594X
extern "C" {
  #include "ad5940.h"
}

Adafruit_MCP4728 dac;
Adafruit_ADS1115 ads;

// Bump on every release; the host prints it and logs it in CSVs.
const char* FW_VERSION = "Bat_An_20261225b";
const char* BOARD_REV  = "2.0";
const char* BOARD_NAME = "Mizuhashi";

// =============================================================================
// SECTION 1: PIN ASSIGNMENTS  (NEW COMBINED-BOARD PINOUT)
// =============================================================================

// --- Battery Cycler control (unchanged from V4) ---
const int BUCK_EN       = 12;  // Buck converter enable
const int BUCK_SWITCH   = 13;  // PMOS protection layer BJT base
const int LED_CHARGE    = 16;  // Charge LED
const int LED_DISCHARGE = 17;  // Discharge LED
const int LED_EIS       = 18;  // EIS status LED
const int T1_PIN        = 8;   // Thermistor 1 (NMOS heatsink)
const int T2_PIN        = 9;   // Thermistor 2 (Battery)
const int MAIN_RELAY_EN = 10;  // G6S-2: HIGH = connect battery force lines to cycler
const int REED_RELAY_EN = 11;  // Reed relay: HIGH = connect EIS force lines to battery
const int DAC_LDAC      = 14;  // Pulse LOW to latch all 4 DAC channels simultaneously
const int MUX_SEL       = 21;  // LOW = sense -> cycler (ADS1115), HIGH = sense -> EIS board
const int FAN_EN        = 15;  // HIGH = enable AO3400A fan low-side switch

const int VIN_SENSE_PIN = 3;   // eFuse output (+12VA) through 1M/250k, ADC1

// --- I2C (cycler) ---  SDA = IO1, SCL = IO2 (asserted in setup via Wire.begin)

// --- AD5941 (EIS) — SPI + control lines (NEW) ---
const int AD5941_MOSI  = 4;
const int AD5941_MISO  = 5;
const int AD5941_SCLK  = 6;
const int AD5941_CS    = 7;
const int AD5941_RST   = 42;
const int AD5941_GPIO1 = 41;   // AD5941 output — not read by the ESP32
const int AD5941_GPIO0 = 40;   // AD5941 interrupt (active LOW) -> ESP32 input
const int AD5941_GPIO2 = 39;   // AD5941 output — not read by the ESP32
unsigned long SEQ_EIS_PRESETTLE_MS = 30000;

// Aliases so the AD5940 HAL / init code below reads like the original V9.
#define PIN_CS   AD5941_CS
#define PIN_RST  AD5941_RST
#define PIN_INT  AD5941_GPIO0

// =============================================================================
// SECTION 2: HARDWARE SCALING CONSTANTS  (cycler)
// =============================================================================

// MCP4728 VDD = reference = REF5050 (+5VD). Also passed as the DAC-D "hold" value:
// with D at full scale the cutoff comparator clamps the discharge op-amp off.
const float DAC_VREF = 5.000f;

// Channel A: Charge CC setpoint
//   INA180A1 gain = 20x, shunt = 20m(ohm) -> V_sense = I * 0.020 * 20 = I * 0.40
const float CH_A_SCALE = 0.40;

// --- Channel A calibration: offset + gain model (replaces old CH_A_CAL scalar) --
// Board 1.0 showed a fixed ~+14 mV offset here. Board 2.0 starts from 0: read the
// "[CCCAL] ... offset=" line after a CC step and enter it below. A multiplicative trim
// can only be correct at ONE current, so it's replaced with:
//     V_dac = I * CH_A_SCALE * CH_A_GAIN + chACalOffsetV
// CH_A_OFFSET_V is the nominal (compile-time) offset cancel; chACalOffsetV is the
// LIVE offset the CC auto-cal updates per segment (seeded from CH_A_OFFSET_V).
const float CH_A_GAIN     = 1.00f;    // slope trim (bench data shows ~unity)
const float CH_A_OFFSET_V = 0.000f;   // per-board nominal offset cancel (V)
float       chACalOffsetV = CH_A_OFFSET_V;  // live offset (auto-cal writes this)

// --- One-shot CC auto-calibration -------------------------------------------
// At the start of each PURE-CC segment, hold the commanded current for
// CC_AUTOCAL_SETTLE_MS (long enough for the input adapter to finish ramping),
// measure the actual charge current, and fold the residual error into
// chACalOffsetV. This is FEED-FORWARD, not a control loop: it fires ONCE per
// segment and then leaves DAC-A static, so it never contends with the op-amp's
// hardware CC regulation. It is NOT armed for CV steps (the PI owns DAC-A there).
bool          CC_AUTOCAL_ENABLE   = true;
unsigned long CC_AUTOCAL_SETTLE_MS = 5000;   // <-- TUNE: input-adapter ramp time
const float   CC_AUTOCAL_MIN_I     = 0.010f; // skip auto-cal below this (poor SNR)
const float   CC_AUTOCAL_MAX_ADJUST = 0.050f;// clamp |offset - nominal| (V), safety

bool          ccAutoCalPending = false;      // armed at CC segment start
unsigned long ccAutoCalStart   = 0;          // millis when armed
float         ccAutoCalTargetI = 0.0f;       // current being calibrated (A)

// chargeDACVolts() — the DAC-A setpoint helper — is DEFINED just before setup(),
// not here. Defining any function above the ComplexData struct (Section 5C) makes
// it the file's first function definition, which is where Arduino injects its
// auto-generated prototypes; those reference ComplexData and would then appear
// before the struct is declared. Keep all function DEFINITIONS below Section 5C.
float chargeDACVolts(float i);

// Channel B: Charge CV setpoint — cell volts (differential Kelvin sense, gain 1).
//   Fixed offset; the self-trim (CV_TRIM_*) adds to it. Normally leave at 0.
const float CH_B_OFFSET_V = 0.000f;
// Channel C: Discharge current setpoint
//   Shunt = 100m(ohm), 13k/1k divider (/14) -> DAC = I * 0.10 * 14 = I * 1.40
const float CH_C_SCALE = 1.40f;
//
// Self-correction, same idea as the CC charge one and against the same reference:
// the INA226 on the shared 20 mOhm shunt. (Not the ADS1115: the discharge op-amp
// already regulates the 100 mOhm shunt the ADS reads, so that shunt's tolerance
// would stay uncorrected.) No input adapter is involved, so it can run much sooner
// than the charge one. Once per discharge segment, then DAC-C is left alone.
bool                DIS_CAL_ENABLE    = true;
const unsigned long DIS_CAL_SETTLE_MS = 1000;
const unsigned long DIS_CAL_AVG_MS    = 500;
const float         DIS_CAL_MAX_V     = 0.030f;  // clamp on DAC-C: 30 mV (21 mA) ...
const float         DIS_CAL_MAX_FRAC  = 0.03f;   // ... plus 3 % of the setpoint
// Channel D: Discharge cutoff comparator — cell volts (Vmin). See armDischarge().

// --- Thermistor (NTC, voltage divider, 3.3V rail) ---
const float THERM_V_IN  = 3.32;
const float THERM_R_FIX = 9900.0;
const float THERM_R0    = 10000.0;
const float THERM_T0    = 298.15;
const float THERM_BETA  = 3950.0;

// --- INA226 I2C address and register map ---
const uint8_t INA226_ADDR       = 0x40;
const uint8_t INA226_REG_CONFIG = 0x00;
const uint8_t INA226_REG_SHUNT  = 0x01;
const uint8_t INA226_REG_MASK   = 0x06;
const uint8_t INA226_REG_ALERT  = 0x07;
// Current is computed from the raw shunt register, so it does not depend on the
// calibration register surviving a 5 V dip. 2.5 uV / 20 mOhm = 125 uA per count,
// full scale +/-4.096 A. Sign: + = charge, - = discharge.
const float   INA226_SHUNT_LSB_V = 2.5e-6f;
const float   PACK_SHUNT_OHMS    = 0.020f;    // R74; trim here if needed

// --- ADS1115 calibration ---
const float V_BATT_CAL = 1.0f;

// --- Input-voltage monitor (IO3) ---
const float VIN_DIV_RATIO  = 5.0f;     // (1M + 250k) / 250k
const float VIN_CAL        = 1.00f;    // trim: DMM reading / reported reading
const float VIN_LOCKOUT_V  = 9.0f;     // below this: no starts; a running test stops
const float VIN_RECOVER_V  = 9.5f;     // must rise above this to clear the lockout
const float VIN_LOST_V     = 7.5f;     // eFuse is off (UVLO ~8.1 V): 5 V rails are gone
const unsigned long VIN_DEBOUNCE_MS = 200;

// =============================================================================
// SECTION 3: OPERATING PARAMETERS (all editable via serial)
// =============================================================================

// --- Safety envelope: board (inductor) + LFP chemistry limits ---------------
// Board 2.0 ceilings behind the current limits: INA226 range 4.09 A, discharge DAC
// 3.57 A. Voltage limits are LFP.
// Hard bounds enforced on every protocol step (W) and every manual setpoint.
// These are the OUTER envelope; the operating defaults below sit inside them.
// Advertised to the host at boot and on '?' as: LIMITS,<Ichg>,<Idis>,<Vmax>,<Vmin>
// Edit HERE to retarget for a different chemistry / board revision.
const float LIM_I_CHARGE_MAX    = 3.50f;   // A  — charge path ceiling
const float LIM_I_DISCHARGE_MAX = 3.50f;   // A  — discharge path ceiling
const float LIM_V_MAX           = 3.68f;   // V  — LFP overvoltage ceiling
const float LIM_V_MIN           = 2.10f;   // V  — LFP undervoltage floor

float TARGET_CHARGE_I    = 0.200;  // A  — CC charge current
float MAX_CHARGE_V       = 3.600;  // V  — CV charge cutoff / battery max
float TARGET_DISCHARGE_I = 0.200;  // A  — discharge current
float MIN_DISCHARGE_V    = 2.500;  // V  — discharge cutoff
// OC fault is the outermost runtime backstop: it MUST sit above the discharge
// cap or every high-current run trips instantly. Derived so it tracks the
// envelope automatically if LIM_I_DISCHARGE_MAX changes.
float MAX_CURRENT_FAULT  = LIM_I_DISCHARGE_MAX + 0.20f;  // A  — software OC fault ceiling
const float OC_FAULT_CAP = 4.00f;  // A  — above this the INA226 clips and could never trip
float MAX_TEMP_FAULT     = 50.0;   // °C — T1 (NMOS) thermal fault
float MAX_TEMP2_FAULT    = 40.0;   // °C — T2 (battery) thermal fault
const float TAPER_I      = 0.020;  // A  — charge completion taper threshold

// --- CV regulation: hardware first, software PI as backup --------------------
// Board 2.0 senses the cell differentially (AD8226), so the CV error amp regulates
// the true cell voltage. In CV, DAC-A = CC ceiling and DAC-B = target; the analog
// loop does the taper and superviseHardwareCV() only watches. If v_batt stays more
// than CV_TAKEOVER_V above target with current flowing, the software PI below takes
// over for the rest of that step by driving DAC-A.
// Live tunables: 'Y' 1 = software PI as the primary loop, 0 = hardware CV (normal),
// 'K'=Kp, 'k'=Ki, 'B'=DAC-B backstop margin (V), 'y' 0|1 = per-tick PI debug print.
bool  cvUseSoftwarePI = false;
const float         CV_TAKEOVER_V    = 0.025f;  // sustained overshoot that hands over
const unsigned long CV_TAKEOVER_MS   = 1000;
const float         CHARGE_OV_V      = 0.100f;  // last resort: stop the run this far over
const unsigned long CHARGE_OV_MS     = 500;
//
// Self-trim of the CV setpoint. A DAC step is 1.2 mV, but the MCP4728's absolute
// error is 5 mV typ / 20 mV max offset plus up to 2 % gain, so the loop can hold a
// rock-steady voltage that is several mV off. The ADS1115 measures the same sense
// lines far more accurately, so once the loop has settled its average error is
// taken off DAC-B. Runs a few times per CV phase, then leaves the DAC alone: the
// analog loop always does the regulating.
bool  CV_TRIM_ENABLE = true;
const unsigned long CV_TRIM_SETTLE_MS = 3000;   // wait after entering CV / each trim
const unsigned long CV_TRIM_AVG_MS    = 2000;   // then average the error this long
const float         CV_TRIM_TOL_V     = 0.001f; // good enough: about one DAC step
const float         CV_TRIM_MAX_V     = 0.030f; // never correct by more than this
const int           CV_TRIM_MAX_ITER  = 4;
const float         CV_TRIM_TAPER     = 0.85f;  // "tapering" = below this x peak current
//
// Software PI tuning (backup loop):
// Proportional band = iMax/Kp. Keep it WIDE (small Kp) so buck ripple / a few mV
// of sense noise doesn't swing the commanded current across its whole range and
// collapse the output. Kp=1 gives a ~iMax-volt band; regulation accuracy comes
// from the integral. Discrete stability also wants Kp*R_series < 1 (R_series =
// whatever resistance sits between the cell and the differential sense taps).
float cvKp            = 1.35f;     // 'K' : A per V           (proportional gain)  PREVIOUSLY 1.0
float cvKi            = 0.5f;     // 'k' : A per (V*second)  (integral gain)
// Output slew-rate limit: the commanded current can't move faster than this, so
// the taper is gradual and a transient (entry overshoot or a noisy sample) can't
// collapse or spike the output in one tick. Well above the real (minutes-long)
// taper rate, so it only clips transients, never the legitimate taper.
float CV_SLEW_A_PER_S = 0.10f;
// CV termination debounce: the taper current must stay at/below cutoff AND the
// voltage must be in-band for a sustained hold before the step ends — so a
// momentary current dip can't latch "taper complete" the instant CV engages.
const unsigned long CV_TERM_HOLD_MS = 2000;     // sustained time below cutoff
const float         CV_TERM_V_BAND  = 0.030f;   // v_batt must be within this of Vlim
bool  cvDebug         = false;    // 'y' : stream per-tick CV loop internals
// DAC-B margin above the limit in pure-CC steps, and while the software PI is in
// control. Board 1.0 needed 350 mV to clear the ground bounce; with differential
// sensing it only has to clear the ADC-vs-DAC mismatch, so that a CC step can reach
// its voltage limit without the CV amp throttling it.
float CV_BACKSTOP_MARGIN = 0.050f;              // 'B'
const unsigned long CV_PI_PERIOD_MS    = 70;   // PI update cadence (indep. of log)

// --- Hardware discharge cutoff (DAC-D -> LM397 -> BSS138) --------------------
// The comparator trips at DAC-D and latches through D12/R78, which lifts its
// threshold to about D + (4.5 V - D)/3 (2.5 V -> 3.17 V, 3.0 V -> 3.50 V). Zero
// current with the cell below that level therefore means "latched"; above it the
// latch would have released, so it means open circuit.
const float         UV_SW_BACKUP_V   = 0.015f;  // software cutoff sits this far below
const float         UV_LATCH_FB_V    = 4.5f;    // +5VA minus the D12 drop
const unsigned long UV_BLANK_MS      = 1000;    // ignore zero current while starting
const unsigned long UV_CONFIRM_MS    = 100;     // INA226 averages over ~35 ms
const float         UV_EARLY_WARN_V  = 0.050f;  // report a trip this far above the limit

// --- Timing ---
const unsigned long REST_DURATION    = 300000;
const unsigned long NO_LOAD_TIMEOUT  = 4000;
const unsigned long STARTUP_GRACE_MS = 3000;
const unsigned long COOLDOWN_MS      = 5000;
const unsigned long FAN_RUNON_MS     = 5000;
const int           LOG_INTERVAL_MS  = 250;

// -----------------------------------------------------------------------------
// EIS hardware-handoff option:
//   0 (default) = open the G6S-2 during EIS so the battery is connected ONLY to
//                 the EIS board (matches the "cycler OR EIS" board description).
//   1           = keep the G6S-2 CLOSED during EIS so battery- stays tied to
//                 board GND, giving the AD5941 a shared ground reference. Use
//                 this if EIS readings look floating/noisy (this is what the
//                 old V3 combined firmware did). The cycler power paths are off
//                 either way, so no charge/discharge current can flow.
// -----------------------------------------------------------------------------
#define EIS_KEEP_MAIN_RELAY_CLOSED 0

// =============================================================================
// SECTION 4: STATE MACHINE
// =============================================================================

enum State {
  IDLE,
  CHARGING,     // CC and CV hardware-managed; software PI is the CV backup
  DISCHARGING,
  REST,
  EIS,          // Interactive EIS mode — loop() hands control to handleEIS()
  SEQ_EIS,      // One-shot interleaved EIS step inside a running sequence.
                // loop() hands control to runSequenceEIS(), which does the
                // hardware handoff, runs a blocking sweep, hands back, then
                // advances to the next protocol step. Distinct from EIS so the
                // sequence engine (inSequence, step index, loop-back) stays live.
  FAULT
};

State currentState       = IDLE;
State nextStateAfterRest  = IDLE;

// EIS sub-state (only meaningful while currentState == EIS).
// Renamed from V9's SystemState to avoid the `currentState` name clash.
enum EisState { EIS_IDLE, EIS_SWEEP, EIS_TEST };
EisState eisState = EIS_IDLE;

// =============================================================================
// SECTION 5: SYSTEM VARIABLES (cycler)
// =============================================================================

// Telemetry
float v_batt      = 0.0;
float i_charge    = 0.0;
float i_discharge = 0.0;
float temp_t1     = 0.0;
float temp_t2     = 0.0;
float i_dis_ads   = 0.0;   // discharge current from the 100 mOhm shunt (secondary)
float v_in        = 0.0;   // board input after the eFuse

// Input power
bool          vinLockoutEnable = true;    // 'U' 0|1
bool          vinOk            = false;   // debounced, with hysteresis
bool          analogReady      = false;   // 5 V ICs + AD5941 initialised
unsigned long vinChangeSince   = 0;
unsigned long vinLostSince     = 0;
unsigned long lastBringUpTry   = 0;
unsigned long lastNoVinMsg     = 0;
unsigned long lastAuxTime      = 0;

// Timing
unsigned long restStartTime = 0;
unsigned long lastStopTime  = 0;
unsigned long lastLogTime   = 0;
unsigned long fanStopTime   = 0;
bool          fanRunOn      = false;

// Watchdog
bool          noLoadTimerActive = false;
unsigned long noLoadStartTime   = 0;
unsigned long startupGraceEnd   = 0;

int           loopDelay      = LOG_INTERVAL_MS;

// --- Software CV PI runtime state (only meaningful while CHARGING) ---
bool          cvActive     = false;  // PI engaged for the current charge context
bool          cvRegulating = false;  // true once the voltage loop (not CC) is in
                                      // control; gates the no-load watchdog so a
                                      // legitimately low CV taper current is not
                                      // mistaken for an open circuit
float         cvTargetV    = 0.0f;   // active regulation target (V)
float         cvIMax       = 0.0f;   // output clamp high = this context's CC ceiling
float         cvIntegral   = 0.0f;   // PI integral accumulator (A)
float         cvLastOut     = 0.0f;   // last commanded current (A), for slew limit
unsigned long cvLastUpdate  = 0;      // last PI tick (millis)
unsigned long cvBelowCutoffSince = 0; // when taper first went below cutoff (0 = not)

// --- Hardware CV supervision ---
bool          cvHardware     = false;  // analog CV loop engaged for this context
unsigned long cvOverSince    = 0;      // v_batt above target + CV_TAKEOVER_V since
float         cvTrimV        = 0.0f;   // learned DAC-B correction (V), kept in NVS
bool          cvTrimDone     = false;  // finished for this CV phase
int           cvTrimIter     = 0;
unsigned long cvInBandSince  = 0;
float         cvIPeak        = 0.0f;   // highest measured current in this CV context
float         cvErrSum       = 0.0f;
int           cvErrN         = 0;
float         chargeVlim     = 0.0f;   // voltage limit of the current charge context
unsigned long chargeOvSince  = 0;

// --- Active discharge ---
float         disCmdI        = 0.0f;
float         disVlim        = 0.0f;
unsigned long disArmTime     = 0;
unsigned long disZeroSince   = 0;
float         disLoadedVmin  = 99.0f;  // lowest v_batt seen with current flowing
float         chCCalOffsetV  = 0.0f;   // learned DAC-C correction (V)
float         disCalForI     = 0.0f;   // ...and the target current it was learned at
bool          disCalPending  = false;
unsigned long disCalStart    = 0;
float         disCalSum      = 0.0f;
int           disCalN        = 0;

// =============================================================================
// SECTION 5B: SEQUENCE ENGINE (custom multi-step protocols)
// =============================================================================

enum StepType { STEP_CC_CHARGE, STEP_CV_CHARGE, STEP_CC_DISCHARGE, STEP_REST, STEP_EIS };

struct ProtocolStep {
  StepType      type;
  float         current_A;
  float         voltage_limit;
  float         current_cutoff;
  unsigned long duration_ms;
  unsigned long sample_ms;

  // --- STEP_EIS parameters (ignored by all cycler step types) ---
  // Populated by the 'E' serial command; left zero by the 'W' command so the
  // existing cycler protocol upload format stays byte-for-byte unchanged.
  int   eis_points;    // number of sweep points (clamped to MAX_POINTS)
  float eis_start_hz;  // sweep start frequency
  float eis_stop_hz;   // sweep stop frequency
};

const int MAX_STEPS = 20;
ProtocolStep protocolSteps[MAX_STEPS];
int  numSteps       = 0;
int  currentStepIdx = 0;

int   loopStartIdx     = -1;
int   loopEndIdx       = -1;
float loopGuardVoltage = 0.0f;
int   loopIteration    = 0;
const int MAX_LOOP_ITER     = 1000;  // absolute cap on passes (runaway guard)
const int LOOP_DEFAULT_ITER = 50;    // passes when the host sends no count (old hosts)
int   loopCount        = LOOP_DEFAULT_ITER;  // passes requested by the last 'L'

// ADS1115 bounded reads (see readTelemetry). 128 SPS default -> ~8 ms/conversion.
const unsigned long ADS_TIMEOUT_MS   = 50;
const uint8_t       ADS_FAULT_COUNT  = 3;    // consecutive failed reads -> FAULT
uint8_t             adsFailCount     = 0;
uint8_t             inaFailCount     = 0;    // same limit; INA226 is the primary current

// Set when the host sends 's' during an interleaved EIS step (SEQ_EIS).
bool seqEisAbort = false;

bool          inSequence    = false;
unsigned long stepStartTime = 0;

// =============================================================================
// SECTION 5C: EIS SUBSYSTEM — data types, config, globals, HAL
//             (reproduced from ESP_Test_V9; pins remapped, state renamed)
// =============================================================================

struct ComplexData {
  float real;
  float imag;
};

ComplexData stored_rcal   = {0, 0};
bool        rcal_measured = false;

// --- EIS configuration (from V9) ---
#define MAX_POINTS       200   // Absolute max memory allocation
#define SEQ_BUFFER_SIZE  512
#define FIFO_THRESHOLD   2
#define RCAL_OHMS        0.05f
#define AVERAGE_COUNT    10

// Dynamic parameters controlled by the EIS host
int   numPoints        = 50;
float currentStartFreq = 50000.0f;
float currentStopFreq  = 1.0f;

float       sweepFreqs[MAX_POINTS];
ComplexData sweep_rcal_data[MAX_POINTS];
unsigned long lastTestTime = 0;

// EIS warm-up: fire this many DFTs at eisWarmupHz and DISCARD them at the very
// start of every sweep (RCAL phase, on the shunt), to settle the AD5941 AFE's
// bias / reference / HSDAC state out of its first-DFT transient before the real
// measurement begins. Applied inside runSweepCore(), so BOTH the discrete and the
// interleaved sweep get it and stay byte-identical. Set eisWarmupCycles = 0 for
// the original no-warm-up behavior (useful for A/B comparison). This helps the
// first point or two only; it does NOT fix high-frequency inductive artifacts or
// low-frequency drift at the sweep edges, which are physical, not warm-up, effects.
int   eisWarmupCycles = 3;         // discarded warm-up DFTs per sweep (0 = off)
float eisWarmupHz     = 100.0f;    // warm-up frequency (Hz)

// Sequencer workspace — allocated in MCU RAM, written to AD5941 SRAM
static uint32_t seqBuffer[SEQ_BUFFER_SIZE];

// Track whether the measurement sequence has been compiled for current freq
static float    compiledFreq  = -1.0f;
static uint32_t meas_seq_addr = 0;
static uint32_t meas_seq_len  = 0;

// Interrupt flag set by ISR, cleared after ESP32 reads FIFO
volatile bool intFlag = false;

// --- AD5941 hardware abstraction layer (bound to the ADI driver) ---
extern "C" void AD5940_CsClr(void)  { digitalWrite(PIN_CS, LOW); }
extern "C" void AD5940_CsSet(void)  { digitalWrite(PIN_CS, HIGH); }
extern "C" void AD5940_RstClr(void) { digitalWrite(PIN_RST, LOW); }
extern "C" void AD5940_RstSet(void) { digitalWrite(PIN_RST, HIGH); }
extern "C" void AD5940_Delay10us(uint32_t time) { delayMicroseconds(time * 10); }

extern "C" void AD5940_ReadWriteNBytes(unsigned char *pSendBuffer,
                                       unsigned char *pRecvBuff,
                                       unsigned long  length) {
  SPI.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  for (unsigned long i = 0; i < length; i++) {
    unsigned char rx = SPI.transfer(pSendBuffer[i]);
    if (pRecvBuff) pRecvBuff[i] = rx;
  }
  SPI.endTransaction();
}

void IRAM_ATTR ad5941_isr() {
  intFlag = true;
}

// =============================================================================
// SECTION 6: FORWARD DECLARATIONS
// =============================================================================
// Cycler
void setDACLimits(float vA, float vB, float vC, float vD);
void shutdownSystem();
void startCharge();
void startDischarge();
void beginChargeCV(float targetV, float iMax);
void updateCVLoop();
void armCCAutoCal(float targetI);
void processCCAutoCal();
bool readPackCurrent(float &amps);
bool ina226Write(uint8_t reg, uint16_t val);
bool ina226Read(uint8_t reg, uint16_t &val);
void programChargeOCAlert();
bool chargeOCAlertTripped();
void beginHardwareCV(float targetV, float iMax);
void superviseHardwareCV();
void trimHardwareCV();
void restartCVTrim();
void loadCVTrim();
void saveCVTrim();
float cvDACVolts(float v);
float chargeVDACVolts();
void armDischarge(float amps, float vmin);
float dischargeDACVolts(float amps);
void armDischargeCal(float amps);
void processDischargeCal();
bool dischargeCutoffReached();
void closeChargePath();
void openChargePath();
void readVin();
void servicePower();
bool bringUpAnalog();
void printAux();
bool isNewFirmware();
void setStatusLeds(bool eis, bool dis, bool chg);
void ledPowerOnTrickle();
void ledNewFirmwareFlash();
void readTelemetry();
void checkSafety();
void processFanRunOn();
void printDataCSV();
void processSerialCommand(char cmd);
void printCapabilities();
float acceptWithinLimit(float req, float prev, float lo, float hi, const char* what);
const char* checkStepLimits(const ProtocolStep &s);
bool verifyAndConnectBattery(float maxV = -1.0f, bool connectAfter = true);
bool initINA226();
float readThermistor(int pin);
void startStep(int idx);
void advanceStep();
void finishSequence();
void checkSequenceGuard();
float computeSequenceMaxV();
void runSequenceEIS();
void runSweepCore(bool tagged, int stepIdx);
bool adsReadDiff(uint16_t mux, int16_t &out);
void eisDelay(unsigned long ms);
void teardownEISHardware();

// EIS
void     initAD5941();
uint32_t calcWaitClks(float freq);
void     setDSP_for_Frequency(float freq);
void     setFrequency(float freq, uint32_t amplitude = 800);  // default here only
ComplexData runDFT(float freq, uint32_t sync_state, uint32_t swmux_state);
void     compileMeasureSeq(float freq);
void     printImpedance(float freq, ComplexData bat, ComplexData rcal, bool tagged = false);
void     generateSweepFreqs();
void     startEIS();
void     teardownEIS();
void     handleEIS();

// =============================================================================
// SECTION 7: SETUP
// =============================================================================

// Charge DAC-A setpoint in volts for a target current, with live calibration.
// Defined here (below the ComplexData struct) so it isn't the file's first
// function definition — see the note in Section 2.
float chargeDACVolts(float i) {
  return i * CH_A_SCALE * CH_A_GAIN + chACalOffsetV;
}

// DAC-C setpoint in volts for a discharge current, with the learned correction.
float dischargeDACVolts(float amps) {
  if (amps <= 0.0f) return 0.0f;
  return max(0.0f, amps * CH_C_SCALE + chCCalOffsetV);
}

// DAC-B setpoint in volts for a cell voltage.
float cvDACVolts(float v) {
  return v + CH_B_OFFSET_V + cvTrimV;
}

// DAC-B value for the present charge context: the target itself in hardware CV,
// otherwise the limit plus the backstop margin.
float chargeVDACVolts() {
  return cvHardware ? cvDACVolts(cvTargetV)
                    : cvDACVolts(chargeVlim + CV_BACKSTOP_MARGIN);
}

// -----------------------------------------------------------------------------
// Status LEDs, top to bottom on the board: Charge, Discharge, EIS, Power.
// Power is hard-wired on, so the trickle climbs EIS -> Discharge -> Charge.
// -----------------------------------------------------------------------------
void setStatusLeds(bool eis, bool dis, bool chg) {
  digitalWrite(LED_EIS,       eis ? HIGH : LOW);
  digitalWrite(LED_DISCHARGE, dis ? HIGH : LOW);
  digitalWrite(LED_CHARGE,    chg ? HIGH : LOW);
}

void ledPowerOnTrickle() {
  const int T = 125;
  for (int pass = 0; pass < 3; pass++) {
    setStatusLeds(true,  false, false); delay(T);
    setStatusLeds(true,  true,  false); delay(T);
    setStatusLeds(true,  true,  true);  delay(2 * T);
    setStatusLeds(false, true,  true);  delay(T);
    setStatusLeds(false, false, true);  delay(T);
    setStatusLeds(false, false, false); delay(2 * T);
  }
}

void ledNewFirmwareFlash() {
  for (int i = 0; i < 3; i++) {
    setStatusLeds(true,  true,  true);  delay(600);
    setStatusLeds(false, false, false); delay(600);
  }
}

// True once per new build. The sketch cannot run while the ROM bootloader is
// writing flash, so the signal is given on the first boot afterwards: the build ID
// is compared with the one stored in NVS. Re-flashing an identical binary gives no
// signal unless the flash was erased (or a merged.bin written) first.
bool isNewFirmware() {
  Preferences prefs;
  if (!prefs.begin("bat_an", false)) return false;
  String id = String(FW_VERSION) + " " + __DATE__ + " " + __TIME__;
  bool isNew = (prefs.getString("build", "") != id);
  if (isNew) prefs.putString("build", id);
  prefs.end();
  return isNew;
}

// The CV trim belongs to this board's DAC, so it is kept in NVS across resets.
void loadCVTrim() {
  Preferences prefs;
  if (!prefs.begin("bat_an", true)) return;
  float t = prefs.getFloat("cvtrim", 0.0f);
  prefs.end();
  cvTrimV = (fabsf(t) <= CV_TRIM_MAX_V) ? t : 0.0f;   // also rejects NaN
}

void saveCVTrim() {
  Preferences prefs;
  if (!prefs.begin("bat_an", false)) return;
  if (fabsf(prefs.getFloat("cvtrim", 0.0f) - cvTrimV) > 0.0002f) {
    prefs.putFloat("cvtrim", cvTrimV);
  }
  prefs.end();
}

// -----------------------------------------------------------------------------
// Input power
// -----------------------------------------------------------------------------

// Reads the input voltage and updates vinOk (hysteresis + debounce).
void readVin() {
  uint32_t mv = 0;
  for (int i = 0; i < 8; i++) mv += analogReadMilliVolts(VIN_SENSE_PIN);
  v_in = (mv / 8.0f) / 1000.0f * VIN_DIV_RATIO * VIN_CAL;

  bool wantChange = vinOk ? (v_in < VIN_LOCKOUT_V) : (v_in >= VIN_RECOVER_V);
  if (!wantChange) { vinChangeSince = 0; return; }
  if (vinChangeSince == 0) vinChangeSince = millis();
  if (millis() - vinChangeSince < VIN_DEBOUNCE_MS) return;
  vinChangeSince = 0;
  vinOk = !vinOk;
  Serial.print(vinOk ? "MSG,[VIN] Input OK: " : "MSG,[VIN] Input low: ");
  Serial.print(v_in, 2); Serial.println(" V");
}

// Called every loop. Everything on the 5 V side (DAC, ADS1115, INA226, op-amps,
// AD5941 analog supply) runs from the 12 V input only, while the ESP32 also runs
// from USB. So those parts can disappear and come back while the firmware is alive.
void servicePower() {
  readVin();
  unsigned long now = millis();

  if (analogReady) {
    if (!vinLockoutEnable || v_in >= VIN_LOST_V) { vinLostSince = 0; return; }
    if (vinLostSince == 0) vinLostSince = now;
    if (now - vinLostSince < 100 && adsFailCount == 0 && inaFailCount == 0) return;

    bool wasActive = (currentState != IDLE && currentState != FAULT);
    shutdownSystem();
    analogReady  = false;                 // no more I2C until re-initialised
    eisState     = EIS_IDLE;
    lastStopTime = now;
    loopDelay    = LOG_INTERVAL_MS;
    if (wasActive) {
      currentState = FAULT;
      Serial.print("MSG,!!! FAULT: 12 V input lost (");
      Serial.print(v_in, 2); Serial.println(" V) !!!");
    } else {
      Serial.println("MSG,[VIN] 12 V input lost. Analog section off.");
    }
    return;
  }

  if (vinOk || !vinLockoutEnable) {
    if (now - lastBringUpTry < 2000) return;
    lastBringUpTry = now;
    if (bringUpAnalog()) {
      analogReady  = true;
      vinLostSince = 0;
      adsFailCount = 0;
      inaFailCount = 0;
      Serial.print("MSG,[VIN] Analog section up. Input = ");
      Serial.print(v_in, 2); Serial.println(" V");
    }
  } else if (now - lastNoVinMsg >= 5000 || lastNoVinMsg == 0) {
    lastNoVinMsg = now;
    Serial.print("MSG,[VIN] No usable 12 V input (");
    Serial.print(v_in, 2);
    Serial.println(" V). Running on USB only: cycling and EIS unavailable.");
  }
}

// Initialise everything that lives on the 5 V rails. False = retry later.
bool bringUpAnalog() {
  if (!dac.begin(0x60)) {
    Serial.println("MSG,FATAL: MCP4728 DAC not found at 0x60!");
    return false;
  }
  if (!ads.begin(0x48)) {
    Serial.println("MSG,FATAL: ADS1115 not found!");
    return false;
  }
  if (!initINA226()) {
    Serial.println("MSG,FATAL: INA226 not found at 0x40!");
    return false;
  }

  // Zero the setpoints; Ch D at full scale holds the discharge op-amp clamped off.
  analogReady = true;                     // setDACLimits() is a no-op without it
  setDACLimits(0.0, 0.0, 0.0, DAC_VREF);
  analogReady = false;

  // AD5941 (EIS front-end). Isolated from the battery until the reed relay closes
  // and the MUX flips, so it is safe to bring up here.
  initAD5941();
  return true;
}

void setup() {
  // --- Drive every power/relay/fan output to its safe state FIRST. Before
  //     pinMode() these are floating inputs; previously they floated through the
  //     3 s CDC wait below (fan gate, relay drivers, buck enable). ---
  pinMode(BUCK_EN,       OUTPUT);  digitalWrite(BUCK_EN,       LOW);
  pinMode(BUCK_SWITCH,   OUTPUT);  digitalWrite(BUCK_SWITCH,   LOW);
  pinMode(MAIN_RELAY_EN, OUTPUT);  digitalWrite(MAIN_RELAY_EN, LOW);   // battery off cycler
  pinMode(REED_RELAY_EN, OUTPUT);  digitalWrite(REED_RELAY_EN, LOW);   // EIS force open
  pinMode(FAN_EN,        OUTPUT);  digitalWrite(FAN_EN,        LOW);
  pinMode(MUX_SEL,       OUTPUT);  digitalWrite(MUX_SEL,       LOW);   // sense -> ADS1115
  pinMode(LED_CHARGE,    OUTPUT);  digitalWrite(LED_CHARGE,    LOW);
  pinMode(LED_DISCHARGE, OUTPUT);  digitalWrite(LED_DISCHARGE, LOW);
  pinMode(LED_EIS,       OUTPUT);  digitalWrite(LED_EIS,       LOW);
  pinMode(DAC_LDAC,      OUTPUT);  digitalWrite(DAC_LDAC,      HIGH);  // idles HIGH; pulse LOW to latch

  analogSetPinAttenuation(VIN_SENSE_PIN, ADC_11db);   // ~3.1 V at the pin = 15.5 V in

  Serial.begin(115200);
  bool newFirmware = isNewFirmware();
  loadCVTrim();
  if (newFirmware) ledNewFirmwareFlash();   // first boot after a flash: 3 slow flashes
  ledPowerOnTrickle();                      // ~3 s; doubles as the USB CDC connect wait
  if (newFirmware) Serial.println("MSG,[BOOT] First boot of this firmware build.");

  // --- I2C (IO1 = SDA, IO2 = SCL) ---
  Wire.begin(1, 2);
  delay(100);

  // --- 5 V analog ICs + AD5941: only if the 12 V input is present. Otherwise
  //     loop() -> servicePower() brings them up when it appears. ---
  for (int i = 0; i < 8; i++) { readVin(); delay(40); }
  lastBringUpTry = millis() - 2000;
  servicePower();

  Serial.print  ("MSG,=== BATTERY CYCLER + EIS  ");
  Serial.print  (FW_VERSION);
  Serial.print  ("  (board ");  Serial.print(BOARD_REV);
  Serial.print  (" ");          Serial.print(BOARD_NAME);
  Serial.print  (")");
  Serial.println(" READY ===");
  printCapabilities();   // FWVER + LIMITS (machine-parseable; also re-emitted on '?')
  Serial.println("HEADER,time_ms,state,v_batt,i_charge,i_discharge,temp_t1,temp_t2,step_idx,loop_iter");
}

// =============================================================================
// SECTION 8: MAIN LOOP
// =============================================================================

void loop() {

  // --- Input power: VIN monitor, analog bring-up / loss handling ---
  servicePower();

  // --- EIS mode short-circuit ---------------------------------------------
  // While in EIS mode, hand the entire loop to handleEIS(). This keeps the
  // cycler's I2C telemetry off the (now EIS-routed) sense MUX and keeps the
  // cycler's DATA logging out of the EIS host's serial stream. Placed BEFORE
  // readTelemetry so v_batt is never read while the MUX points at the EIS board.
  if (currentState == EIS) {
    handleEIS();
    return;
  }

  // --- Interleaved sequence-EIS short-circuit -----------------------------
  // A STEP_EIS protocol step parks the machine in SEQ_EIS. Handle it here,
  // BEFORE readTelemetry(), for the same reason as EIS above: v_batt must not
  // be sampled while the sense MUX is routed to the EIS board. runSequenceEIS()
  // runs the whole blocking sweep and then advances the sequence itself.
  if (currentState == SEQ_EIS) {
    runSequenceEIS();
    return;
  }

  // A. Poll all sensors
  readTelemetry();

  // B. Safety watchdogs (always runs, even in IDLE)
  checkSafety();

  // B2. Sequence loop-guard — continuous Vmin check across ALL step types
  checkSequenceGuard();

  // C. Non-blocking fan run-on timer
  processFanRunOn();

  // D. Serial command parser (single-char cycler protocol)
  if (Serial.available() > 0) {
    char cmd = Serial.read();
    processSerialCommand(cmd);
  }

  // E. State machine
  switch (currentState) {

    case IDLE:
      break;

    // -------------------------------------------------------------------------
    case CHARGING: {
      // CV context (standalone charge or a STEP_CV_CHARGE step): the analog loop
      // regulates and is supervised here; the software PI runs only as the backup.
      if (cvActive)        updateCVLoop();
      else if (cvHardware) superviseHardwareCV();

      // One-shot CC offset trim. No-op unless armed by a pure-CC segment; fires
      // once after the settle window, updates chACalOffsetV, then disarms.
      processCCAutoCal();

      if (inSequence) {
        ProtocolStep &s = protocolSteps[currentStepIdx];
        bool durationDone = (s.duration_ms > 0) &&
                             (millis() - stepStartTime >= s.duration_ms);
        bool termDone = false;
        if (s.type == STEP_CC_CHARGE) {
          termDone = (s.voltage_limit > 0) && (v_batt >= s.voltage_limit);
        } else { // STEP_CV_CHARGE
          // Terminate only after the taper current has stayed at/below cutoff AND
          // the voltage has been in-band for CV_TERM_HOLD_MS. Debouncing this way
          // means a momentary current dip at the CC->CV handoff can't latch the
          // step. (No i_charge>0 guard, so a sub-5mA cutoff still completes.)
          bool tapered = (millis() >= startupGraceEnd) &&
                         (s.current_cutoff > 0) &&
                         (v_batt >= s.voltage_limit - CV_TERM_V_BAND) &&
                         (i_charge <= s.current_cutoff);
          if (tapered) {
            if (cvBelowCutoffSince == 0) cvBelowCutoffSince = millis();
            termDone = (millis() - cvBelowCutoffSince >= CV_TERM_HOLD_MS);
          } else {
            cvBelowCutoffSince = 0;   // reset debounce if it pops back up
          }
        }
        if (durationDone || termDone) advanceStep();
      } else {
        if (i_charge > 0.005 && i_charge <= TAPER_I && v_batt >= (MAX_CHARGE_V - 0.050)) {
          Serial.println("MSG,[STATE] Charge Complete (taper). Entering REST.");
          shutdownSystem();
          currentState       = REST;
          nextStateAfterRest = DISCHARGING;
          restStartTime      = millis();
        }
      }
      break;
    }

    // -------------------------------------------------------------------------
    case DISCHARGING: {
      processDischargeCal();   // one-shot setpoint correction
      if (inSequence) {
        ProtocolStep &s = protocolSteps[currentStepIdx];
        bool durationDone = (s.duration_ms > 0) &&
                             (millis() - stepStartTime >= s.duration_ms);
        bool voltageDone  = dischargeCutoffReached();
        // The hardware can cut off before v_batt is ever sampled at the loop guard.
        // If the guard is at or above this cutoff, reaching the cutoff = guard hit.
        bool inLoop = loopStartIdx >= 0 && currentStepIdx >= loopStartIdx &&
                      currentStepIdx <= loopEndIdx;
        if (voltageDone && inLoop && loopGuardVoltage >= disVlim - 1e-4f) {
          Serial.print("MSG,[SEQ] Loop guard Vmin (");
          Serial.print(loopGuardVoltage, 3);
          Serial.println("V) reached by the discharge cutoff.");
          finishSequence();
        }
        else if (durationDone || voltageDone) advanceStep();
      } else {
        if (dischargeCutoffReached()) {
          Serial.println("MSG,[STATE] Discharge cutoff voltage reached. Entering REST.");
          shutdownSystem();
          currentState       = REST;
          nextStateAfterRest = CHARGING;
          restStartTime      = millis();
        }
      }
      break;
    }

    // -------------------------------------------------------------------------
    case REST: {
      if (inSequence) {
        ProtocolStep &s = protocolSteps[currentStepIdx];
        if (s.duration_ms > 0 && millis() - stepStartTime >= s.duration_ms) {
          advanceStep();
        }
      } else {
        if (millis() - restStartTime >= REST_DURATION) {
          if (nextStateAfterRest == CHARGING)         startCharge();
          else if (nextStateAfterRest == DISCHARGING) startDischarge();
        }
      }
      break;
    }

    // -------------------------------------------------------------------------
    case EIS:
    case SEQ_EIS:
      // Unreachable: both are handled by early returns at the top of loop().
      break;

    case FAULT:
      // Latched. Only 's'/'x' clears it.
      break;
  }

  // F. Timed CSV logging (sequence steps use their own faster per-step loopDelay)
  if (millis() - lastLogTime >= (unsigned long)loopDelay) {
    lastLogTime = millis();
    printDataCSV();
  }
  if (millis() - lastAuxTime >= 1000) {
    lastAuxTime = millis();
    printAux();
  }
}

// =============================================================================
// SECTION 9: SERIAL COMMAND PARSER (cycler, single-char)
// =============================================================================

// Reject-and-warn if a requested setpoint is outside [lo,hi]. Returns the SAFE
// value to store: the request if in range, else the unchanged previous value.
// Used by the live 'I'/'D'/'V'/'v' setters so a mistyped manual setpoint can't
// push the board past the envelope.
float acceptWithinLimit(float req, float prev, float lo, float hi, const char* what) {
  if (req > hi + 1e-4f || req < lo - 1e-4f) {
    Serial.print("MSG,REJECTED "); Serial.print(what);
    Serial.print(" ");           Serial.print(req, 3);
    Serial.print(" (limit ");    Serial.print(lo, 3);
    Serial.print("..");          Serial.print(hi, 3);
    Serial.println("); keeping previous value.");
    return prev;
  }
  return req;
}

// Returns nullptr if the step is within the safety envelope, else a reason
// string. REST / EIS steps carry no current or voltage and always pass.
const char* checkStepLimits(const ProtocolStep &s) {
  switch (s.type) {
    case STEP_CC_CHARGE:
    case STEP_CV_CHARGE:
      if (s.current_A     > LIM_I_CHARGE_MAX + 1e-4f) return "charge current over LIM_I_CHARGE_MAX";
      if (s.voltage_limit > LIM_V_MAX        + 1e-4f) return "charge voltage over LIM_V_MAX";
      if (s.voltage_limit < LIM_V_MIN        - 1e-4f) return "charge voltage under LIM_V_MIN";
      break;
    case STEP_CC_DISCHARGE:
      if (s.current_A     > LIM_I_DISCHARGE_MAX + 1e-4f) return "discharge current over LIM_I_DISCHARGE_MAX";
      if (s.voltage_limit < LIM_V_MIN           - 1e-4f) return "discharge cutoff under LIM_V_MIN";
      if (s.voltage_limit > LIM_V_MAX           + 1e-4f) return "discharge cutoff over LIM_V_MAX";
      break;
    default: break;
  }
  return nullptr;
}

// Emit the machine-parseable capability banners (version + safety envelope).
// Called at boot and on demand via '?' so a host that connects WITHOUT resetting
// the board (DTR/RTS held low) can still fetch the limits it must enforce.
void printCapabilities() {
  Serial.print("BOARD,"); Serial.print(BOARD_REV);
  Serial.print(",");      Serial.println(BOARD_NAME);
  Serial.print("FWVER,"); Serial.println(FW_VERSION);
  Serial.print("LIMITS,");
  Serial.print(LIM_I_CHARGE_MAX, 3);    Serial.print(",");
  Serial.print(LIM_I_DISCHARGE_MAX, 3); Serial.print(",");
  Serial.print(LIM_V_MAX, 3);           Serial.print(",");
  Serial.println(LIM_V_MIN, 3);
}

void processSerialCommand(char cmd) {

  // --- Parameter setters (always accepted, even mid-run) ---
  if (cmd == 'I') {
    float req = Serial.parseFloat();
    float acc = acceptWithinLimit(req, TARGET_CHARGE_I, 0.0f, LIM_I_CHARGE_MAX, "charge I");
    bool  applied = (acc == req);
    TARGET_CHARGE_I = acc;
    Serial.print("MSG,Set Charge I: "); Serial.println(TARGET_CHARGE_I, 3);
    // Manual setpoints act on manual runs only; a running sequence keeps its own.
    if (applied && currentState == CHARGING && !inSequence) {
      cvIMax = TARGET_CHARGE_I;
      if (cvActive) {                  // software CV owns DAC-A; move the ceiling
        Serial.println("MSG,CV current ceiling updated mid-charge.");
      } else {
        armCCAutoCal(TARGET_CHARGE_I);   // new operating point -> recalibrate
        setDACLimits(chargeDACVolts(TARGET_CHARGE_I), chargeVDACVolts(), 0.0, DAC_VREF);
        Serial.println("MSG,DAC A updated mid-charge.");
      }
    }
  }
  else if (cmd == 'D') {
    float req = Serial.parseFloat();
    float acc = acceptWithinLimit(req, TARGET_DISCHARGE_I, 0.0f, LIM_I_DISCHARGE_MAX, "discharge I");
    bool  applied = (acc == req);
    TARGET_DISCHARGE_I = acc;
    Serial.print("MSG,Set Discharge I: "); Serial.println(TARGET_DISCHARGE_I, 3);
    if (applied && currentState == DISCHARGING && !inSequence) {
      disCmdI = TARGET_DISCHARGE_I;
      armDischargeCal(disCmdI);        // new operating point -> recalibrate
      setDACLimits(0.0, 0.0, dischargeDACVolts(disCmdI), disVlim);
      Serial.println("MSG,DAC C updated mid-discharge.");
    }
  }
  else if (cmd == 'V') {
    float req = Serial.parseFloat();
    float acc = acceptWithinLimit(req, MAX_CHARGE_V, LIM_V_MIN, LIM_V_MAX, "max V");
    bool  applied = (acc == req);
    MAX_CHARGE_V = acc;
    Serial.print("MSG,Set Max V: "); Serial.println(MAX_CHARGE_V, 3);
    if (applied && currentState == CHARGING && !inSequence) {
      cvTargetV  = MAX_CHARGE_V;
      chargeVlim = MAX_CHARGE_V;
      if (!cvActive) {
        restartCVTrim();
        setDACLimits(chargeDACVolts(cvIMax), chargeVDACVolts(), 0.0, DAC_VREF);
      }
      Serial.println("MSG,CV target updated mid-charge.");
    }
  }
  else if (cmd == 'v') {
    MIN_DISCHARGE_V = acceptWithinLimit(Serial.parseFloat(), MIN_DISCHARGE_V, LIM_V_MIN, LIM_V_MAX, "min V");
    Serial.print("MSG,Set Min V: "); Serial.println(MIN_DISCHARGE_V, 3);
    if (currentState == DISCHARGING && !inSequence) {
      disVlim = MIN_DISCHARGE_V;       // the hardware cutoff follows
      setDACLimits(0.0, 0.0, dischargeDACVolts(disCmdI), disVlim);
    }
  }
  else if (cmd == 'F') { MAX_CURRENT_FAULT  = min(Serial.parseFloat(), OC_FAULT_CAP); if (analogReady) programChargeOCAlert(); Serial.print("MSG,Set Fault I: ");     Serial.println(MAX_CURRENT_FAULT,  3); }
  else if (cmd == 'T') { MAX_TEMP_FAULT     = Serial.parseFloat(); Serial.print("MSG,Set T1 Fault: ");    Serial.println(MAX_TEMP_FAULT,     1); }
  else if (cmd == 't') { MAX_TEMP2_FAULT    = Serial.parseFloat(); Serial.print("MSG,Set T2 Fault: ");    Serial.println(MAX_TEMP2_FAULT,    1); }

  // --- Software CV PI tuning (live) ---
  else if (cmd == 'K') { cvKp = Serial.parseFloat(); Serial.print("MSG,Set CV Kp: "); Serial.println(cvKp, 4); }
  else if (cmd == 'k') { cvKi = Serial.parseFloat(); Serial.print("MSG,Set CV Ki: "); Serial.println(cvKi, 4); }
  else if (cmd == 'B') { CV_BACKSTOP_MARGIN = Serial.parseFloat(); Serial.print("MSG,Set CV backstop margin (V): "); Serial.println(CV_BACKSTOP_MARGIN, 3); }
  else if (cmd == 'y') { cvDebug = (Serial.parseInt() != 0); Serial.print("MSG,CV debug stream: "); Serial.println(cvDebug ? "ON" : "OFF"); }
  // Forget the learned CV trim (it is re-learned in the next CV phase).
  else if (cmd == 'Z') {
    cvTrimV = 0.0f;
    saveCVTrim();
    restartCVTrim();
    Serial.println("MSG,CV trim cleared.");
  }
  // Input-voltage lockout: 0 = monitor only (use if the divider itself is suspect).
  else if (cmd == 'U') {
    vinLockoutEnable = (Serial.parseInt() != 0);
    Serial.print("MSG,Input-voltage lockout: "); Serial.println(vinLockoutEnable ? "ON" : "OFF");
  }
  else if (cmd == 'Y') {
    int en = (int)Serial.parseInt();
    cvUseSoftwarePI = (en != 0);
    Serial.print("MSG,Primary CV loop: "); Serial.println(cvUseSoftwarePI ? "software PI" : "hardware");
    // If toggled mid-charge, hand DAC control over cleanly either direction.
    if (currentState == CHARGING) {
      float vlim = inSequence ? protocolSteps[currentStepIdx].voltage_limit : MAX_CHARGE_V;
      float icc  = inSequence ? protocolSteps[currentStepIdx].current_A     : TARGET_CHARGE_I;
      bool  cvStep = !inSequence || protocolSteps[currentStepIdx].type == STEP_CV_CHARGE;
      if (cvStep) {                    // a pure-CC step is the same either way
        if (cvUseSoftwarePI) beginChargeCV(vlim, icc);
        else                 beginHardwareCV(vlim, icc);
      }
    }
  }

  // --- Sequence buffer editing (only when a sequence is not running) ---
  else if (cmd == 'C') {
    if (inSequence) {
      Serial.println("MSG,Cannot clear: sequence running. Send 's' first.");
    } else {
      numSteps       = 0;
      currentStepIdx = 0;
      loopStartIdx   = -1;
      loopEndIdx     = -1;
      loopIteration  = 0;
      loopCount      = LOOP_DEFAULT_ITER;
      Serial.println("MSG,Sequence buffer cleared.");
    }
  }
  else if (cmd == 'W') {
    if (inSequence) {
      Serial.println("MSG,Cannot edit: sequence running.");
    } else if (numSteps >= MAX_STEPS) {
      Serial.println("MSG,ERROR: step buffer full.");
    } else {
      ProtocolStep &s = protocolSteps[numSteps];
      s.type           = (StepType)(int)Serial.parseFloat();
      s.current_A      = Serial.parseFloat();
      s.voltage_limit  = Serial.parseFloat();
      s.current_cutoff = Serial.parseFloat();
      s.duration_ms    = (unsigned long)Serial.parseFloat();
      s.sample_ms      = (unsigned long)Serial.parseFloat();
      s.eis_points     = 0;      // cycler step: EIS params unused
      s.eis_start_hz   = 0.0f;
      s.eis_stop_hz    = 0.0f;
      // Safety envelope: reject (do NOT store) an out-of-range step so a bad
      // protocol fails loudly here rather than silently running a different
      // test. numSteps is left untouched, so the step is simply discarded.
      const char *viol = checkStepLimits(s);
      if (viol) {
        Serial.print("MSG,REJECTED step "); Serial.print(numSteps);
        Serial.print(" (type="); Serial.print((int)s.type);
        Serial.print(" I="); Serial.print(s.current_A, 3);
        Serial.print(" V="); Serial.print(s.voltage_limit, 3);
        Serial.print("): "); Serial.println(viol);
      } else {
        Serial.print("MSG,Step "); Serial.print(numSteps);
        Serial.print(" added. type="); Serial.print((int)s.type);
        Serial.print(" I="); Serial.print(s.current_A, 3);
        Serial.print(" Vlim="); Serial.print(s.voltage_limit, 3);
        Serial.print(" Icut="); Serial.print(s.current_cutoff, 4);
        Serial.print(" dur="); Serial.print(s.duration_ms);
        Serial.print(" samp="); Serial.println(s.sample_ms);
        numSteps++;
      }
    }
  }
  // Append an EIS sweep step:  E <points> <startHz> <stopHz>
  // Kept separate from 'W' so the cycler step format is untouched; the EIS
  // parameters (points/start/stop) don't map onto the cycler numeric fields.
  else if (cmd == 'E') {
    if (inSequence) {
      Serial.println("MSG,Cannot edit: sequence running.");
    } else if (numSteps >= MAX_STEPS) {
      Serial.println("MSG,ERROR: step buffer full.");
    } else {
      ProtocolStep &s = protocolSteps[numSteps];
      s.type         = STEP_EIS;
      s.eis_points   = (int)Serial.parseFloat();
      s.eis_start_hz = Serial.parseFloat();
      s.eis_stop_hz  = Serial.parseFloat();
      if (s.eis_points > MAX_POINTS) s.eis_points = MAX_POINTS;
      if (s.eis_points < 1)          s.eis_points = 1;
      // Zero the cycler fields so a stale value can never drive the DAC/relays.
      s.current_A = 0.0f; s.voltage_limit = 0.0f; s.current_cutoff = 0.0f;
      s.duration_ms = 0;  s.sample_ms = 0;
      Serial.print("MSG,Step "); Serial.print(numSteps);
      Serial.print(" added. type=EIS points="); Serial.print(s.eis_points);
      Serial.print(" start="); Serial.print(s.eis_start_hz, 1);
      Serial.print("Hz stop="); Serial.print(s.eis_stop_hz, 1);
      Serial.println("Hz");
      numSteps++;
    }
  }
  else if (cmd == 'L') {
    if (inSequence) {
      Serial.println("MSG,Cannot edit: sequence running.");
    } else {
      loopStartIdx     = (int)Serial.parseFloat();
      loopEndIdx       = (int)Serial.parseFloat();
      loopGuardVoltage = Serial.parseFloat();
      // Optional 4th field = number of passes. Absent (old host) -> parseFloat
      // times out and returns 0 -> LOOP_DEFAULT_ITER, the pre-1.1 behaviour.
      int n = (int)Serial.parseFloat();
      loopCount = (n > 0) ? min(n, MAX_LOOP_ITER) : LOOP_DEFAULT_ITER;
      Serial.print("MSG,Loop set: steps "); Serial.print(loopStartIdx);
      Serial.print("-"); Serial.print(loopEndIdx);
      Serial.print(", guard V="); Serial.print(loopGuardVoltage, 3);
      Serial.print(", count=");   Serial.println(loopCount);   // host checks for "count="
    }
  }

  // --- Capability query (always accepted): re-emit version + safety envelope.
  //     Lets a host that connected without resetting the board fetch the limits.
  else if (cmd == '?') {
    printCapabilities();
  }

  // --- Emergency stop (always accepted) ---
  else if (cmd == 's') {
    Serial.println("MSG,*** MANUAL STOP ***");
    shutdownSystem();
    currentState = IDLE;
    lastStopTime = millis();
    loopDelay    = LOG_INTERVAL_MS;
    Serial.println("MSG,IDLE. Cooldown active.");
  }

  // --- Clear fault latch ---
  else if (cmd == 'x') {
    if (currentState == FAULT) {
      currentState = IDLE;
      lastStopTime = millis();
      Serial.println("MSG,Fault cleared. System IDLE.");
    } else {
      Serial.println("MSG,Not in FAULT state.");
    }
  }

  // --- Execution commands (only from IDLE, after cooldown) ---
  else if (currentState == IDLE) {
    if (millis() - lastStopTime < COOLDOWN_MS) {
      Serial.println("MSG,[WAIT] Hardware de-energizing...");
      return;
    }
    bool isStart = (cmd == 'a' || cmd == 'c' || cmd == 'd' || cmd == 'e' || cmd == 'G');
    if (isStart && (!analogReady || (vinLockoutEnable && !vinOk))) {
      Serial.print("MSG,[VIN] Start aborted: input is ");
      Serial.print(v_in, 2); Serial.print(" V, needs ");
      Serial.print(VIN_RECOVER_V, 1); Serial.println(" V.");
      return;
    }
    if (cmd == 'a') {
      Serial.println("MSG,[AUTO] Starting cycle...");
      if (v_batt > 3.00) startDischarge();
      else               startCharge();
    }
    else if (cmd == 'c') {
      Serial.println("MSG,[MANUAL] Starting charge...");
      startCharge();
    }
    else if (cmd == 'd') {
      Serial.println("MSG,[MANUAL] Starting discharge...");
      startDischarge();
    }
    else if (cmd == 'e') {
      Serial.println("MSG,[MANUAL] Entering EIS mode...");
      startEIS();
    }
    else if (cmd == 'G') {
      if (numSteps == 0) {
        Serial.println("MSG,ERROR: no steps loaded. Send 'W' commands first.");
      } else {
        Serial.print("MSG,[SEQ] Starting sequence — ");
        Serial.print(numSteps);
        Serial.println(" steps loaded.");
        inSequence    = true;
        loopIteration = 0;
        startStep(0);
      }
    }
  }
}

// =============================================================================
// SECTION 10: STATE TRANSITION FUNCTIONS (cycler)
// =============================================================================

// Verify the cell BEFORE committing the cycler force path.
//
// The battery- terminal is now permanently soldered to board GND, so the cell
// is no longer floating and the ADS1115 can read v_batt with the G6S-2 (main
// relay) OPEN. We therefore run the voltage check with the relay open: the
// battery+ force line stays disconnected from the cycler until AFTER the cell
// has been validated. A reversed cell reads <1.0V on the differential ADS
// channel and aborts here, before the + force path is ever connected — this is
// the reverse-polarity protection improvement.
//
//   connectAfter == true  (default): on a good reading, close the G6S-2 so the
//                                     force path is live for charge/discharge.
//   connectAfter == false          : leave the G6S-2 OPEN after the check (used
//                                     by EIS, which forces through the reed
//                                     relay, not the cycler force path).
bool verifyAndConnectBattery(float maxV, bool connectAfter) {
  if (maxV < 0.0f) maxV = MAX_CHARGE_V + 0.200f;

  digitalWrite(MUX_SEL,       LOW);   // sense -> ADS1115
  digitalWrite(MAIN_RELAY_EN, LOW);   // G6S-2 OPEN: battery+ force line NOT connected
  delay(100);                         // let the sense MUX / ADS settle

  readTelemetry();

  if (adsFailCount > 0) {             // v_batt is stale — never connect on it
    Serial.println("MSG,ERROR: ADS1115 read failed during battery verify. Force path left open.");
    return false;
  }
  if (inaFailCount > 0) {             // no working current reading — never connect
    Serial.println("MSG,ERROR: INA226 read failed during battery verify. Force path left open.");
    return false;
  }
  if (v_batt < 1.00f) {
    Serial.print("MSG,ERROR: Battery not detected (");
    Serial.print(v_batt, 3);
    Serial.println("V < 1.0V). Force path left open.");
    return false;                     // relay already open — nothing to sever
  }
  if (v_batt > maxV) {
    Serial.print("MSG,ERROR: Battery over-voltage (");
    Serial.print(v_batt, 3);
    Serial.print("V, limit ");
    Serial.print(maxV, 3);
    Serial.println("V). Force path left open.");
    return false;                     // relay already open — nothing to sever
  }

  if (connectAfter) {
    digitalWrite(MAIN_RELAY_EN, HIGH);  // cell validated -> close G6S-2 force path
    delay(100);                         // mechanical settle before load/charge
    Serial.print("MSG,Battery verified & connected. V_batt = ");
  } else {
    Serial.print("MSG,Battery verified (force path left open). V_batt = ");
  }
  Serial.println(v_batt, 3);
  return true;
}

void startCharge() {
  noLoadTimerActive = false;
  cvActive = false; cvHardware = false; cvRegulating = false;
  ccAutoCalPending = false;

  // --- Verify cell BEFORE arming the DACs. ---
  // The CV op-amp (DAC-B) feeds the buck FB network, and even with BUCK_EN LOW
  // the op-amp output couples a parasitic voltage onto the buck output node
  // through the FB divider. If the DACs are armed first, verifyAndConnectBattery
  // reads that coupled voltage instead of the true cell OCV (or the -0.4V float
  // with no cell). Reading with the DACs still zeroed (from the previous
  // shutdownSystem or boot) gives the clean pre-buck measurement.
  if (!verifyAndConnectBattery()) {
    return;
  }

  // Cell validated and relay closed — now arm the charge DACs and enable buck.
  chargeVlim = MAX_CHARGE_V;
  if (cvUseSoftwarePI) {
    setDACLimits(chargeDACVolts(TARGET_CHARGE_I), chargeVDACVolts(), 0.0, DAC_VREF);
  } else {
    beginHardwareCV(MAX_CHARGE_V, TARGET_CHARGE_I);   // DAC-A = CC, DAC-B = CV
  }

  closeChargePath();
  digitalWrite(LED_CHARGE,  HIGH);

  startupGraceEnd = millis() + STARTUP_GRACE_MS;
  currentState = CHARGING;

  // Software PI as the primary loop ('Y 1'): engage it once the buck is live, so
  // its first tick sees a real v_batt.
  if (cvUseSoftwarePI) beginChargeCV(MAX_CHARGE_V, TARGET_CHARGE_I);

  Serial.println("MSG,Charging started.");
}

void startDischarge() {
  noLoadTimerActive = false;
  cvActive = false; cvHardware = false; cvRegulating = false;

  // DAC-D is still at full scale here, so the load is clamped off while the relay
  // closes. The setpoints go on afterwards, in the order armDischarge() needs.
  if (!verifyAndConnectBattery()) return;

  digitalWrite(FAN_EN,        HIGH);
  digitalWrite(LED_DISCHARGE, HIGH);
  armDischarge(TARGET_DISCHARGE_I, MIN_DISCHARGE_V);

  startupGraceEnd = millis() + STARTUP_GRACE_MS;
  currentState = DISCHARGING;
  Serial.println("MSG,Discharge started.");
}

// Charge path switching order: buck up before the PMOS pair closes, PMOS pair open
// before the buck stops or the setpoints drop.
void closeChargePath() {
  chargeOvSince = 0;
  digitalWrite(BUCK_EN,     HIGH);
  delay(20);
  uint16_t dummy;
  ina226Read(INA226_REG_MASK, dummy);     // clear a stale over-current latch
  digitalWrite(BUCK_SWITCH, HIGH);
}

void openChargePath() {
  digitalWrite(BUCK_SWITCH, LOW);
  delay(5);
  digitalWrite(BUCK_EN,     LOW);
}

// -----------------------------------------------------------------------------
// Start a discharge with the hardware cutoff armed at vmin.
//
// While idle, DAC-D is at full scale and the comparator holds the BSS138 on. Its
// latch feedback then keeps the threshold well above vmin even after DAC-D drops,
// so writing vmin directly could leave the cutoff latched (3.0 V cutoff: any cell
// below ~3.5 V would never start). Pulling DAC-D to 0 first drops the threshold to
// ~1.5 V, which releases the latch for any cell that passed the 2.1 V floor.
// DAC-C stays at 0 until the cutoff is armed.
// -----------------------------------------------------------------------------
void armDischarge(float amps, float vmin) {
  setDACLimits(0.0, 0.0, 0.0, 0.0);                  // release the latch
  delay(10);                                         // R79/C69 sense filter = 1 ms
  setDACLimits(0.0, 0.0, 0.0, vmin);                 // arm the cutoff
  delay(5);
  armDischargeCal(amps);
  setDACLimits(0.0, 0.0, dischargeDACVolts(amps), vmin);   // then let current flow

  disCmdI       = amps;
  disVlim       = vmin;
  disArmTime    = millis();
  disZeroSince  = 0;
  disLoadedVmin = 99.0f;
}

// Start a correction for a discharge at `amps`. A correction learned at the same
// current is kept as the starting point, so repeated pulses and loop passes are on
// target from the first sample even if they are too short to calibrate. At another
// current it is dropped: part of the error scales with current, so it won't carry.
void armDischargeCal(float amps) {
  if (fabsf(amps - disCalForI) > 0.01f * amps) {
    chCCalOffsetV = 0.0f;
    disCalForI    = 0.0f;
  }
  disCalPending = DIS_CAL_ENABLE && amps >= CC_AUTOCAL_MIN_I;
  disCalStart   = millis();
  disCalSum     = 0.0f;
  disCalN       = 0;
}

// Called every loop while DISCHARGING. Non-blocking, so the cutoff checks keep
// running while it averages.
void processDischargeCal() {
  if (!disCalPending) return;
  unsigned long el = millis() - disCalStart;
  if (el < DIS_CAL_SETTLE_MS) return;
  disCalSum += i_discharge;
  disCalN++;
  if (el < DIS_CAL_SETTLE_MS + DIS_CAL_AVG_MS) return;
  disCalPending = false;

  float iMeas = disCalSum / disCalN;
  if (iMeas < 0.5f * disCmdI) return;      // cut off or no contact: not a cal error

  float errI  = iMeas - disCmdI;           // + = discharging too hard
  float limit = DIS_CAL_MAX_V + DIS_CAL_MAX_FRAC * disCmdI * CH_C_SCALE;
  chCCalOffsetV = constrain(chCCalOffsetV - errI * CH_C_SCALE, -limit, limit);
  disCalForI    = disCmdI;
  setDACLimits(0.0, 0.0, dischargeDACVolts(disCmdI), disVlim);

  Serial.print("MSG,[DCCAL] target=");  Serial.print(disCmdI, 3);
  Serial.print("A meas=");              Serial.print(iMeas, 4);
  Serial.print("A err=");               Serial.print(errI * 1000.0f, 1);
  Serial.print("mA offset=");           Serial.print(chCCalOffsetV * 1000.0f, 1);
  Serial.println("mV");
}

// True when the discharge has reached its cutoff, by either route:
//   hardware — the comparator latched: zero current, cell below the release level.
//   software — v_batt fell UV_SW_BACKUP_V below the limit with the load still on.
bool dischargeCutoffReached() {
  // "Load on at this moment" comes from the 100 mOhm shunt: it is sampled right
  // after v_batt, while the INA226 value is a ~35 ms average.
  bool flowing = i_dis_ads >= max(0.005f, 0.5f * disCmdI);
  if (flowing && v_batt < disLoadedVmin) disLoadedVmin = v_batt;

  if (v_batt <= disVlim - UV_SW_BACKUP_V) {
    Serial.print(flowing ? "MSG,[UV] Software backup cutoff at "
                         : "MSG,[UV] Hardware cutoff tripped. Cell resting at ");
    Serial.print(v_batt, 3);
    Serial.print(" V (limit ");  Serial.print(disVlim, 3);
    Serial.println(flowing ? " V). WARNING: hardware cutoff did not trip." : " V).");
    return true;
  }

  float releaseV = disVlim + (UV_LATCH_FB_V - disVlim) / 3.0f;
  bool  noCurrent = i_discharge < max(0.005f, 0.10f * disCmdI);
  if (millis() - disArmTime < UV_BLANK_MS || !noCurrent || v_batt >= releaseV) {
    disZeroSince = 0;
    return false;
  }
  if (disZeroSince == 0) disZeroSince = millis();
  if (millis() - disZeroSince < UV_CONFIRM_MS) return false;

  Serial.print("MSG,[UV] Hardware cutoff tripped (limit ");
  Serial.print(disVlim, 3);
  if (disLoadedVmin > 90.0f) {
    Serial.print(" V) before current was established");
  } else {
    Serial.print(" V). Lowest loaded reading ");
    Serial.print(disLoadedVmin, 3); Serial.print(" V");
    if (disLoadedVmin > disVlim + UV_EARLY_WARN_V) {
      Serial.print(" - EARLY; check the drop between the cell and the sense- line");
    }
  }
  Serial.print(", now ");
  Serial.print(v_batt, 3); Serial.println(" V.");
  return true;
}

// -----------------------------------------------------------------------------
// Hardware CV: hand voltage regulation to the analog loop. DAC-A = CC ceiling,
// DAC-B = target; whichever error amp asks for less output wins.
// -----------------------------------------------------------------------------
void beginHardwareCV(float targetV, float iMax) {
  cvActive      = false;
  cvHardware    = true;
  cvRegulating  = false;
  cvTargetV     = targetV;
  cvIMax        = iMax;
  chargeVlim    = targetV;
  cvOverSince   = 0;
  restartCVTrim();
  cvBelowCutoffSince = 0;
  // Trim the CC ceiling only if there is a CC phase ahead of the taper.
  if (v_batt < targetV - 2.0f * CV_TERM_V_BAND) armCCAutoCal(iMax);
  else                                          ccAutoCalPending = false;
  setDACLimits(chargeDACVolts(iMax), chargeVDACVolts(), 0.0, DAC_VREF);
  Serial.print("MSG,[CV] Hardware CV set. target=");
  Serial.print(targetV, 3); Serial.print("V  Imax=");
  Serial.print(iMax, 3);    Serial.println("A");
}

// Watches the analog CV loop and never touches the DAC while it behaves. Hands over
// to the software PI if v_batt stays above target with current still flowing.
void superviseHardwareCV() {
  unsigned long now = millis();
  // In band = low current is a normal taper, not an open circuit (no-load watchdog).
  cvRegulating = (v_batt >= cvTargetV - CV_TERM_V_BAND);

  if (v_batt > cvTargetV + CV_TAKEOVER_V && i_charge > 0.010f) {
    if (cvOverSince == 0) cvOverSince = now;
    if (now - cvOverSince >= CV_TAKEOVER_MS) {
      Serial.print("MSG,[CV] WARNING: hardware CV is letting the cell rise (");
      Serial.print(v_batt, 3); Serial.print(" V, target ");
      Serial.print(cvTargetV, 3); Serial.println(" V). Software PI taking over.");
      beginChargeCV(cvTargetV, cvIMax);
      return;
    }
  } else {
    cvOverSince = 0;
  }

  trimHardwareCV();
}

void restartCVTrim() {
  cvTrimDone    = false;
  cvTrimIter    = 0;
  cvInBandSince = 0;
  cvIPeak       = 0.0f;
}

// Settle -> average the error -> correct DAC-B -> repeat until within tolerance,
// then report once and stop until the next CV phase.
void trimHardwareCV() {
  if (cvTrimDone) return;
  unsigned long now = millis();

  // Only while the voltage loop sets the current. That is judged against the peak
  // MEASURED current, not the commanded ceiling: if the real CC current sits a bit
  // low, the last few mV of the CC climb would otherwise look like a CV error. A
  // correction can also send the loop back to CC for a while; this waits it out.
  if (ccAutoCalPending) { cvIPeak = 0.0f; cvInBandSince = 0; return; }
  if (i_charge > cvIPeak) cvIPeak = i_charge;
  if (!cvRegulating || i_charge >= CV_TRIM_TAPER * cvIPeak) { cvInBandSince = 0; return; }
  if (cvInBandSince == 0) {
    cvInBandSince = now;
    cvErrSum = 0.0f;
    cvErrN   = 0;
  }
  if (now - cvInBandSince < CV_TRIM_SETTLE_MS) return;
  cvErrSum += v_batt - cvTargetV;
  cvErrN++;
  if (now - cvInBandSince < CV_TRIM_SETTLE_MS + CV_TRIM_AVG_MS) return;

  float err  = cvErrSum / cvErrN;
  float next = constrain(cvTrimV - err, -CV_TRIM_MAX_V, CV_TRIM_MAX_V);
  bool  adjust = CV_TRIM_ENABLE && fabsf(err) > CV_TRIM_TOL_V &&
                 cvTrimIter < CV_TRIM_MAX_ITER && fabsf(next - cvTrimV) > 0.0001f;
  if (adjust) {
    cvTrimV = next;
    cvTrimIter++;
    cvInBandSince = 0;                   // settle and measure again
    setDACLimits(chargeDACVolts(cvIMax), chargeVDACVolts(), 0.0, DAC_VREF);
  } else {
    cvTrimDone = true;
    saveCVTrim();
  }

  Serial.print(adjust ? "MSG,[CV] Trimming. target=" : "MSG,[CV] Hardware CV regulating. target=");
  Serial.print(cvTargetV, 3);          Serial.print("V meas=");
  Serial.print(cvTargetV + err, 4);    Serial.print("V err=");
  Serial.print(err * 1000.0f, 1);      Serial.print("mV trim=");
  Serial.print(cvTrimV * 1000.0f, 1);  Serial.println("mV");
}

// -----------------------------------------------------------------------------
// Software CV: engage the PI voltage loop for the current charge context.
//   targetV = voltage to regulate the true differential v_batt to
//   iMax    = CC ceiling (the PI output clamps to [0, iMax])
// Resets the integrator, then does one immediate control write so there is no
// stale first tick. Must be called with the cell connected and the buck live.
// -----------------------------------------------------------------------------
void beginChargeCV(float targetV, float iMax) {
  cvHardware   = false;
  cvActive     = true;
  chargeVlim   = targetV;
  cvTargetV    = targetV;
  cvIMax       = iMax;
  // Bumpless transfer: seed the integrator with the current ALREADY FLOWING, so
  // the loop starts by HOLDING that current and tapers down from there. A CV step
  // entered right at Vlim has error ~= 0; with a zero integral the PI would then
  // command ~0 A and collapse the output on the very first tick (the classic
  // "CV drops to zero" at the CC->CV handoff). The correct initial hold current
  // is the CC current — i.e. whatever i_charge is right now. For standalone charge
  // from a low SoC, i_charge ~= 0 here, so this seeds ~0 and the integral builds
  // up as usual through the CC bulk phase. This is entirely on the CLEAN
  // differential v_batt, so it is immune to the CV op-amp's ground-bounce offset.
  cvIntegral   = constrain(i_charge, 0.0f, iMax);
  cvLastOut    = cvIntegral;            // slew limiter starts from the held current
  cvBelowCutoffSince = 0;               // clear the termination debounce
  cvRegulating = false;
  cvLastUpdate = millis() - CV_PI_PERIOD_MS;   // make the first update fire now
  updateCVLoop();                              // immediate control write (no stale tick)
  Serial.print("MSG,[CV] Software CV engaged. target=");
  Serial.print(cvTargetV, 3);   Serial.print("V  Imax=");
  Serial.print(cvIMax, 3);      Serial.print("A  seed_I=");
  Serial.print(cvIntegral, 3);  Serial.println("A");
}

// -----------------------------------------------------------------------------
// Software CV: one PI iteration. Self-gates to CV_PI_PERIOD_MS so it is safe to
// call every loop() tick. Cascaded outer voltage loop:
//   error = targetV - v_batt   ->   PI   ->   commanded charge current (DAC-A)
// with output clamped to [0, iMax] and conditional-integration anti-windup, so
// the integral cannot wind up across the (output-saturated) CC bulk phase.
// -----------------------------------------------------------------------------
void updateCVLoop() {
  if (!cvActive) return;

  unsigned long now = millis();
  float dt = (now - cvLastUpdate) / 1000.0f;         // seconds
  if (dt < (CV_PI_PERIOD_MS / 1000.0f) * 0.9f) return;   // not yet — hold cadence
  cvLastUpdate = now;
  if (dt > 2.0f) dt = 2.0f;                          // guard after any stall

  float error = cvTargetV - v_batt;                  // V   (+ = below target)
  float pTerm = cvKp * error;                        // A

  // Integrate, then form the raw PI output.
  cvIntegral += cvKi * error * dt;                   // A
  cvIntegral  = constrain(cvIntegral, 0.0f, cvIMax); // keep integral in range
  float out   = pTerm + cvIntegral;                  // A   (commanded current)

  // Output clamp to [0, iMax].
  out = constrain(out, 0.0f, cvIMax);

  // Slew-rate limit: cap how fast the command can move per tick. This is the key
  // guard against a single-tick collapse/spike — a transient overshoot or a noisy
  // v_batt sample can only nudge the current by CV_SLEW_A_PER_S*dt, not slam it to
  // a rail. The real taper is far slower than this cap, so it isn't affected.
  float maxStep = CV_SLEW_A_PER_S * dt;
  out = constrain(out, cvLastOut - maxStep, cvLastOut + maxStep);

  // Back-calculation anti-windup: pin the integral so pTerm+cvIntegral equals the
  // ACTUAL (clamped + slewed) output. This prevents windup against either the
  // output clamp or the slew limiter, so recovery is immediate and bump-free.
  cvIntegral = constrain(out - pTerm, 0.0f, cvIMax);

  cvLastOut    = out;
  // "Regulating" once the command has backed off the CC ceiling — used to gate
  // the no-load watchdog so a legitimately low taper current isn't a fault.
  cvRegulating = (out < cvIMax - 0.001f);

  // Actuate: DAC-A = commanded current; DAC-B op-amp clamp = target + margin,
  // i.e. only a hardware overvoltage backstop — the PI does the real CV work.
  setDACLimits(chargeDACVolts(out),
               chargeVDACVolts(), 0.0, DAC_VREF);

  if (cvDebug) {
    Serial.print("MSG,[CVDBG] v=");   Serial.print(v_batt, 4);
    Serial.print(" tgt=");            Serial.print(cvTargetV, 3);
    Serial.print(" err=");            Serial.print(error, 4);
    Serial.print(" p=");              Serial.print(pTerm, 4);
    Serial.print(" i=");              Serial.print(cvIntegral, 4);
    Serial.print(" out=");            Serial.print(out, 4);
    Serial.print(" reg=");            Serial.println(cvRegulating ? 1 : 0);
  }
}

// =============================================================================
// SECTION 10B: SEQUENCE ENGINE
// =============================================================================

void startStep(int idx) {
  ProtocolStep &s = protocolSteps[idx];
  currentStepIdx    = idx;
  loopDelay         = (s.sample_ms > 0) ? (int)s.sample_ms : LOG_INTERVAL_MS;
  noLoadTimerActive = false;
  cvActive = false; cvHardware = false;     // cleared here; re-engaged below for CV steps
  cvRegulating = false;
  cvBelowCutoffSince = 0;
  ccAutoCalPending   = false;               // re-armed below only for STEP_CC_CHARGE
  disCalPending      = false;               // re-armed by armDischarge()

  if (idx == 0) {
    // If the very first step is an EIS sweep, leave the G6S-2 OPEN after the
    // verify (EIS forces through the reed relay, not the cycler path). Any
    // cycler first-step gets the normal closed force path.
    bool eisFirst = (s.type == STEP_EIS);
    if (!verifyAndConnectBattery(computeSequenceMaxV() + 0.200f, !eisFirst)) {
      Serial.println("MSG,[SEQ] Aborted: battery verification failed.");
      finishSequence();
      return;
    }
  }

  switch (s.type) {
    case STEP_CC_CHARGE:
    case STEP_CV_CHARGE: {
      chargeVlim = s.voltage_limit;
      bool hwCV = (s.type == STEP_CV_CHARGE) && !cvUseSoftwarePI;
      if (hwCV) {
        beginHardwareCV(s.voltage_limit, s.current_A);   // DAC-B at the target
      } else {
        // Pure CC: ends when v_batt reaches voltage_limit, with DAC-B a margin above
        // it as the hardware backstop. Pure-CC steps also get a fresh offset trim.
        // (Software-PI CV steps start here too; beginChargeCV() takes over below.)
        if (s.type == STEP_CC_CHARGE) armCCAutoCal(s.current_A);
        setDACLimits(chargeDACVolts(s.current_A), chargeVDACVolts(), 0.0, DAC_VREF);
      }
      closeChargePath();
      digitalWrite(LED_CHARGE,    HIGH);
      digitalWrite(LED_DISCHARGE, LOW);
      digitalWrite(FAN_EN,        LOW);
      currentState = CHARGING;
      if (s.type == STEP_CV_CHARGE && s.current_A <= 0.0f) {
        // current_A is the CC ceiling in CV. 0 means the host never filled it in;
        // say so instead of silently charging at 0 A.
        Serial.println("MSG,[SEQ] WARNING: CV_CHARGE step has 0 A ceiling (current_A<=0). "
                       "No current will flow.");
      } else if (s.type == STEP_CV_CHARGE && !hwCV) {
        beginChargeCV(s.voltage_limit, s.current_A);
      }
      break;
    }

    case STEP_CC_DISCHARGE:
      openChargePath();                      // charge side off before the load goes on
      digitalWrite(LED_CHARGE,    LOW);
      digitalWrite(LED_DISCHARGE, HIGH);
      digitalWrite(FAN_EN,        HIGH);
      armDischarge(s.current_A, s.voltage_limit);
      currentState = DISCHARGING;
      break;

    case STEP_REST:
      openChargePath();
      setDACLimits(0.0, 0.0, 0.0, DAC_VREF);
      digitalWrite(LED_CHARGE,    LOW);
      digitalWrite(LED_DISCHARGE, LOW);
      digitalWrite(FAN_EN,        LOW);
      currentState = REST;
      break;

    case STEP_EIS:
      // Don't energize anything. Park in SEQ_EIS; the top of loop() calls
      // runSequenceEIS() on the next tick, which reads V_before, performs the
      // hardware handoff, runs the blocking sweep, hands back, reads V_after,
      // and advances the sequence. All cycler drive is forced off here so the
      // front-end is quiet during the measurement.
      openChargePath();
      setDACLimits(0.0, 0.0, 0.0, DAC_VREF);
      digitalWrite(LED_CHARGE,    LOW);
      digitalWrite(LED_DISCHARGE, LOW);
      digitalWrite(FAN_EN,        LOW);
      fanRunOn     = false;
      currentState = SEQ_EIS;
      break;
  }

  startupGraceEnd = millis() + STARTUP_GRACE_MS;
  stepStartTime   = millis();

  if (s.type == STEP_EIS) {
    Serial.print("MSG,[SEQ] Step "); Serial.print(idx);
    Serial.print("/"); Serial.print(numSteps - 1);
    Serial.print(" type=EIS points="); Serial.print(s.eis_points);
    Serial.print(" ");  Serial.print(s.eis_start_hz, 1);
    Serial.print("-");  Serial.print(s.eis_stop_hz, 1);
    Serial.println("Hz");
  } else {
    Serial.print("MSG,[SEQ] Step "); Serial.print(idx);
    Serial.print("/"); Serial.print(numSteps - 1);
    Serial.print(" type="); Serial.print((int)s.type);
    Serial.print(" I="); Serial.print(s.current_A, 3);
    Serial.print(" Vlim="); Serial.println(s.voltage_limit, 3);
  }
}

// Highest voltage limit across all cycler steps (EIS steps have none). Used to
// set a safe over-voltage bound for the battery verify at sequence start and on
// each post-EIS reconnect.
float computeSequenceMaxV() {
  float maxV = MAX_CHARGE_V;
  for (int i = 0; i < numSteps; i++) {
    if (protocolSteps[i].type != STEP_EIS &&
        protocolSteps[i].voltage_limit > maxV) {
      maxV = protocolSteps[i].voltage_limit;
    }
  }
  return maxV;
}

void advanceStep() {
  int next = currentStepIdx + 1;

  if (loopStartIdx >= 0 && currentStepIdx == loopEndIdx) {
    loopIteration++;
    if (loopIteration < loopCount) {
      Serial.print("MSG,[SEQ] Loop iteration "); Serial.print(loopIteration);
      Serial.print("/"); Serial.println(loopCount);
      next = loopStartIdx;
    } else {
      // All passes done: fall through to the step after the loop (next =
      // loopEndIdx + 1). If the loop ends the protocol, the check below finishes.
      Serial.print("MSG,[SEQ] Loop done ("); Serial.print(loopIteration);
      Serial.println(" passes). Continuing after loop.");
    }
  }

  if (next >= numSteps) {
    finishSequence();
    return;
  }

  startStep(next);
}

void checkSequenceGuard() {
  if (!inSequence || loopStartIdx < 0) return;
  if (currentStepIdx < loopStartIdx || currentStepIdx > loopEndIdx) return;

  if (v_batt > 0.5f && v_batt <= loopGuardVoltage) {
    Serial.print("MSG,[SEQ] Loop guard Vmin (");
    Serial.print(loopGuardVoltage, 3);
    Serial.print("V) reached mid-loop at step ");
    Serial.println(currentStepIdx);
    finishSequence();
  }
}

void finishSequence() {
  Serial.println("MSG,[SEQ] Sequence complete/ended.");
  shutdownSystem();
  currentState = IDLE;
  loopDelay    = LOG_INTERVAL_MS;
}

// =============================================================================
// SECTION 11: SHUTDOWN
// =============================================================================

void shutdownSystem() {
  openChargePath();

  setDACLimits(0.0, 0.0, 0.0, DAC_VREF);

  digitalWrite(MAIN_RELAY_EN, LOW);
  digitalWrite(REED_RELAY_EN, LOW);
  digitalWrite(MUX_SEL,       LOW);

  digitalWrite(LED_CHARGE,    LOW);
  digitalWrite(LED_DISCHARGE, LOW);
  digitalWrite(LED_EIS,       LOW);

  digitalWrite(FAN_EN, HIGH);
  fanRunOn    = true;
  fanStopTime = millis() + FAN_RUNON_MS;

  noLoadTimerActive = false;
  inSequence        = false;
  cvActive          = false;
  cvHardware        = false;
  cvRegulating      = false;
  cvBelowCutoffSince = 0;
  ccAutoCalPending  = false;
  disCalPending     = false;
}

// =============================================================================
// SECTION 12: DAC HELPER (Synchronized LDAC)
// =============================================================================

static uint16_t voltsToCounts(float v) {
  return (uint16_t)constrain((v / DAC_VREF) * 4096.0f + 0.5f, 0, 4095);
}

void setDACLimits(float vA, float vB, float vC, float vD) {
  if (!analogReady) return;               // DAC unpowered or not initialised
  dac.setChannelValue(MCP4728_CHANNEL_A, voltsToCounts(vA), MCP4728_VREF_VDD, MCP4728_GAIN_1X);
  dac.setChannelValue(MCP4728_CHANNEL_B, voltsToCounts(vB), MCP4728_VREF_VDD, MCP4728_GAIN_1X);
  dac.setChannelValue(MCP4728_CHANNEL_C, voltsToCounts(vC), MCP4728_VREF_VDD, MCP4728_GAIN_1X);
  dac.setChannelValue(MCP4728_CHANNEL_D, voltsToCounts(vD), MCP4728_VREF_VDD, MCP4728_GAIN_1X);

  digitalWrite(DAC_LDAC, LOW);
  delayMicroseconds(10);
  digitalWrite(DAC_LDAC, HIGH);
}

// =============================================================================
// SECTION 13: INA226 INIT
// =============================================================================

bool ina226Write(uint8_t reg, uint16_t val) {
  Wire.beginTransmission(INA226_ADDR);
  Wire.write(reg);
  Wire.write((uint8_t)(val >> 8));
  Wire.write((uint8_t)(val & 0xFF));
  return Wire.endTransmission() == 0;
}

bool ina226Read(uint8_t reg, uint16_t &val) {
  Wire.beginTransmission(INA226_ADDR);
  Wire.write(reg);
  if (Wire.endTransmission() != 0) return false;
  if (Wire.requestFrom((uint8_t)INA226_ADDR, (uint8_t)2) != 2) return false;
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  val = ((uint16_t)hi << 8) | lo;
  return true;
}

bool initINA226() {
  if (!ina226Write(INA226_REG_CONFIG, 0x8000)) return false;   // reset
  delay(50);
  // 16 averages, 1.1 ms bus + shunt conversions, continuous: new value every ~35 ms
  if (!ina226Write(INA226_REG_CONFIG, 0x4527)) return false;
  delay(10);
  programChargeOCAlert();
  Serial.println("MSG,INA226 configured. Charge over-current alert armed.");
  return true;
}

// ALERT pulls Q4's base low and opens the charge PMOS pair without the MCU. Set to
// "shunt voltage over limit" at MAX_CURRENT_FAULT, latched until the mask register
// is read. The comparison is signed, so discharge current never trips it.
void programChargeOCAlert() {
  float amps = constrain(MAX_CURRENT_FAULT, 0.0f, OC_FAULT_CAP);
  ina226Write(INA226_REG_ALERT, (uint16_t)(amps * PACK_SHUNT_OHMS / INA226_SHUNT_LSB_V));
  ina226Write(INA226_REG_MASK,  0x8001);                       // SOL | latch enable
}

// Reads and clears the latch.
bool chargeOCAlertTripped() {
  uint16_t m;
  return ina226Read(INA226_REG_MASK, m) && (m & 0x0010);       // AFF
}

// =============================================================================
// SECTION 14: TELEMETRY
// =============================================================================

// Signed current through the shared shunt (A): + = charge, - = discharge.
bool readPackCurrent(float &amps) {
  uint16_t raw;
  if (!ina226Read(INA226_REG_SHUNT, raw)) return false;
  amps = (int16_t)raw * INA226_SHUNT_LSB_V / PACK_SHUNT_OHMS;
  return true;
}

// Arm the one-shot CC offset trim for a target current. Reseeds the live offset
// to the nominal compile-time value so each segment calibrates from a known base.
void armCCAutoCal(float targetI) {
  chACalOffsetV = CH_A_OFFSET_V;      // start every segment from the nominal model
  if (!CC_AUTOCAL_ENABLE || targetI < CC_AUTOCAL_MIN_I) {
    ccAutoCalPending = false;          // too small to trust / disabled -> skip
    return;
  }
  ccAutoCalTargetI = targetI;
  ccAutoCalStart   = millis();
  ccAutoCalPending = true;
}

// Fired from the CHARGING state once per armed segment, after the settle window.
// Measures the actual current, converts the error to DAC volts, and folds it into
// chACalOffsetV (clamped). One-shot: leaves DAC-A static afterward.
void processCCAutoCal() {
  if (!ccAutoCalPending) return;
  if (currentState != CHARGING) { ccAutoCalPending = false; return; }
  if (millis() - ccAutoCalStart < CC_AUTOCAL_SETTLE_MS) return;
  // Near the CV target the voltage loop may already be holding the current down;
  // that is not a CC error, so don't trim it out.
  if (cvHardware && v_batt >= cvTargetV - 2.0f * CV_TERM_V_BAND) {
    ccAutoCalPending = false;
    return;
  }

  // Average a short burst for SNR (worst at low target currents).
  const int N = 8;
  float sum = 0.0f;
  for (int i = 0; i < N; i++) {
    float a;
    if (!readPackCurrent(a)) { ccAutoCalPending = false; return; }
    sum += a;
    delay(5);
  }
  float iMeas = sum / N;

  float errI = iMeas - ccAutoCalTargetI;          // + = current overshoot
  float dV   = errI * CH_A_SCALE;                  // excess DAC volts to remove
  float newOffset = chACalOffsetV - dV;

  // Keep the total offset within a sane band around the nominal model, so a bad
  // read can't drive DAC-A toward the fault ceiling.
  newOffset = constrain(newOffset,
                        CH_A_OFFSET_V - CC_AUTOCAL_MAX_ADJUST,
                        CH_A_OFFSET_V + CC_AUTOCAL_MAX_ADJUST);
  chACalOffsetV = newOffset;

  // Re-actuate at the corrected offset. If the PI owns DAC-A (cvActive) it will
  // pick up chACalOffsetV on its next tick, so only re-write in the static case.
  if (!cvActive) {
    setDACLimits(chargeDACVolts(ccAutoCalTargetI), chargeVDACVolts(), 0.0, DAC_VREF);
  }
  ccAutoCalPending = false;

  Serial.print("MSG,[CCCAL] target=");  Serial.print(ccAutoCalTargetI, 3);
  Serial.print("A meas=");              Serial.print(iMeas, 3);
  Serial.print("A err=");               Serial.print(errI, 3);
  Serial.print("A offset=");            Serial.print(chACalOffsetV * 1000.0f, 1);
  Serial.println("mV");
}

// Bounded replacement for Adafruit's readADC_Differential_*(), which spin on
// conversionComplete() forever. On an I2C failure its readRegister() returns
// 0x01xx (the pointer byte left in the buffer, bit 15 clear), so the spin never
// ends and loop() hangs with every output frozen. Returns false on timeout.
bool adsReadDiff(uint16_t mux, int16_t &out) {
  ads.startADCReading(mux, /*continuous=*/false);
  unsigned long t0 = millis();
  while (!ads.conversionComplete()) {
    if (millis() - t0 > ADS_TIMEOUT_MS) return false;
  }
  out = ads.getLastConversionResults();
  return true;
}

void readTelemetry() {
  temp_t1 = readThermistor(T1_PIN);
  delayMicroseconds(50);
  temp_t2 = readThermistor(T2_PIN);

  if (!analogReady) {                 // USB only: nothing on the 5 V bus to read
    v_batt = i_charge = i_discharge = i_dis_ads = 0.0f;
    return;
  }

  int16_t raw_v = 0, raw_id = 0;
  ads.setGain(GAIN_ONE);
  bool okV = adsReadDiff(ADS1X15_REG_CONFIG_MUX_DIFF_0_1, raw_v);
  ads.setGain(GAIN_EIGHT);            // +/-512 mV = 5.12 A on 100 mOhm
  bool okI = okV && adsReadDiff(ADS1X15_REG_CONFIG_MUX_DIFF_2_3, raw_id);

  if (okV && okI) {
    adsFailCount = 0;
    v_batt = ((raw_v * 0.125f) / 1000.0f) * V_BATT_CAL;
    float shunt_mV = (raw_id * 0.015625f);
    i_dis_ads = (shunt_mV / 1000.0f) / 0.10f;      // secondary; clips at 5.12 A
    if (i_dis_ads < 0.005f) i_dis_ads = 0.0f;
  } else if (adsFailCount < 255) {
    adsFailCount++;   // keep the last good v_batt; checkSafety acts
  }

  // Primary current, both directions, from the shared 20 mOhm shunt.
  float pack;
  if (readPackCurrent(pack)) {
    inaFailCount = 0;
    i_charge     = (pack >=  0.005f) ?  pack : 0.0f;
    i_discharge  = (pack <= -0.005f) ? -pack : 0.0f;
  } else if (inaFailCount < 255) {
    inaFailCount++;
  }
}

float readThermistor(int pin) {
  uint32_t mv = analogReadMilliVolts(pin);
  float v_out = (float)mv / 1000.0f;
  if (v_out < 0.01f) return 0.0f;
  float r_ntc = THERM_R_FIX * ((THERM_V_IN / v_out) - 1.0f);
  return (1.0f / ((1.0f / THERM_T0) + (1.0f / THERM_BETA) * log(r_ntc / THERM_R0))) - 273.15f;
}

// =============================================================================
// SECTION 15: SAFETY WATCHDOGS
// =============================================================================

void checkSafety() {
  // Note: EIS mode never reaches here (loop() early-returns to handleEIS()).

  // Input voltage first: a sagging input explains anything that goes wrong below.
  if (vinLockoutEnable && !vinOk && currentState != IDLE && currentState != FAULT) {
    Serial.print("MSG,!!! FAULT: Input voltage low (");
    Serial.print(v_in, 2);
    Serial.println(" V) !!!");
    shutdownSystem();
    currentState = FAULT;
    lastStopTime = millis();
    return;
  }
  if (!analogReady) return;

  // ADS1115 not answering: v_batt / i_discharge are stale, so nothing below can
  // be trusted. Fault through the normal shutdown (arms the fan run-on, which
  // now expires because loop() keeps running). Re-faults after 'x' until reads
  // recover.
  if (adsFailCount >= ADS_FAULT_COUNT) {
    if (currentState != FAULT) {
      Serial.println("MSG,!!! FAULT: ADS1115 not responding (I2C) !!!");
      shutdownSystem();
      currentState = FAULT;
      lastStopTime = millis();
    }
    return;
  }
  if (inaFailCount >= ADS_FAULT_COUNT) {
    if (currentState != FAULT) {
      Serial.println("MSG,!!! FAULT: INA226 not responding (I2C) !!!");
      shutdownSystem();
      currentState = FAULT;
      lastStopTime = millis();
    }
    return;
  }
  if (v_batt < 1.00f) {
    if (currentState != IDLE && currentState != FAULT && currentState != REST) {
      Serial.println("MSG,!!! FAULT: BATTERY DISCONNECTED (<1.0V) !!!");
      shutdownSystem();
      currentState = FAULT;
    }
    return;
  }

  if (currentState == IDLE || currentState == FAULT || currentState == REST) return;

  if (temp_t1 >= MAX_TEMP_FAULT || temp_t2 >= MAX_TEMP2_FAULT ||
      i_charge >= MAX_CURRENT_FAULT || i_discharge >= MAX_CURRENT_FAULT ||
      i_dis_ads >= MAX_CURRENT_FAULT) {
    Serial.println("MSG,!!! FATAL HARD-FAULT: Over-limit sensor reading !!!");
    if (temp_t1 >= MAX_TEMP_FAULT)        Serial.println("MSG,  -> T1 over-temp");
    if (temp_t2 >= MAX_TEMP2_FAULT)       Serial.println("MSG,  -> T2 over-temp");
    if (i_charge >= MAX_CURRENT_FAULT)    Serial.println("MSG,  -> Charge over-current");
    if (i_discharge >= MAX_CURRENT_FAULT) Serial.println("MSG,  -> Discharge over-current");
    if (i_dis_ads >= MAX_CURRENT_FAULT)   Serial.println("MSG,  -> Discharge over-current (100 mOhm shunt)");
    shutdownSystem();
    currentState = FAULT;
    return;
  }

  // Charge over-voltage: neither the hardware CV loop nor the software PI held it.
  // Needs current flowing, so a cell that simply starts above the limit is fine.
  if (currentState == CHARGING && i_charge > 0.020f && v_batt > chargeVlim + CHARGE_OV_V) {
    if (chargeOvSince == 0) chargeOvSince = millis();
    if (millis() - chargeOvSince >= CHARGE_OV_MS) {
      Serial.print("MSG,!!! FAULT: Charge over-voltage (");
      Serial.print(v_batt, 3); Serial.println(" V) !!!");
      shutdownSystem();
      currentState = FAULT;
      return;
    }
  } else {
    chargeOvSince = 0;
  }

  // The INA226 alert opens the PMOS pair by itself; all we see is the current gone.
  if (currentState == CHARGING && i_charge < 0.010f && chargeOCAlertTripped()) {
    Serial.println("MSG,!!! FAULT: INA226 hardware over-current trip (charge) !!!");
    shutdownSystem();
    currentState = FAULT;
    return;
  }

  float active_current = (currentState == DISCHARGING) ? i_discharge : i_charge;

  // The open-circuit (no-load) watchdog only makes sense while current is
  // SUPPOSED to be flowing — i.e. CC bulk. Once a CV loop is holding the voltage
  // (cvRegulating), a low/near-zero taper current is the intended end
  // state, not an open circuit, so it must not trip a fault. A genuinely
  // removed cell is still caught by the v_batt < 1.0 V guard above.
  if (millis() < startupGraceEnd) {
    noLoadTimerActive = false;
  } else if (active_current < 0.010f && !cvRegulating) {
    if (!noLoadTimerActive) {
      noLoadTimerActive = true;
      noLoadStartTime   = millis();
    } else if (millis() - noLoadStartTime >= NO_LOAD_TIMEOUT) {
      Serial.println("MSG,!!! FAULT: Open circuit (4s no-load timeout) !!!");
      shutdownSystem();
      currentState = FAULT;
    }
  } else {
    noLoadTimerActive = false;
  }
}

// =============================================================================
// SECTION 16: NON-BLOCKING FAN RUN-ON
// =============================================================================

void processFanRunOn() {
  if (fanRunOn && millis() >= fanStopTime) {
    digitalWrite(FAN_EN, LOW);
    fanRunOn = false;
  }
}

// =============================================================================
// SECTION 17: CSV LOGGING
// =============================================================================

const char* stateNames[] = {
  "IDLE", "CHARGING", "DISCHARGING", "REST",
  "EIS", "SEQ_EIS", "FAULT"
};

void printDataCSV() {
  Serial.print("DATA,");
  Serial.print(millis());
  Serial.print(",");
  Serial.print((!analogReady && currentState == IDLE) ? "NO_12V" : stateNames[currentState]);
  Serial.print(",");
  Serial.print(v_batt, 4);
  Serial.print(",");
  Serial.print(i_charge, 4);
  Serial.print(",");
  Serial.print(i_discharge, 4);
  Serial.print(",");
  Serial.print(temp_t1, 1);
  Serial.print(",");
  Serial.print(temp_t2, 1);
  Serial.print(",");
  Serial.print(inSequence ? currentStepIdx : -1);
  Serial.print(",");
  Serial.println(inSequence ? loopIteration : 0);
}

// AUX,<ms>,<v_in>,<i_dis_ads>  once a second. A separate line because the host only
// accepts DATA rows with exactly 10 fields; it ignores tags it doesn't know.
void printAux() {
  Serial.print("AUX,");
  Serial.print(millis());      Serial.print(",");
  Serial.print(v_in, 2);       Serial.print(",");
  Serial.println(i_dis_ads, 4);
}

// =============================================================================
// =============================================================================
//   EIS SUBSYSTEM  (AD5941)  — reproduced from ESP_Test_V9
//   Only pins/state names changed; measurement + math logic is identical.
// =============================================================================
// =============================================================================

// -----------------------------------------------------------------------------
// EIS-A: DSP configuration (unchanged from V9)
// -----------------------------------------------------------------------------
uint32_t calcWaitClks(float freq) {
  ClksCalInfo_Type clks;
  clks.DataType        = DATATYPE_DFT;
  clks.ADCSinc3Osr     = ADCSINC3OSR_4;
  clks.ADCAvgNum       = 0;
  clks.RatioSys2AdcClk = 1.0f;

  uint32_t dft_size = 16384;

  if (freq < 10.0f) {
    clks.DftSrc      = DFTSRC_SINC2NOTCH;
    clks.ADCSinc2Osr = ADCSINC2OSR_640;
    dft_size = 4096;
  } else if (freq < 99.0f) {
    clks.DftSrc      = DFTSRC_SINC2NOTCH;
    clks.ADCSinc2Osr = ADCSINC2OSR_178;
    dft_size = 16384;
  } else {
    clks.DftSrc      = DFTSRC_SINC3;
    clks.ADCSinc2Osr = ADCSINC2OSR_178;
    dft_size = 16384;
  }

  clks.DataCount = dft_size;
  uint32_t waitClks = 0;
  AD5940_ClksCalculate(&clks, &waitClks);
  return waitClks;
}

void setDSP_for_Frequency(float freq) {
  DSPCfg_Type dsp_cfg;
  memset(&dsp_cfg, 0, sizeof(dsp_cfg));

  dsp_cfg.ADCBaseCfg.ADCMuxP = ADCMUXP_AIN3;
  dsp_cfg.ADCBaseCfg.ADCMuxN = ADCMUXN_AIN2;
  dsp_cfg.ADCBaseCfg.ADCPga  = ADCPGA_1P5;
  dsp_cfg.ADCFilterCfg.ADCRate          = ADCRATE_800KHZ;
  dsp_cfg.ADCFilterCfg.ADCSinc3Osr      = ADCSINC3OSR_4;
  dsp_cfg.ADCFilterCfg.BpNotch          = bTRUE;
  dsp_cfg.ADCFilterCfg.BpSinc3          = bFALSE;
  dsp_cfg.ADCFilterCfg.Sinc2NotchEnable = bTRUE;
  dsp_cfg.DftCfg.HanWinEn               = bTRUE;

  if (freq < 10.0f) {
    dsp_cfg.ADCFilterCfg.ADCSinc2Osr = ADCSINC2OSR_640;
    dsp_cfg.DftCfg.DftSrc            = DFTSRC_SINC2NOTCH;
    dsp_cfg.DftCfg.DftNum            = DFTNUM_4096;
  } else if (freq < 99.0f) {
    dsp_cfg.ADCFilterCfg.ADCSinc2Osr = ADCSINC2OSR_178;
    dsp_cfg.DftCfg.DftSrc            = DFTSRC_SINC2NOTCH;
    dsp_cfg.DftCfg.DftNum            = DFTNUM_16384;
  } else {
    dsp_cfg.ADCFilterCfg.ADCSinc2Osr = ADCSINC2OSR_178;
    dsp_cfg.DftCfg.DftSrc            = DFTSRC_SINC3;
    dsp_cfg.DftCfg.DftNum            = DFTNUM_16384;
  }

  AD5940_DSPCfgS(&dsp_cfg);
}

// -----------------------------------------------------------------------------
// EIS-B: waveform generator (unchanged from V9)
// -----------------------------------------------------------------------------
void setFrequency(float freq, uint32_t amplitude) {
  WGCfg_Type wg_cfg;
  memset(&wg_cfg, 0, sizeof(wg_cfg));
  wg_cfg.WgType      = WGTYPE_SIN;
  wg_cfg.GainCalEn   = bFALSE;
  wg_cfg.OffsetCalEn = bFALSE;

  wg_cfg.SinCfg.SinFreqWord      = (freq > 0.0f)
                                      ? AD5940_WGFreqWordCal(freq, 16000000.0f)
                                      : 0;
  wg_cfg.SinCfg.SinOffsetWord    = 0;
  wg_cfg.SinCfg.SinAmplitudeWord = amplitude;
  wg_cfg.SinCfg.SinPhaseWord     = 0;
  AD5940_WGCfgS(&wg_cfg);
}

// -----------------------------------------------------------------------------
// Abortable wait for the EIS settle delays. In an interleaved sequence step
// (SEQ_EIS) the host's 's' must stop the run, but the 15-30 s settles never read
// serial; this polls for it. In interactive EIS mode it behaves exactly like
// delay() and leaves serial untouched (STOP is still handled inside runDFT).
// -----------------------------------------------------------------------------
void eisDelay(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    if (currentState == SEQ_EIS && Serial.available() > 0) {
      int c = Serial.read();                 // other bytes are dropped mid-sweep
      if (c == 's' || c == 'S') {
        seqEisAbort = true;
        eisState    = EIS_IDLE;               // makes runSweepCore's loops exit
        return;
      }
    }
    delay(5);
  }
}

// -----------------------------------------------------------------------------
// EIS-C: single DFT measurement (unchanged from V9; state var renamed)
// -----------------------------------------------------------------------------
ComplexData runDFT(float freq, uint32_t sync_state, uint32_t swmux_state) {
  ComplexData result = {0, 0};

  AD5940_WriteReg(REG_AFE_SWMUX, swmux_state);
  AD5940_WriteReg(REG_AFE_SYNCEXTDEVICE, sync_state);

  setDSP_for_Frequency(freq);

  uint32_t amplitude = (freq < 10.0f) ? 2000 : 800;
  setFrequency(freq, amplitude);

  AD5940_AFECtrlS(AFECTRL_WG | AFECTRL_ADCPWR | AFECTRL_SINC2NOTCH, bTRUE);
  delay(50);
  AD5940_FIFOCtrlS(FIFOSRC_DFT, bFALSE);
  AD5940_FIFOCtrlS(FIFOSRC_DFT, bTRUE);
  AD5940_INTCClrFlag(AFEINTSRC_ALLINT);
  AD5940_AFECtrlS(AFECTRL_ADCCNV | AFECTRL_DFT, bTRUE);

  float sum_real = 0.0f;
  float sum_imag = 0.0f;

  int current_avg;
  if (freq < 10.0f) {
      current_avg = 2;
  } else if (freq < 99.0f) {
      current_avg = 1;
  } else {
      current_avg = AVERAGE_COUNT;
  }

  for (int pass = 0; pass < current_avg; pass++) {

    intFlag = false;
    AD5940_INTCClrFlag(AFEINTSRC_DATAFIFOTHRESH);

    uint32_t timeout_ms = 0;
    const uint32_t max_wait_ms = 100000;

    while (AD5940_INTCTestFlag(AFEINTC_0, AFEINTSRC_DATAFIFOTHRESH) == bFALSE) {
      if (Serial.available() > 0) {
        String check = Serial.readString();
        // In a sequence step any 's' is the host's stop (it was previously
        // swallowed here, so the protocol kept running after the host quit).
        bool seqStop = (currentState == SEQ_EIS) &&
                       (check.indexOf('s') >= 0 || check.indexOf('S') >= 0);
        if (seqStop) seqEisAbort = true;
        if (seqStop || check.indexOf("STOP") >= 0 || check.indexOf("stop") >= 0) {
          Serial.println("\n>>> EMERGENCY HALT <<<");
          eisState = EIS_IDLE;
          AD5940_WUPTCtrl(bFALSE);
          AD5940_AFECtrlS(AFECTRL_WG | AFECTRL_ADCCNV | AFECTRL_DFT | AFECTRL_ADCPWR | AFECTRL_SINC2NOTCH, bFALSE);
          return result;
        }
      }
      delay(1);
      timeout_ms++;
      if (timeout_ms > max_wait_ms) {
        Serial.println(">>> HARDWARE TIMEOUT <<<");
        AD5940_AFECtrlS(AFECTRL_WG | AFECTRL_ADCCNV | AFECTRL_DFT | AFECTRL_ADCPWR | AFECTRL_SINC2NOTCH, bFALSE);
        return result;
      }
    }

    uint32_t fifo_buf[2] = {0, 0};
    AD5940_FIFORd(fifo_buf, 2);
    AD5940_INTCClrFlag(AFEINTSRC_DATAFIFOTHRESH);

    uint32_t raw_real = fifo_buf[0] & 0x3FFFF;
    uint32_t raw_imag = fifo_buf[1] & 0x3FFFF;
    int32_t dft_real  = (raw_real & 0x20000) ? (int32_t)(raw_real | 0xFFFC0000) : (int32_t)raw_real;
    int32_t dft_imag  = (raw_imag & 0x20000) ? (int32_t)(raw_imag | 0xFFFC0000) : (int32_t)raw_imag;

    sum_real += (float)dft_real;
    sum_imag += (float)dft_imag;
  }

  AD5940_AFECtrlS(AFECTRL_WG | AFECTRL_ADCCNV | AFECTRL_DFT | AFECTRL_ADCPWR | AFECTRL_SINC2NOTCH, bFALSE);

  result.real = sum_real / (float)current_avg;
  result.imag = sum_imag / (float)current_avg;
  return result;
}

// -----------------------------------------------------------------------------
// EIS-D: sequencer compile (unchanged from V9; retained but unused by runDFT)
// -----------------------------------------------------------------------------
void compileMeasureSeq(float freq) {
  if (freq == compiledFreq) return;

  uint32_t waitClks = calcWaitClks(freq);

  AD5940_SEQGenCtrl(bTRUE);
  AD5940_SEQGenInsert(SEQ_WAIT(16 * 250));
  AD5940_AFECtrlS(AFECTRL_WG | AFECTRL_ADCPWR | AFECTRL_SINC2NOTCH, bTRUE);
  AD5940_SEQGenInsert(SEQ_WAIT(16 * 50000));
  AD5940_AFECtrlS(AFECTRL_ADCCNV | AFECTRL_DFT, bTRUE);

  while (waitClks > 0x3FFFFFFF) {
    AD5940_SEQGenInsert(SEQ_WAIT(0x3FFFFFFF));
    waitClks -= 0x3FFFFFFF;
  }
  if (waitClks > 0) {
    AD5940_SEQGenInsert(SEQ_WAIT(waitClks));
  }

  AD5940_AFECtrlS(AFECTRL_ADCCNV | AFECTRL_DFT, bFALSE);

  const uint32_t *pSeqCmd;
  uint32_t        seqLen;
  AD5940_SEQGenCtrl(bFALSE);
  AD5940_SEQGenFetchSeq(&pSeqCmd, &seqLen);

  AD5940_SEQCmdWrite(0, pSeqCmd, seqLen);
  meas_seq_addr = 0;
  meas_seq_len  = seqLen;
  compiledFreq  = freq;
}

// -----------------------------------------------------------------------------
// EIS-E: impedance math & output (unchanged from V9)
// -----------------------------------------------------------------------------
void printImpedance(float freq, ComplexData bat, ComplexData rcal, bool tagged) {
  // DFT vectors are proportional to CURRENT (∝ 1/Z), so impedance is the
  // ratio rcal/bat, not bat/rcal. Dividing bat/rcal yields admittance, which
  // mirrors the Nyquist plot (high-f → high real) and flips the imag sign.
  //
  // tagged == false (interactive EIS mode): emit the raw V9 row verbatim so the
  //   standalone EIS host parser keeps working.
  // tagged == true  (interleaved sequence step): prefix "EIS," so the row can
  //   coexist with the cycler's DATA,/MSG, stream without being mistaken for a
  //   telemetry line.
  float denom = (bat.real * bat.real) + (bat.imag * bat.imag);

  if (denom <= 0.0f) {
    if (tagged) Serial.print("EIS,");
    Serial.print(freq, 2);
    Serial.println(",TIMEOUT,TIMEOUT,TIMEOUT,TIMEOUT");
    return;
  }

  // z = rcal / bat  (complex division), then scale by the cal resistor.
  float z_real = ((rcal.real * bat.real) + (rcal.imag * bat.imag)) / denom * RCAL_OHMS;
  float z_imag = ((rcal.imag * bat.real) - (rcal.real * bat.imag)) / denom * RCAL_OHMS;

  z_real = -z_real;
  z_imag = -z_imag;
  if (z_real < 0.0f) z_real = -z_real;


  float magnitude  = sqrtf((z_real * z_real) + (z_imag * z_imag));
  float phase_degs = atan2f(z_imag, z_real) * (180.0f / PI);

  if (tagged) Serial.print("EIS,");
  Serial.print(freq, 2);      Serial.print(",");
  Serial.print(z_real, 6);    Serial.print(",");
  Serial.print(z_imag, 6);    Serial.print(",");
  Serial.print(magnitude, 6); Serial.print(",");
  Serial.println(phase_degs, 2);
}

void generateSweepFreqs() {
  for (int i = numPoints - 1; i >= 0; i--) {
    float targetFreq = currentStartFreq * powf((currentStopFreq / currentStartFreq),
                                        (float)i / (numPoints - 1));
    float F_s, F_bin;
    if      (targetFreq < 0.51f) F_s = 800000.0f / 4.0f / 1067.0f;
    else if (targetFreq < 5.0f)  F_s = 800000.0f / 4.0f / 640.0f;
    else if (targetFreq < 99.0f) F_s = 800000.0f / 4.0f / 178.0f;
    else                         F_s = 800000.0f / 4.0f;

    F_bin = F_s / 16384.0f;
    int k = (int)roundf(targetFreq / F_bin);
    if (k < 1) k = 1;
    sweepFreqs[i] = (float)k * F_bin;
  }
}

// -----------------------------------------------------------------------------
// EIS-F: AD5941 bring-up (from V9 setup(); banner trimmed for the cycler host)
// -----------------------------------------------------------------------------
void initAD5941() {
  pinMode(PIN_CS,  OUTPUT);
  pinMode(PIN_RST, OUTPUT);
  pinMode(PIN_INT, INPUT_PULLUP);   // AD5941 GPIO0 interrupt, active LOW

  // Hardware reset
  AD5940_CsSet();
  digitalWrite(PIN_RST, LOW);
  delay(10);
  digitalWrite(PIN_RST, HIGH);
  delay(50);

  // Remapped SPI bus for the combined board (SCLK, MISO, MOSI, CS)
  SPI.begin(AD5941_SCLK, AD5941_MISO, AD5941_MOSI, AD5941_CS);
  AD5940_HWReset();
  delay(50);

  attachInterrupt(digitalPinToInterrupt(PIN_INT), ad5941_isr, FALLING);

  // -- Clock --
  CLKCfg_Type clk_cfg;
  memset(&clk_cfg, 0, sizeof(clk_cfg));
  clk_cfg.HFXTALEn  = bTRUE;
  clk_cfg.LFOSCEn   = bTRUE;
  clk_cfg.HFOSCEn   = bFALSE;
  clk_cfg.SysClkSrc = SYSCLKSRC_XTAL;
  clk_cfg.SysClkDiv = SYSCLKDIV_1;
  clk_cfg.ADCCLkSrc = ADCCLKSRC_XTAL;
  clk_cfg.ADCClkDiv = ADCCLKDIV_1;
  AD5940_CLKCfg(&clk_cfg);
  delay(100);

  // -- Trim registers --
  AD5940_WriteReg(0x0908, 0x02C9);
  AD5940_WriteReg(0x0C08, 0x206C);
  AD5940_WriteReg(0x21F0, 0x0010);
  AD5940_WriteReg(0x0410, 0x02C9);
  AD5940_WriteReg(0x0A28, 0x0009);
  AD5940_WriteReg(0x238C, 0x0104);
  AD5940_WriteReg(0x0A04, 0x4859);
  AD5940_WriteReg(0x0A04, 0xF27B);
  AD5940_WriteReg(0x0A00, 0x8009);
  AD5940_WriteReg(0x22F0, 0x0000);

  // -- GPIO: GP0=INT, GP2=SYNC; GP1 used as MUX/LED output --
  AGPIOCfg_Type gpio_cfg;
  gpio_cfg.FuncSet     = GP0_INT | GP2_SYNC;
  gpio_cfg.InputEnSet  = 0;
  gpio_cfg.OutputEnSet = AGPIO_Pin0 | AGPIO_Pin1 | AGPIO_Pin2;
  gpio_cfg.OutVal      = AGPIO_Pin1;   // GPIO1 HIGH = LED off / mux default
  gpio_cfg.PullEnSet   = 0;
  AD5940_AGPIOCfg(&gpio_cfg);

  // -- References --
  AFERefCfg_Type aferef_cfg;
  memset(&aferef_cfg, 0, sizeof(aferef_cfg));
  aferef_cfg.HpBandgapEn = bTRUE;
  aferef_cfg.Hp1V1BuffEn = bTRUE;
  aferef_cfg.Hp1V8BuffEn = bTRUE;
  aferef_cfg.LpBandgapEn = bTRUE;
  aferef_cfg.LpRefBufEn  = bTRUE;
  AD5940_REFCfgS(&aferef_cfg);
  AD5940_AFECtrlS(AFECTRL_DACREFPWR, bTRUE);

  // -- LP loop / DC bias --
  LPLoopCfg_Type lp_loop;
  memset(&lp_loop, 0, sizeof(lp_loop));
  lp_loop.LpDacCfg.LpdacSel      = LPDAC0;
  lp_loop.LpDacCfg.LpDacSrc      = LPDACSRC_MMR;
  lp_loop.LpDacCfg.LpDacSW       = LPDACSW_VZERO2LPTIA | LPDACSW_VZERO2PIN;
  lp_loop.LpDacCfg.LpDacVzeroMux = LPDACVZERO_12BIT;
  lp_loop.LpDacCfg.LpDacVbiasMux = LPDACVBIAS_6BIT;
  lp_loop.LpDacCfg.LpDacRef      = LPDACREF_2P5;
  lp_loop.LpDacCfg.DataRst       = bFALSE;
  lp_loop.LpDacCfg.PowerEn       = bTRUE;
  lp_loop.LpDacCfg.DacData12Bit  = 585;
  lp_loop.LpDacCfg.DacData6Bit   = 31;
  lp_loop.LpAmpCfg.LpAmpSel      = LPAMP0;
  lp_loop.LpAmpCfg.LpAmpPwrMod   = LPAMPPWR_NORM;
  lp_loop.LpAmpCfg.LpPaPwrEn     = bFALSE;
  lp_loop.LpAmpCfg.LpTiaPwrEn    = bTRUE;
  lp_loop.LpAmpCfg.LpTiaRf       = LPTIARF_20K;
  lp_loop.LpAmpCfg.LpTiaRload    = LPTIARLOAD_SHORT;
  lp_loop.LpAmpCfg.LpTiaRtia     = LPTIARTIA_OPEN;
  lp_loop.LpAmpCfg.LpTiaSW       = LPTIASW(7) | LPTIASW(5) | LPTIASW(9);
  AD5940_LPLoopCfgS(&lp_loop);

  // -- HS loop power (WG excluded — controlled per measurement) --
  AD5940_AFECtrlS(AFECTRL_HPREFPWR | AFECTRL_INAMPPWR | AFECTRL_EXTBUFPWR |
                  AFECTRL_DACREFPWR | AFECTRL_HSDACPWR, bTRUE);

  // -- HS DAC --
  HSDACCfg_Type hsdac_cfg;
  memset(&hsdac_cfg, 0, sizeof(hsdac_cfg));
  hsdac_cfg.ExcitBufGain    = EXCITBUFGAIN_2;
  hsdac_cfg.HsDacGain       = HSDACGAIN_1;
  hsdac_cfg.HsDacUpdateRate = 0x1B;
  AD5940_HSDacCfgS(&hsdac_cfg);

  // -- Switch matrix --
  SWMatrixCfg_Type sw_cfg;
  memset(&sw_cfg, 0, sizeof(sw_cfg));
  sw_cfg.Dswitch = SWD_CE0;
  sw_cfg.Pswitch = SWP_AIN1;
  sw_cfg.Nswitch = SWN_AIN0;
  sw_cfg.Tswitch = SWT_OPEN;
  AD5940_SWMatrixCfgS(&sw_cfg);

  // -- ADC mux default (overridden by setDSP_for_Frequency each call) --
  AD5940_ADCMuxCfgS(ADCMUXP_AIN3, ADCMUXN_AIN2);

  // -- Sequencer / FIFO / interrupt infrastructure --
  AD5940_SEQGenInit(seqBuffer, SEQ_BUFFER_SIZE);

  SEQCfg_Type seq_cfg;
  memset(&seq_cfg, 0, sizeof(seq_cfg));
  seq_cfg.SeqMemSize   = SEQMEMSIZE_2KB;
  seq_cfg.SeqBreakEn   = bFALSE;
  seq_cfg.SeqIgnoreEn  = bFALSE;
  seq_cfg.SeqCntCRCClr = bTRUE;
  seq_cfg.SeqEnable    = bFALSE;
  seq_cfg.SeqWrTimer   = 0;
  AD5940_SEQCfg(&seq_cfg);

  AD5940_FIFOCtrlS(FIFOSRC_DFT, bFALSE);
  FIFOCfg_Type fifo_cfg;
  memset(&fifo_cfg, 0, sizeof(fifo_cfg));
  fifo_cfg.FIFOEn     = bTRUE;
  fifo_cfg.FIFOMode   = FIFOMODE_FIFO;
  fifo_cfg.FIFOSize   = FIFOSIZE_4KB;
  fifo_cfg.FIFOSrc    = FIFOSRC_DFT;
  fifo_cfg.FIFOThresh = FIFO_THRESHOLD;
  AD5940_FIFOCfg(&fifo_cfg);

  AD5940_INTCClrFlag(AFEINTSRC_ALLINT);
  AD5940_INTCCfg(AFEINTC_0, AFEINTSRC_DATAFIFOTHRESH, bTRUE);

  seq_cfg.SeqEnable = bTRUE;
  AD5940_SEQCfg(&seq_cfg);

  // Leave the front-end quiescent (no excitation) until an EIS run is requested.
  setFrequency(0.0f, 0);

  Serial.println("MSG,AD5941 (EIS front-end) initialized.");
}

// -----------------------------------------------------------------------------
// EIS-G: mode entry / teardown
// -----------------------------------------------------------------------------

// Hand the battery over to the EIS front-end and enter EIS mode.
void startEIS() {
  // 1. Make sure all cycler power paths are off first.
  shutdownSystem();
  delay(100);

  // 2. Verify the battery through the ADS1115 (MUX low, G6S-2 OPEN) with a
  //    wide bound — the cell can be at any state of charge for EIS. Passing
  //    connectAfter=false leaves the G6S-2 open, which is the normal EIS state.
  //    The >1.0V gate inside verifyAndConnectBattery() doubles as reverse-
  //    polarity protection: a reversed cell reads negative on the differential
  //    ADS channel, falls below 1.0V, and aborts before EITHER the cycler force
  //    path or the reed relay is ever connected.
  if (!verifyAndConnectBattery(4.500f, false)) {
    Serial.println("MSG,[EIS] Aborted: battery verification failed.");
    return;   // stays IDLE
  }

  // 3. Reconfigure the analog front-end connections for EIS.
  //    The verify step above already left the G6S-2 OPEN, which is the normal
  //    EIS state (battery forced through the reed relay only; battery- held at
  //    GND by its permanent solder). The option below only closes the G6S-2 if
  //    you deliberately want it shut during EIS.
#if EIS_KEEP_MAIN_RELAY_CLOSED
  digitalWrite(MAIN_RELAY_EN, HIGH);  // optional: close G6S-2 during EIS (legacy shared-GND)
#else
  // G6S-2 already open from the verify step — cycler force path stays severed.
#endif
  digitalWrite(MUX_SEL,       HIGH);  // route sense lines to the EIS board
  digitalWrite(REED_RELAY_EN, HIGH);  // connect EIS force lines to the battery
  digitalWrite(LED_EIS,       HIGH);
  delay(50);

  // 4. Put the AD5941 in a known idle state (waveform generator off). The
  //    internal RCAL/battery mux is left as configured at boot; every sweep
  //    and test path re-asserts it before use, so no AGPIO write is needed
  //    here — keeps AGPIO behaviour byte-identical to the standalone V9 fw.
  setFrequency(0.0f, 0);

  // Cancel the fan run-on that shutdownSystem() armed above. loop() hands EIS
  // mode straight to handleEIS() and never reaches processFanRunOn(), so the
  // run-on timer would never expire and the fan would stay locked on for the
  // whole session. EIS dissipates no cycler power (buck off, NMOS off) and a
  // running fan injects switching noise into the DFT, so it stays off here.
  // T2 (battery) is still guarded inside handleEIS() as the thermal backstop.
  digitalWrite(FAN_EN, LOW);
  fanRunOn = false;

  currentState = EIS;
  eisState     = EIS_IDLE;

  // Raw (unprefixed) banner so the existing EIS host parser sees it verbatim.
  Serial.println("\n===========================================");
  Serial.println(">>> EIS MODE (AD5941) <<<");
  Serial.println("Commands:");
  Serial.println("  START <points> <startHz> <stopHz>  - RCAL pre-sweep then battery sweep");
  Serial.println("  TEST                               - 100Hz RCAL then continuous readings");
  Serial.println("  STOP                               - halt and return to EIS idle");
  Serial.println("  EXIT                               - leave EIS mode, return to cycler");
  Serial.println("===========================================\n");
}

// Quiesce the AD5941 and open the EIS force/sense connections. Shared by the
// interactive teardownEIS() and the interleaved sequence path. Deliberately
// does NOT touch the G6S-2 (MAIN_RELAY_EN) or any cycler state — the caller
// decides what to do with the force path next (sever for cooldown, or
// re-verify+reconnect to continue a sequence).
void teardownEISHardware() {
  AD5940_WUPTCtrl(bFALSE);
  AD5940_AFECtrlS(AFECTRL_WG | AFECTRL_ADCCNV | AFECTRL_DFT | AFECTRL_ADCPWR | AFECTRL_SINC2NOTCH, bFALSE);
  setFrequency(0.0f, 0);

  digitalWrite(REED_RELAY_EN, LOW);   // open EIS force lines
  digitalWrite(MUX_SEL,       LOW);   // sense back to ADS1115
  digitalWrite(LED_EIS,       LOW);
}

// Restore cycler-side connections and quiesce the AD5941 (interactive EIS exit).
void teardownEIS() {
  teardownEISHardware();
  digitalWrite(MAIN_RELAY_EN, LOW);   // sever battery (cooldown before re-use)
  eisState = EIS_IDLE;
}

// -----------------------------------------------------------------------------
// EIS-H2: shared sweep core
// -----------------------------------------------------------------------------
// The ONE sweep implementation, used by BOTH the discrete EIS_SWEEP handler and
// the interleaved sequence step. This is the discrete sweep verbatim — plain
// 15 s settles, no preconditioning, RCAL on the shunt then battery — so there is
// no second copy that can drift out of sync. The only thing that differs between
// the two callers is the OUTPUT FORMAT, selected by `tagged`:
//   tagged == false  (interactive EIS mode): raw V9 rows for the standalone host
//                     ("Frequency(Hz),..." header, plain rows, "SWEEP COMPLETE").
//   tagged == true   (sequence step): "EISHDR," header, "EIS," rows, "EISDONE,"
//                     plus per-point MSG progress lines the host echoes as [FW].
//
// Callers MUST have set numPoints, generated sweepFreqs, done the EIS hardware
// handoff, and set eisState = EIS_SWEEP before calling. Runs to completion (or to
// a STOP detected inside runDFT, which clears eisState) and leaves eisState IDLE.
void runSweepCore(bool tagged, int stepIdx) {
  // --- PHASE 1: RCAL pre-sweep (internal mux -> shunt) ---
  if (tagged) Serial.println("MSG,[SEQ-EIS] Phase 1: RCAL pre-sweep on shunt...");
  else        Serial.println("\n>>> PHASE 1: RCAL pre-sweep on shunt... <<<");
  AD5940_AGPIOClr(AGPIO_Pin1);  // internal mux -> shunt

  float start_freq = sweepFreqs[numPoints - 1];

  

  setFrequency(start_freq, 800);
  AD5940_AFECtrlS(AFECTRL_WG, bTRUE);

  if (tagged) Serial.println("MSG,[SEQ-EIS] Settling 15s (RCAL)...");
  else        Serial.println("Waiting 15s for MUX and AC steady-state to settle...");
  eisDelay(15000);

  // Warm-up: fire a few DFTs at eisWarmupHz and DISCARD them, to settle the AFE's
  // bias/reference/HSDAC out of the first-DFT transient. On the shunt path (0x4,0)
  // to match the RCAL phase. Each discarded DFT powers the WG/AFE DOWN at its end,
  // which is fine — the setFrequency()/WG-enable just below re-assert them before
  // the settle. Shared by both sweep modes (parity preserved).
  if (eisWarmupCycles > 0) {
    if (tagged) {
      Serial.print("MSG,[SEQ-EIS] Warm-up "); Serial.print(eisWarmupCycles);
      Serial.print(" x "); Serial.print(eisWarmupHz, 1); Serial.println(" Hz (discarded)...");
    } else {
      Serial.print("Warm-up "); Serial.print(eisWarmupCycles);
      Serial.print(" x "); Serial.print(eisWarmupHz, 1); Serial.println(" Hz (discarded)...");
    }
    for (int i = 0; i < eisWarmupCycles; i++) {
      if (eisState != EIS_SWEEP) break;
      (void)runDFT(eisWarmupHz, 0x4, 0);   // discarded
    }
  }

  for (int i = 0; i < numPoints; i++) {
    if (eisState != EIS_SWEEP) break;
    sweep_rcal_data[i] = runDFT(sweepFreqs[i], 0x4, 0);
    if (tagged) {
      Serial.print("MSG,[SEQ-EIS] RCAL ");
      Serial.print(i + 1); Serial.print("/"); Serial.print(numPoints);
      Serial.print("  ");  Serial.print(sweepFreqs[i], 2); Serial.println(" Hz");
    } else {
      Serial.print("RCAL ["); Serial.print(i + 1);
      Serial.print("/"); Serial.print(numPoints);
      Serial.print("] "); Serial.print(sweepFreqs[i], 1); Serial.println(" Hz");
    }
  }

  // --- PHASE 2: Battery sweep (internal mux -> battery) ---
  if (eisState == EIS_SWEEP) {
    if (tagged) {
      Serial.println("EISHDR,Frequency(Hz),Real(Ohm),Imaginary(Ohm),Magnitude(Ohm),Phase(Deg)");
    } else {
      Serial.println("\n>>> PHASE 2: Battery sweep... <<<");
      Serial.println("Frequency(Hz),Real(Ohm),Imaginary(Ohm),Magnitude(Ohm),Phase(Deg)");
    }
    AD5940_AGPIOSet(AGPIO_Pin1);  // internal mux -> battery

    setFrequency(start_freq, 800);
    AD5940_AFECtrlS(AFECTRL_WG, bTRUE);

    if (tagged) Serial.println("MSG,[SEQ-EIS] Settling 15s (battery)...");
    else        Serial.println("Waiting 15s for MUX and AC steady-state to settle...");
    eisDelay(15000);
    compiledFreq = -1.0f;

    if (eisWarmupCycles > 0) {                   // NEW: warm-up on the battery
    for (int i = 0; i < eisWarmupCycles; i++) {
      if (eisState != EIS_SWEEP) break;
      (void)runDFT(eisWarmupHz, 0x0, 1 << 0);  // discarded
    }
  }

    for (int i = 0; i < numPoints; i++) {
      if (eisState != EIS_SWEEP) break;
      ComplexData bat = runDFT(sweepFreqs[i], 0x0, 1 << 0);
      printImpedance(sweepFreqs[i], bat, sweep_rcal_data[i], tagged);
      if (tagged) {
        Serial.print("MSG,[SEQ-EIS] pt ");
        Serial.print(i + 1); Serial.print("/"); Serial.print(numPoints);
        Serial.print("  ");  Serial.print(sweepFreqs[i], 2); Serial.println(" Hz");
      }
    }

    if (tagged) { Serial.print("EISDONE,"); Serial.println(stepIdx); }
    else        Serial.println("SWEEP COMPLETE");
    eisState = EIS_IDLE;
  }
}

// Interleaved EIS step handler. Called from the top of loop() while
// currentState == SEQ_EIS. Records V_before, hands the battery to the EIS
// front-end, runs the blocking sweep, hands back, re-verifies + reconnects the
// force path (recording V_after as the open-relay OCV), then advances the
// sequence. On a thermal/battery fault it aborts to FAULT.
void runSequenceEIS() {
  int stepIdx = currentStepIdx;

  // --- V_before: open the force path, sense on the ADS, read the OCV ---
  digitalWrite(MUX_SEL,       LOW);    // sense -> ADS1115
  digitalWrite(MAIN_RELAY_EN, LOW);    // G6S-2 open (cell relaxes to OCV)
  delay(100);
  readTelemetry();
  if (adsFailCount > 0) {
    Serial.println("MSG,!!! FAULT: ADS1115 read failed at SEQ-EIS start !!!");
    shutdownSystem();
    currentState = FAULT;
    lastStopTime = millis();
    return;
  }
  float v_before = v_batt;
  Serial.print("EISV,BEFORE,"); Serial.print(stepIdx); Serial.print(",");
  Serial.println(v_before, 4);
  Serial.print("MSG,[SEQ-EIS] Step "); Serial.print(stepIdx);
  Serial.print(" begin. V_before="); Serial.println(v_before, 4);

  // Guard: a disconnected cell (or reversed, reading <1.0V) aborts before we
  // ever energize the reed relay.
  if (v_before < 1.00f) {
    Serial.println("MSG,!!! FAULT: battery not detected (<1.0V) at SEQ-EIS start !!!");
    shutdownSystem();
    currentState = FAULT;
    lastStopTime = millis();
    return;
  }

  // --- Hardware handoff into EIS. Use the SAME power-down the discrete path
  //     (startEIS) uses so the analog state entering the sweep is identical:
  //     shutdownSystem() drops BUCK, zeroes the DAC, and opens all relays/MUX.
  //     It also clears inSequence, so we save and restore it — we ARE still
  //     running the protocol. Then flip to the EIS front end exactly as startEIS
  //     does (MUX -> EIS, reed closed, AD5941 idle, fan off). ---
  bool wasInSequence = inSequence;
  shutdownSystem();
  inSequence = wasInSequence;          // restore: the protocol is still live
  delay(100);

#if EIS_KEEP_MAIN_RELAY_CLOSED
  digitalWrite(MAIN_RELAY_EN, HIGH);   // optional legacy shared-GND during EIS
#endif
  digitalWrite(MUX_SEL,       HIGH);   // route sense to the EIS board
  digitalWrite(REED_RELAY_EN, HIGH);   // connect EIS force lines to the battery
  digitalWrite(LED_EIS,       HIGH);
  delay(50);
  setFrequency(0.0f, 0);               // AD5941 idle (WG off), as startEIS leaves it
  digitalWrite(FAN_EN, LOW);           // fan off: switching noise corrupts the DFT
  fanRunOn = false;

  // --- Configure and run the sweep from this step's parameters, through the
  //     SHARED core (identical code to discrete EIS_SWEEP; tagged output). ---
  ProtocolStep &s = protocolSteps[stepIdx];
  numPoints        = s.eis_points;
  if (numPoints > MAX_POINTS) numPoints = MAX_POINTS;
  if (numPoints < 1)          numPoints = 1;
  currentStartFreq = s.eis_start_hz;
  currentStopFreq  = s.eis_stop_hz;
  generateSweepFreqs();
  compiledFreq = -1.0f;

  seqEisAbort = false;
  eisDelay(SEQ_EIS_PRESETTLE_MS);       // abortable: host 's' ends the run here

  if (!seqEisAbort) {
    eisState = EIS_SWEEP;               // so the core's STOP/break checks behave
    runSweepCore(true, stepIdx);        // <-- the proven discrete sweep, tagged
  }
  eisState = EIS_IDLE;

  if (seqEisAbort) {
    // Host stop during the EIS step: same end state as the normal 's' handler.
    seqEisAbort = false;
    teardownEISHardware();
    Serial.println("MSG,*** MANUAL STOP *** (during interleaved EIS)");
    shutdownSystem();                   // relays open, fan run-on armed
    currentState = IDLE;
    lastStopTime = millis();
    loopDelay    = LOG_INTERVAL_MS;
    Serial.println("MSG,IDLE. Cooldown active.");
    return;
  }

  // --- Hardware handback: quiesce AD5941, open reed, sense back to ADS ---
  teardownEISHardware();
  digitalWrite(MAIN_RELAY_EN, LOW);    // keep force path open across the readback

  // (The sweep now runs the discrete core verbatim, which has no in-sweep thermal
  //  abort. The cell is unpowered during EIS; T2 is guarded before the step by
  //  the V_before read and after it by the normal safety tick once cycling
  //  resumes — matching how discrete EIS behaves.)

  // --- V_after + reconnect: verify the cell and (for cycler steps that follow)
  //     re-close the force path. verifyAndConnectBattery reads the OCV with the
  //     relay open first, so v_batt right after the call is the post-EIS OCV. ---
  bool battOk = verifyAndConnectBattery(computeSequenceMaxV() + 0.200f, true);
  float v_after = v_batt;
  Serial.print("EISV,AFTER,"); Serial.print(stepIdx); Serial.print(",");
  Serial.println(v_after, 4);
  Serial.print("MSG,[SEQ-EIS] Step "); Serial.print(stepIdx);
  Serial.print(" done. V_after="); Serial.println(v_after, 4);

  if (!battOk) {
    Serial.println("MSG,[SEQ-EIS] Aborted: battery verification failed after sweep.");
    shutdownSystem();
    currentState = FAULT;
    lastStopTime = millis();
    return;
  }

  // --- Advance the sequence. If the next step is another EIS step, startStep()
  //     parks it in SEQ_EIS and returns immediately, so the next sweep runs on
  //     the following loop() tick — no recursion into this function. ---
  advanceStep();
}

// -----------------------------------------------------------------------------
// EIS-H: EIS-mode main handler (replicates V9 loop(); state var renamed)
// -----------------------------------------------------------------------------
void handleEIS() {

  // Battery-temperature guard. Only effective between blocking measurements
  // (a full sweep runs to completion inside this function), but it catches a
  // hot cell during idle/continuous-test ticks.
  temp_t2 = readThermistor(T2_PIN);
  if (temp_t2 >= MAX_TEMP2_FAULT) {
    Serial.println("MSG,!!! FAULT: T2 OVER-TEMP DURING EIS !!!");
    teardownEIS();
    currentState = FAULT;
    lastStopTime = millis();
    return;
  }

  if (vinLockoutEnable && !vinOk) {      // refreshed by servicePower() every loop
    Serial.print("MSG,!!! FAULT: Input voltage low during EIS (");
    Serial.print(v_in, 2); Serial.println(" V) !!!");
    teardownEIS();
    currentState = FAULT;
    lastStopTime = millis();
    return;
  }

  // --- Serial command handling (line-based EIS host protocol) ---
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input.equalsIgnoreCase("EXIT") || input.equalsIgnoreCase("QUIT")) {
      teardownEIS();
      currentState = IDLE;
      lastStopTime = millis();
      Serial.println("MSG,[EIS] Exited EIS mode. Cycler IDLE (cooldown).");
      return;
    }
    else if (input.startsWith("START") && eisState == EIS_IDLE) {
      int p;
      float f1, f2;
      if (sscanf(input.c_str(), "START %d %f %f", &p, &f1, &f2) == 3) {
        numPoints = p;
        if (numPoints > MAX_POINTS) numPoints = MAX_POINTS;
        currentStartFreq = f1;
        currentStopFreq  = f2;
        Serial.printf("Settings updated: %d points, %.1f Hz to %.1f Hz\n",
                      numPoints, currentStartFreq, currentStopFreq);
      }
      generateSweepFreqs();
      eisState     = EIS_SWEEP;
      compiledFreq = -1.0f;
    }
    else if (input.equalsIgnoreCase("TEST") && eisState == EIS_IDLE) {
      eisState      = EIS_TEST;
      rcal_measured = false;
      compiledFreq  = -1.0f;
      lastTestTime  = 0;
      Serial.println("\nStarting 100Hz continuous test. Type 'STOP' to halt.");
    }
    else if (input.equalsIgnoreCase("STOP")) {
      eisState      = EIS_IDLE;
      rcal_measured = false;
      compiledFreq  = -1.0f;
      AD5940_WUPTCtrl(bFALSE);
      AD5940_AGPIOSet(AGPIO_Pin1);
      setFrequency(0.0f, 0);
      Serial.println("\n>>> STOPPED. RETURNED TO IDLE. <<<");
    }
  }

  // ----------------------------------------------------------------
  // SWEEP MODE (blocking; internal STOP checks inside runDFT)
  // ----------------------------------------------------------------
  if (eisState == EIS_SWEEP) {
    runSweepCore(false, -1);   // shared core; raw V9 output for the standalone host
  }

  // ----------------------------------------------------------------
  // TEST MODE — RCAL once at 100Hz, then continuous battery readings
  // ----------------------------------------------------------------
  if (eisState == EIS_TEST) {

    if (!rcal_measured) {
      Serial.println("Calibrating RCAL at 100Hz... waiting 5s for MUX.");
      AD5940_AGPIOClr(AGPIO_Pin1);
      delay(15000);
      stored_rcal   = runDFT(100.0f, 0x4, 0);
      rcal_measured = true;
      AD5940_AGPIOSet(AGPIO_Pin1);
      Serial.println("RCAL done. Continuous battery readings:");
      Serial.println("Real(Ohm),Imaginary(Ohm),Magnitude(Ohm),Phase(Deg)");
      lastTestTime = millis();
    }

    if (millis() - lastTestTime >= 500) {
      lastTestTime = millis();
      ComplexData bat = runDFT(100.0f, 0x0, 1 << 0);
      printImpedance(100.0f, bat, stored_rcal);
    }
  }
}