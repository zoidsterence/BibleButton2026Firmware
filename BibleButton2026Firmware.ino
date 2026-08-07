#include <ArduinoSound.h>
// #include <ArduinoZero.h>
#include <SD.h>
#include <SPI.h>
#include "ButtonMash.h"
#include <ArduinoLowPower.h>

#define WATCHDOG
#define SLEEPACTIVE

#define DEBUG

#ifdef DEBUG
#define DISABLE_DEEP_SLEEP 0
#define KEEP_USB_ATTACHED_IN_SLEEP 0
#define LOG_SET_STATE_CACHE 1
#else
#define DISABLE_DEEP_SLEEP 0
#define KEEP_USB_ATTACHED_IN_SLEEP 0
#define LOG_SET_STATE_CACHE 0
#endif

#define _AMP_EN           20
#define _SDPin            SDCARD_SS_PIN
#define SD_CARD_EN        6                  // MKR Zero D6 / PA20
#define SD_CARD_EN_ON     LOW
#define SD_CARD_EN_OFF    HIGH
#define _modePin          7
#define _volumePin        5
#define _playPin          17
#define DOUBLE_PRESS_TIME 700
#define HOLD_TIME         1200
#define SLEEP_TIMEOUT     10000UL
#define SLEEP_TIMEOUT_L   5000UL
#define DEEP_SLEEP_SLICE_MS 5000UL
#define WDT_RESET_TIME    WDT_CONFIG_PER_16K
#define SERIAL_ATTACH_WAIT_MS 1000UL
#define AMP_EN_ACTIVE_HIGH 1

#ifdef DEBUG
#define LATENCY_LOGGING 1
#else
#define LATENCY_LOGGING 0
#endif

#define LATENCY_LOG_MIN_MS 100.0f

#if LATENCY_LOGGING
struct FunctionLatencyScope {
  const char* functionName;
  uint32_t startUs;

  explicit FunctionLatencyScope(const char* name)
    : functionName(name), startUs(micros()) {}

  ~FunctionLatencyScope() {
    uint32_t elapsedUs = micros() - startUs;
    float elapsedMs = ((float)elapsedUs) / 1000.0f;
    bool inIsr = (SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk) != 0;
    if (!inIsr && elapsedMs >= LATENCY_LOG_MIN_MS && Serial) {
      Serial.print("LATENCY ");
      Serial.print(functionName);
      Serial.print(": ");
      Serial.print(elapsedMs, 3);
      Serial.println(" ms");
    }
  }
};

#define FUNCTION_LATENCY_SCOPE() FunctionLatencyScope _functionLatencyScope(__FUNCTION__)
#else
#define FUNCTION_LATENCY_SCOPE() do {} while (0)
#endif

#define I2S_LRC_PIN 3
#define I2S_BCLK_PIN 2
#define I2S_DIN_PIN 21

uint8_t protectedPinSetup[10] = {4,15,I2S_LRC_PIN,I2S_BCLK_PIN,I2S_DIN_PIN,_AMP_EN,_modePin,_volumePin,_playPin,SD_CARD_EN};
uint8_t volume_settings[7] = {15,30,45,60,75,90,100};
const uint8_t DEFAULT_VOLUME_SETTING_IDX = 5; // level 6 of 7; second loudest first-boot default
uint8_t volume_setting_idx = DEFAULT_VOLUME_SETTING_IDX;

const String lib_path_prefix = "4_lib";
const String version_path_prefix = "1_vers";
const String mode_path_prefix = "2_modes";
const String sets_path_prefix = "3_sets";
const String hornPath = "horn.wav";
const String state_path_prefix = "/state";
const String active_version_state_file = "/avers.txt";
const String active_mode_state_file = "/amode.txt";
const String active_set_state_file = "/aset.txt";

String version_path_name;
String mode_path_name;
String set_path_name;
String file_name;
String FilePath;

int16_t num_versions = -1;
int16_t num_modes = -1;
int16_t num_sets = -1;
uint16_t numAudioFiles = 0;

uint16_t curr_version = 0;
uint16_t curr_mode = 0;
uint16_t curr_set = 0;

// curr_file_idx is zero-based and always means "next file to play" in the current active set.
uint16_t curr_file_idx = 0;
int16_t curr_file = -1;
uint16_t last_played_idx = 0;
bool has_last_played = false;

Mash playButton;
Mash volumeButton;
Mash modeButton;

unsigned long idleTime = 0;
volatile bool justWoke = false;
volatile uint8_t buttonInterruptMaskIsr = 0;
uint8_t buttonInterruptMaskMain = 0;
volatile bool retryFlag = false;
bool wakePrintPending = false;
bool isPlaying = false;
bool isPaused = false;
bool hornPlaying = false;
bool resetCausePrinted = false;
bool startupSelectionPrintPending = false;
bool audioTransitionBusy = false;
bool pendingSinglePress = false;
bool playbackCompleteHandled = false;
bool wakeSinglePressFallbackPending = false;
uint32_t currentTrackDurationMs = 0;
uint8_t endFadeLastVolume = 255;
bool endFadeActive = false;
bool endMuteHoldActive = false;
unsigned long endMuteHoldUntilMs = 0;
uint8_t wakeSinglePressFallbackMask = 0;
unsigned long wakeSinglePressFallbackArmMs = 0;

const uint32_t END_FADE_MS = 400UL;
const uint32_t END_MUTE_HOLD_MS = 60UL;
const uint32_t END_HARD_ZERO_TAIL_MS = 8UL;
const uint32_t END_FADE_MIN_TRACK_MS = END_FADE_MS + END_HARD_ZERO_TAIL_MS + 50UL;

const uint8_t BUTTON_INT_MASK_PLAY = 1 << 0;
const uint8_t BUTTON_INT_MASK_VOLUME = 1 << 1;
const uint8_t BUTTON_INT_MASK_MODE = 1 << 2;
const uint8_t BUTTON_INT_MASK_ANY = 1 << 7;

struct StateSaveQueueItem {
  String path;
  uint16_t value;
};

struct SetPlaybackStateCacheItem {
  uint8_t contentVersionOneBased = 0;
  uint8_t modeOneBased = 0;
  uint8_t setOneBased = 0;
  uint16_t nextFileOneBased = 1;
  bool valid = false;
  bool dirty = false;
};

const uint8_t STATE_SAVE_QUEUE_CAPACITY = 30;
StateSaveQueueItem stateSaveQueue[STATE_SAVE_QUEUE_CAPACITY];
uint8_t stateSaveQueueCount = 0;

const uint8_t SET_PLAYBACK_CACHE_CAPACITY = 48;
SetPlaybackStateCacheItem setPlaybackCache[SET_PLAYBACK_CACHE_CAPACITY];

unsigned long lastAudioTransitionMs = 0;
unsigned long pendingSinglePressMs = 0;
unsigned long lastButtonPressMs = 0;
bool hasLastButtonPressMs = false;
unsigned long lastSkipStopAttemptMs = 0;
unsigned long lastUserInputActivityMs = 0;
unsigned long lastStateSaveAttemptMs = 0;

const unsigned long AUDIO_TRANSITION_COOLDOWN_MS = 800UL;
const unsigned long PENDING_SINGLE_PRESS_MAX_AGE_MS = 1200UL;
const unsigned long SKIP_STOP_RETRY_MS = 180UL;
const unsigned long STATE_SAVE_QUIET_WINDOW_MS = 250UL;
const unsigned long STATE_SAVE_MIN_INTERVAL_MS = 200UL;
const unsigned long STATE_SAVE_IDLE_BEFORE_WRITE_MS = 3000UL;
const unsigned long STATE_FILE_COMPACT_THRESHOLD_BYTES = 256UL;
const unsigned long WAKE_SINGLE_PRESS_FALLBACK_DELAY_MS = 80UL;

unsigned long playStartTime = 0;
unsigned long playDuration = 0;
unsigned long sleep_timout = 0;

int vol = volume_settings[volume_setting_idx];
SDWaveFile waveFile = SDWaveFile(NULL);
File root;

struct WavFormatInfo;

// Forward declarations added for reliable Arduino IDE compilation across environments.
void PressUpCallback();
void DoublePressUpCallback();
void TriplePressUpCallback();
void PressAndHoldDownCallback();
void VolHoldCallback();
void VolChangeCallBack();
void ModeHoldCallback();
void ModePressUpCallback();
void ampOn();
void ampOff();
void wakeUp();
void applyCurrentSelectionPaths();
void logActiveSelection(const char* prefix);
void logPersistedActiveSelection(const char* prefix);
void myPlaySelect(String path);
const char* basenameOnly(const char* path);
bool hasWavExtension(const char* name);
int countAudioFiles(String path);
bool resolveExistingPathLowerThenUpper(const String& preferredLowerPath, String* outResolvedPath);
bool parseNumericWavIndex(const char* name, uint16_t* outIndex);
String audioPathForIndex(const String& basePath, uint16_t zeroBasedIndex);
bool resolveExistingPlayableIndex(const String& basePath, uint16_t desiredZeroBased, uint16_t* resolvedZeroBased);
bool findAnyWavPathInDir(const String& basePath, String* outPath);
bool directoryHasPlayableWav(const String& basePath);
bool ensurePlayableSelection();
void ensureStateDir();
uint16_t readUIntFile(const String& path, uint16_t defaultValue);
bool writeUIntFile(const String& path, uint16_t value);
bool isWebModeMirroredToKJV(uint16_t version, uint16_t mode);
uint16_t resolveContentVersionForSet(uint16_t version, uint16_t mode, uint16_t set);
String getPlayableBasePathForCurrentSet();
String stateFilePathFor(uint16_t version, uint16_t mode, uint16_t set);
String legacyStateFilePathFor(uint16_t version, uint16_t mode, uint16_t set);
String stateFilePathForContentKey(uint8_t contentVersionOneBased, uint8_t modeOneBased, uint8_t setOneBased);
void saveActiveSelection();
void loadActiveSelection();
int16_t getNumFilesForCurrentSet();
void loadPositionForCurrentSet();
void savePositionForCurrentSet();
void playCurrentStaticIndexAndAdvance();
void preSleepRoutineWithoutI2SStop();
void preSleepRoutine();
void postWakeRoutine();
bool restoreAfterDeepSleep();
void printSdTree(const String& path, uint8_t depth);
void printResetCause();
void idleSleepSlice();
void sleepFiveSecondsOnSdFailure();
bool clearI2SForTrackChangeIfActive();
bool stopI2SIfActive();
bool tryEnterAudioTransition();
void leaveAudioTransition();
void queuePendingSinglePress();
void servicePendingSinglePress();
void armWakeSinglePressFallback(uint8_t interruptMask);
void clearWakeSinglePressFallback(uint8_t interruptMask);
void serviceWakeSinglePressFallback();
void runSinglePressAction();
bool ensureBackendStoppedForTransition();
void logPressInterval(const char* pressName);
bool enqueueStateSave(const String& path, uint16_t value);
void removeQueuedStateSaveByPath(const String& path);
bool hasPendingStateSaves();
bool serviceStateSaveQueue();
bool flushStateSaveQueueBeforeSleep();
bool buildSetPlaybackCacheKey(uint16_t version, uint16_t mode, uint16_t set, uint8_t* outContentVersionOneBased, uint8_t* outModeOneBased, uint8_t* outSetOneBased);
int16_t findSetPlaybackCacheIndex(uint8_t contentVersionOneBased, uint8_t modeOneBased, uint8_t setOneBased);
int16_t findOrCreateSetPlaybackCacheIndex(uint8_t contentVersionOneBased, uint8_t modeOneBased, uint8_t setOneBased);
bool getCachedSetPlaybackState(uint16_t version, uint16_t mode, uint16_t set, uint16_t* outNextFileOneBased);
void setCachedSetPlaybackState(uint16_t version, uint16_t mode, uint16_t set, uint16_t nextFileOneBased, bool markDirty);
void queueDirtyCachedSetStatesForSave();
void serviceButtonsOnce();
bool isAnyButtonPressActiveNow();
bool isAnyButtonPhysicallyPressedNow();
uint8_t consumeButtonInterruptMaskIsr();
uint8_t consumeButtonInterruptMaskMain();
void consumeButtonInterruptMaskIntoMain();
bool consumeButtonInterruptEvent();
bool hasRecentInputActivity();
void queueActiveSelectionSave();
void queueCurrentPositionSave();
bool getWavDurationMs(const String& resolvedPath, uint32_t* outDurationMs);
bool getWavFormatInfo(const String& resolvedPath, WavFormatInfo* outInfo);
static void syncWatchdog();
void watchdogSetup();
void watchdogReset();
void watchdogDisable();

struct AudioDirScanResult {
  uint16_t wavCount = 0;       // Number of .wav files found
  uint16_t numericCount = 0;   // Number of files like 1.wav, 2.wav, 3.wav
  uint16_t maxIndex = 0;       // Highest numeric filename found
  uint16_t firstMissing = 0;   // First missing numeric file, if any
  bool contiguous = true;      // True if 1.wav ... maxIndex.wav all exist
  bool valid = false;
  uint32_t elapsedMs = 0;
};

struct CachedAudioDir {
  String path;
  AudioDirScanResult result;
  bool valid = false;
};

struct WavFormatInfo {
  uint16_t audioFormat = 0;
  uint16_t numChannels = 0;
  uint32_t sampleRate = 0;
  uint32_t byteRate = 0;
  uint16_t blockAlign = 0;
  uint16_t bitsPerSample = 0;
  uint32_t dataSize = 0;
  uint32_t durationMs = 0;
};

CachedAudioDir activeSetCache;

const char* basenameOnly(const char* path)
{
  FUNCTION_LATENCY_SCOPE();
  if (!path) return "";

  const char* slash1 = strrchr(path, '/');
  const char* slash2 = strrchr(path, '\\');

  const char* slash = slash1;
  if (slash2 && (!slash1 || slash2 > slash1)) {
    slash = slash2;
  }

  return slash ? slash + 1 : path;
}

bool hasWavExtension(const char* name)
{
  FUNCTION_LATENCY_SCOPE();
  if (!name) return false;

  const char* base = basenameOnly(name);
  size_t len = strlen(base);

  if (len < 5) return false; // At least "1.wav"

  const char* ext = base + len - 4;

  return ext[0] == '.' &&
        (ext[1] == 'w' || ext[1] == 'W') &&
        (ext[2] == 'a' || ext[2] == 'A') &&
        (ext[3] == 'v' || ext[3] == 'V');
}

bool resolveExistingPathLowerThenUpper(const String& preferredLowerPath, String* outResolvedPath)
{
  FUNCTION_LATENCY_SCOPE();
  if (!outResolvedPath) return false;

  *outResolvedPath = preferredLowerPath;

  if (SD.exists(preferredLowerPath.c_str())) {
    return true;
  }

  String upperPath = preferredLowerPath;
  upperPath.toUpperCase();

  if (SD.exists(upperPath.c_str())) {
    *outResolvedPath = upperPath;
    return true;
  }

  return false;
}

int countAudioFiles(String path){
  FUNCTION_LATENCY_SCOPE();
  numAudioFiles = 0;
  //SerialUSB.print("Counting files at: ");
  //SerialUSB.println(path);

  String resolvedPath = path;
  if (!resolveExistingPathLowerThenUpper(path, &resolvedPath)) {
    return 0;
  }

  File root = SD.open(resolvedPath.c_str());
  if (!root || !root.isDirectory()) {
    return 0;
  }

  File entry =  root.openNextFile();

  while (entry){
#ifdef WATCHDOG
    watchdogReset();
#endif
    while(entry.isDirectory()){
#ifdef WATCHDOG
      watchdogReset();
#endif
      //SerialUSB.print("Directory: ");
      //SerialUSB.println(entry.name());
      entry = root.openNextFile();
      //delay(1);
    }

    // Directory list may end while skipping folders.
    if (!entry) {
      break;
    }

    //String entryName = String(entry.name());
    ////SerialUSB.print("File: ");
    ////SerialUSB.println(entry.name());
    if (hasWavExtension(entry.name())){
      numAudioFiles++; 
    }
    entry.close();
    entry = root.openNextFile();
  }
  //SerialUSB.print(numAudioFiles);
  //SerialUSB.println(" audio files found");
  //delay(10);
  return numAudioFiles;
}


// Returns true only for names like:
// 1.wav
// 23.WAV
// 1000.wav
//
// Returns false for:
// Horn.WAV
// intro.wav
// v1.wav
// s3.wav
bool parseNumericWavIndex(const char* name, uint16_t* outIndex)
{
  FUNCTION_LATENCY_SCOPE();
  if (!outIndex) return false;
  *outIndex = 0;

  if (!hasWavExtension(name)) return false;

  const char* base = basenameOnly(name);
  size_t len = strlen(base);

  // Length excluding ".wav"
  size_t stemLen = len - 4;
  if (stemLen == 0) return false;

  uint32_t value = 0;

  for (size_t i = 0; i < stemLen; i++) {
    char c = base[i];

    if (c < '0' || c > '9') {
      return false;
    }

    value = value * 10 + (uint32_t)(c - '0');

    if (value > 65535) {
      return false;
    }
  }

  if (value == 0) {
    return false;
  }

  *outIndex = (uint16_t)value;
  return true;
}

String audioPathForIndex(const String& basePath, uint16_t zeroBasedIndex)
{
  FUNCTION_LATENCY_SCOPE();
  return basePath + "/" + String(zeroBasedIndex + 1) + ".wav";
}

bool resolveExistingPlayableIndex(const String& basePath, uint16_t desiredZeroBased, uint16_t* resolvedZeroBased)
{
  FUNCTION_LATENCY_SCOPE();

  if (!resolvedZeroBased) return false;

  String resolvedBasePath = basePath;
  if (!resolveExistingPathLowerThenUpper(basePath, &resolvedBasePath)) {
    return false;
  }

  const uint16_t maxAttempts = 20;
  uint32_t probeIndex = desiredZeroBased;

  for (uint16_t attempt = 0; attempt < maxAttempts; attempt++, probeIndex++) {
#ifdef WATCHDOG
    watchdogReset();
#endif

    if (probeIndex > UINT16_MAX) {
      break;
    }

    String candidatePath = audioPathForIndex(resolvedBasePath, (uint16_t)probeIndex);

    if (SD.exists(candidatePath.c_str())) {
      *resolvedZeroBased = (uint16_t)probeIndex;
      return true;
    }
  }

  return false;
}

bool findAnyWavPathInDir(const String& basePath, String* outPath)
{
  FUNCTION_LATENCY_SCOPE();
  if (!outPath) return false;

  String resolvedBasePath = basePath;
  if (!resolveExistingPathLowerThenUpper(basePath, &resolvedBasePath)) {
    return false;
  }

  File dir = SD.open(resolvedBasePath.c_str());
  if (!dir || !dir.isDirectory()) {
    return false;
  }

  for (File entry = dir.openNextFile(); entry; entry = dir.openNextFile()) {
#ifdef WATCHDOG
    watchdogReset();
#endif
    if (entry.isDirectory()) {
      entry.close();
      continue;
    }

    String entryName = String(entry.name());
    bool isWav = hasWavExtension(entryName.c_str());
    entry.close();

    if (!isWav) {
      continue;
    }

    *outPath = resolvedBasePath + "/" + entryName;
    return true;
  }

  return false;
}

void setup() {
  FUNCTION_LATENCY_SCOPE();
  #ifdef DEBUG
  Serial.begin(115200);

  
  uint32_t serialStart = millis();
  while (!Serial && millis() - serialStart < SERIAL_ATTACH_WAIT_MS) {
    delay(10);
  }

  if (Serial) {
    printResetCause();
    resetCausePrinted = true;
  }
  #endif

  // SD card rail is switched by PA18 and is active-low on this hardware.
  pinMode(SD_CARD_EN, OUTPUT);
  digitalWrite(SD_CARD_EN, SD_CARD_EN_ON);
  delay(2);

  while (!SD.begin(_SDPin)) {
    #ifdef DEBUG
    Serial.println("ERROR: SD.begin failed; waiting for SD card.");
    #endif
    sleepFiveSecondsOnSdFailure();
  }

  root = SD.open("/");

  num_versions = countAudioFiles(version_path_prefix);
  num_modes = countAudioFiles(mode_path_prefix);
  if (num_versions <= 0) num_versions = 1;
  if (num_modes <= 0) num_modes = 1;

  AudioOutI2S.volume(vol);
  pinMode(_AMP_EN, OUTPUT);
  pinMode(_playPin, INPUT_PULLUP);
  pinMode(_volumePin, INPUT_PULLUP);
  pinMode(_modePin, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);
  ampOn();

  playButton.DebounceDelay(50);
  modeButton.DebounceDelay(50);
  volumeButton.DebounceDelay(50);

  modeButton.Attach(_modePin,true);
  volumeButton.Attach(_volumePin, true);
  playButton.Attach(_playPin, true);

  // Buttons are active-low with INPUT_PULLUP; wake on press edge.
  LowPower.attachInterruptWakeup(_playPin, wakeUp, FALLING);
  LowPower.attachInterruptWakeup(_volumePin, wakeUp, FALLING);
  LowPower.attachInterruptWakeup(_modePin, wakeUp, FALLING);
  
  playButton.HoldInterval(HOLD_TIME);
  playButton.DoublePressInterval(DOUBLE_PRESS_TIME);
  volumeButton.HoldInterval(HOLD_TIME);
  volumeButton.DoublePressInterval(0);
  modeButton.HoldInterval(HOLD_TIME);
  modeButton.DoublePressInterval(0);

  // Preserve original button behavior.
  playButton.OnPressUp(PressUpCallback);
  playButton.OnDoublePressUp(DoublePressUpCallback);
  playButton.OnTriplePressUp(TriplePressUpCallback);
  playButton.OnPressAndHoldDown(PressAndHoldDownCallback);

  volumeButton.OnPressAndHoldDown(VolHoldCallback);
  volumeButton.OnPressUp(VolChangeCallBack);

  modeButton.OnPressAndHoldDown(ModeHoldCallback);
  modeButton.OnPressUp(ModePressUpCallback);

  idleTime = millis();
  sleep_timout = SLEEP_TIMEOUT_L;
  lastUserInputActivityMs = millis();
  lastStateSaveAttemptMs = 0;

  for (int pin = 0; pin <= 21; pin++) {
    bool skip = false;
    for (int i = 0; i < sizeof(protectedPinSetup)/sizeof(protectedPinSetup[0]); i++) {
      if (pin == protectedPinSetup[i]) {
        skip = true;
        break;
      }
    }

    if (!skip) {
      pinMode(pin, OUTPUT);
      digitalWrite(pin, LOW);
    }
  }

  ensureStateDir();
  loadActiveSelection();
  applyCurrentSelectionPaths();
  startupSelectionPrintPending = true;
  if (Serial) {
    logActiveSelection("ACTIVE SELECTION AFTER POWER UP");
    logPersistedActiveSelection("PERSISTED ACTIVE SELECTION AFTER POWER UP");
    startupSelectionPrintPending = false;
  }
  
  if (!ensurePlayableSelection()) {
    #ifdef DEBUG
    Serial.println("WARN: no playable selection found during startup.");
    #endif
  }
  loadPositionForCurrentSet();

  #ifdef WATCHDOG
  watchdogSetup();
  watchdogReset();
  #endif

  AudioOutI2S.volume(volume_settings[volume_setting_idx]);

  #ifdef DEBUG
  Serial.println("SETUP COMPLETE");
  #endif
}

bool directoryHasPlayableWav(const String& basePath)
{
  FUNCTION_LATENCY_SCOPE();
  uint16_t resolved = 0;
  if (resolveExistingPlayableIndex(basePath, 0, &resolved)) {
    return true;
  }

  String fallbackPath;
  if (findAnyWavPathInDir(basePath, &fallbackPath)) {
    return true;
  }

  return false;
}

bool ensurePlayableSelection()
{
  FUNCTION_LATENCY_SCOPE();
  applyCurrentSelectionPaths();
  if (directoryHasPlayableWav(getPlayableBasePathForCurrentSet())) {
    return true;
  }

  uint16_t originalVersion = curr_version;
  uint16_t originalMode = curr_mode;
  uint16_t originalSet = curr_set;

  for (uint16_t v = 0; v < (uint16_t)num_versions; v++) {
#ifdef WATCHDOG
    watchdogReset();
#endif
    for (uint16_t m = 0; m < (uint16_t)num_modes; m++) {
#ifdef WATCHDOG
      watchdogReset();
#endif
      String tempModePath = "/m" + (String)(m + 1);
      int16_t setsInMode = countAudioFiles(sets_path_prefix + tempModePath);
      if (setsInMode <= 0) {
        continue;
      }

      for (uint16_t s = 0; s < (uint16_t)setsInMode; s++) {
#ifdef WATCHDOG
        watchdogReset();
#endif
        curr_version = v;
        curr_mode = m;
        curr_set = s;
        applyCurrentSelectionPaths();

        String basePath = getPlayableBasePathForCurrentSet();
        if (directoryHasPlayableWav(basePath)) {
          #ifdef DEBUG
          Serial.println("Found playable startup selection:");
          Serial.println(basePath);
          #endif
          return true;
        }
      }
    }
  }

  curr_version = originalVersion;
  curr_mode = originalMode;
  curr_set = originalSet;
  applyCurrentSelectionPaths();
  return false;
}

void loop() {
  FUNCTION_LATENCY_SCOPE();

  #ifdef DEBUG
  // If host serial connected late, print reset cause once from loop.
  if (!resetCausePrinted && Serial) {
    printResetCause();
    resetCausePrinted = true;
  }
  #endif

  #ifdef WATCHDOG
  watchdogReset();
  #endif

  // Short heartbeat blink while awake (non-blocking).
  static unsigned long blinkStartMs = 0;
  static bool blinkActive = false;
  unsigned long nowMs = millis();

  if (!blinkActive && (nowMs - blinkStartMs) >= 1000UL) {
    digitalWrite(LED_BUILTIN, LOW);
    blinkActive = true;
    blinkStartMs = nowMs;
  }

  if (blinkActive && (nowMs - blinkStartMs) >= 25UL) {
    digitalWrite(LED_BUILTIN, HIGH);
    blinkActive = false;
  }

  if (justWoke) {
    digitalWrite(LED_BUILTIN, HIGH);
    wakePrintPending = true;
    justWoke = false;
  }

  if (wakePrintPending && Serial) {
    Serial.println("WAKEUP");
    wakePrintPending = false;
  }

  if (startupSelectionPrintPending && Serial) {
    logActiveSelection("ACTIVE SELECTION AFTER POWER UP");
    logPersistedActiveSelection("PERSISTED ACTIVE SELECTION AFTER POWER UP");
    startupSelectionPrintPending = false;
  }

  if(num_sets < 0){
    #ifdef DEBUG
    Serial.println("COUNTING SETS");
    #endif
    applyCurrentSelectionPaths();
    num_sets = countAudioFiles(sets_path_prefix + mode_path_name);
    if(num_sets <= 0) num_sets = 1;
    #ifdef DEBUG
    Serial.print("NUM SETS: ");
    Serial.println(num_sets);
    #endif
  }

  applyCurrentSelectionPaths();

  playButton.Update();
  modeButton.Update();
  volumeButton.Update();
  consumeButtonInterruptMaskIntoMain();
  servicePendingSinglePress();
  serviceWakeSinglePressFallback();

  if (isAnyButtonPhysicallyPressedNow()) {
    lastUserInputActivityMs = millis();
  }

  if (endMuteHoldActive && millis() >= endMuteHoldUntilMs) {
    endMuteHoldActive = false;
  }

  if (AudioOutI2S.isPlaying()) {
    if (endFadeActive && currentTrackDurationMs > 0) {
      uint32_t elapsedMs = millis() - playStartTime;

      if (elapsedMs < currentTrackDurationMs) {
        uint32_t remainingMs = currentTrackDurationMs - elapsedMs;
        if (remainingMs <= END_HARD_ZERO_TAIL_MS) {
          if (endFadeLastVolume != 0) {
            AudioOutI2S.volume(0);
            endFadeLastVolume = 0;
          }
        } else if (remainingMs < END_FADE_MS) {
          uint8_t baseVolume = volume_settings[volume_setting_idx];
          uint8_t fadeVolume = (uint8_t)(((uint32_t)baseVolume * remainingMs) / END_FADE_MS);

          if (fadeVolume != endFadeLastVolume) {
            AudioOutI2S.volume(fadeVolume);
            endFadeLastVolume = fadeVolume;
          }
        }
      }
    }

    if (millis() - playStartTime >= playDuration) {
      #ifdef DEBUG
      if (!playbackCompleteHandled) {
        Serial.println("PLAYBACK COMPLETE");
      }
      #endif

      playbackCompleteHandled = true;
      isPlaying = false;
      isPaused = false;
      hornPlaying = false;
      endFadeActive = false;
      endFadeLastVolume = 255;
      endMuteHoldActive = true;
      endMuteHoldUntilMs = millis() + END_MUTE_HOLD_MS;
      AudioOutI2S.volume(0);
    }
    idleSleepSlice();
  }
#ifdef SLEEPACTIVE
  else{
    // Once backend playback is no longer active, do not let a stale/future
    // idleTime (from WAV duration metadata) block save/sleep progression.
    if (millis() < idleTime) {
      idleTime = millis();
    }

    bool idleWindowElapsed = millis() >= idleTime;
    if (idleWindowElapsed
      && (millis() - idleTime > sleep_timout)
      && !endMuteHoldActive
      && !isAnyButtonPhysicallyPressedNow()){
      sleep_timout = SLEEP_TIMEOUT;
#if DISABLE_DEEP_SLEEP
      idleTime = millis();
#else

  queueDirtyCachedSetStatesForSave();

  if (hasPendingStateSaves()) {
    if (!flushStateSaveQueueBeforeSleep()) {
      idleTime = millis();
      sleep_timout = SLEEP_TIMEOUT_L;
      idleSleepSlice();
      return;
    }
  }

  // If a press happened during save/flush, abort sleep and let callbacks run.
  serviceButtonsOnce();
  if (isAnyButtonPhysicallyPressedNow() || consumeButtonInterruptEvent()) {
    lastUserInputActivityMs = millis();
    idleTime = millis();
    sleep_timout = SLEEP_TIMEOUT_L;
    idleSleepSlice();
    return;
  }

  if (Serial) {
    logActiveSelection("ACTIVE SELECTION BEFORE SLEEP");
    logPersistedActiveSelection("PERSISTED ACTIVE SELECTION BEFORE SLEEP");
    Serial.println("SLEEP");
    Serial.flush();
  }
  preSleepRoutine();
  #ifdef WATCHDOG
  watchdogDisable();
  #endif

  LowPower.deepSleep();//DEEP_SLEEP_SLICE_MS);
  postWakeRoutine();
#ifdef WATCHDOG
  watchdogSetup();
  watchdogReset();
#endif
  // Wake marker/state update only; avoid heavy or blocking work here.
  justWoke = true;
  digitalWrite(LED_BUILTIN, HIGH);

  idleTime = millis();
  sleep_timout = SLEEP_TIMEOUT_L;
#endif
    }
    idleSleepSlice();
  }
#else
  idleSleepSlice();
#endif
}

bool stopI2SIfActive(){
  FUNCTION_LATENCY_SCOPE();

  bool backendActive = AudioOutI2S.isPlaying() || AudioOutI2S.isPaused();

  if (!backendActive) {
    #ifdef DEBUG
    Serial.println("I2S already stopped");
    #endif
    return false;
  }

  #ifdef WATCHDOG
  watchdogReset();
  #endif

  #ifdef DEBUG
    Serial.println("Backend is active, stopping I2S");
    #endif
  uint32_t stopStartUs = micros();
  AudioOutI2S.stop();
  delay(10);
  uint32_t stopElapsedUs = micros() - stopStartUs;

  #ifdef DEBUG
  Serial.print("I2S STOP LATENCY: ");
  Serial.print(((float)stopElapsedUs) / 1000.0f, 3);
  Serial.println(" ms");
  #endif

  bool backendStillActive = AudioOutI2S.isPlaying() || AudioOutI2S.isPaused();
  if (backendStillActive) {
    #ifdef DEBUG
    Serial.println("I2S stop requested but backend still active");
    Serial.println("Attempting preSleep/postWake recovery without stop");
    #endif

    preSleepRoutineWithoutI2SStop();
    postWakeRoutine();

    backendStillActive = AudioOutI2S.isPlaying() || AudioOutI2S.isPaused();
    if (backendStillActive) {
      #ifdef DEBUG
      Serial.println("Backend still active after preSleep/postWake recovery");
      #endif
      return false;
    }
  }

  #ifdef DEBUG
  Serial.println("I2S STOPPED");
  #endif

  return true;
}

bool clearI2SForTrackChangeIfActive(){
  FUNCTION_LATENCY_SCOPE();
  return stopI2SIfActive();
}

bool tryEnterAudioTransition(){
  FUNCTION_LATENCY_SCOPE();
  unsigned long nowMs = millis();

  if (audioTransitionBusy) {
    #ifdef DEBUG
    Serial.println("AUDIO TRANSITION BUSY");
    #endif
    return false;
  }

  if (nowMs - lastAudioTransitionMs < AUDIO_TRANSITION_COOLDOWN_MS) {
    #ifdef DEBUG
    Serial.println("AUDIO TRANSITION COOLDOWN");
    #endif
    return false;
  }

  audioTransitionBusy = true;
  return true;
}

void leaveAudioTransition(){
  FUNCTION_LATENCY_SCOPE();
  lastAudioTransitionMs = millis();
  audioTransitionBusy = false;
}

void queuePendingSinglePress(){
  FUNCTION_LATENCY_SCOPE();
  pendingSinglePress = true;
  pendingSinglePressMs = millis();
  #ifdef DEBUG
  Serial.println("QUEUED SINGLE PRESS RETRY");
  #endif
}

void servicePendingSinglePress(){
  FUNCTION_LATENCY_SCOPE();

  if (!pendingSinglePress) {
    return;
  }

  unsigned long nowMs = millis();

  if (nowMs - pendingSinglePressMs > PENDING_SINGLE_PRESS_MAX_AGE_MS) {
    pendingSinglePress = false;
    #ifdef DEBUG
    Serial.println("DROPPED STALE SINGLE PRESS RETRY");
    #endif
    return;
  }

  if (audioTransitionBusy) {
    return;
  }

  bool backendActive = AudioOutI2S.isPlaying() || AudioOutI2S.isPaused();
  if (backendActive || isPlaying || isPaused) {
    if (nowMs - lastSkipStopAttemptMs < SKIP_STOP_RETRY_MS) {
      return;
    }

    lastSkipStopAttemptMs = nowMs;

    #ifdef DEBUG
    Serial.println("DEFERRED SINGLE PRESS: retrying stop for skip");
    #endif

    if (!ensureBackendStoppedForTransition()) {
      return;
    }
  }

  if (nowMs - lastAudioTransitionMs < AUDIO_TRANSITION_COOLDOWN_MS) {
    return;
  }

  pendingSinglePress = false;
  #ifdef DEBUG
  Serial.println("RUNNING QUEUED SINGLE PRESS RETRY");
  #endif
  PressUpCallback();
}

void runSinglePressAction(){
  FUNCTION_LATENCY_SCOPE();

  if(isPlaying || isPaused || AudioOutI2S.isPlaying() || AudioOutI2S.isPaused()){
    if (!ensureBackendStoppedForTransition()) {
      queuePendingSinglePress();
      return;
    }
  }

  playCurrentStaticIndexAndAdvance(); // play next
}

bool ensureBackendStoppedForTransition(){
  FUNCTION_LATENCY_SCOPE();

  #ifdef DEBUG
  Serial.println("STOPPING PLAYBACK");
  #endif
  bool stopResult = stopI2SIfActive();
  #ifdef DEBUG
  if (!stopResult) {
    Serial.println("stopI2SIfActive returned false");
  }
  #endif

  bool backendStillActive = AudioOutI2S.isPlaying() || AudioOutI2S.isPaused();
  if (backendStillActive) {
    #ifdef DEBUG
    Serial.println("Backend still active after stop attempt; deferring transition");
    #endif
    isPlaying = AudioOutI2S.isPlaying();
    isPaused = AudioOutI2S.isPaused();
    return false;
  }

  isPlaying = false;
  isPaused = false;
  return true;
}

void logPressInterval(const char* pressName){
  FUNCTION_LATENCY_SCOPE();

  unsigned long nowMs = millis();

  #ifdef DEBUG
  if (hasLastButtonPressMs) {
    Serial.print("MS SINCE LAST PRESS (");
    Serial.print(pressName);
    Serial.print("): ");
    Serial.println(nowMs - lastButtonPressMs);
  } else {
    Serial.print("MS SINCE LAST PRESS (");
    Serial.print(pressName);
    Serial.println("): first");
  }
  #endif

  lastButtonPressMs = nowMs;
  hasLastButtonPressMs = true;
}

bool enqueueStateSave(const String& path, uint16_t value){
  FUNCTION_LATENCY_SCOPE();

  for (uint8_t i = 0; i < stateSaveQueueCount; i++) {
    if (stateSaveQueue[i].path == path) {
      stateSaveQueue[i].value = value;
      return true;
    }
  }

  if (stateSaveQueueCount < STATE_SAVE_QUEUE_CAPACITY) {
    stateSaveQueue[stateSaveQueueCount].path = path;
    stateSaveQueue[stateSaveQueueCount].value = value;
    stateSaveQueueCount++;
    return true;
  }

  for (uint8_t i = 1; i < STATE_SAVE_QUEUE_CAPACITY; i++) {
    stateSaveQueue[i - 1] = stateSaveQueue[i];
  }

  stateSaveQueue[STATE_SAVE_QUEUE_CAPACITY - 1].path = path;
  stateSaveQueue[STATE_SAVE_QUEUE_CAPACITY - 1].value = value;

  return true;
}

void removeQueuedStateSaveByPath(const String& path){
  FUNCTION_LATENCY_SCOPE();

  for (uint8_t i = 0; i < stateSaveQueueCount; ) {
    if (stateSaveQueue[i].path == path) {
      for (uint8_t j = i + 1; j < stateSaveQueueCount; j++) {
        stateSaveQueue[j - 1] = stateSaveQueue[j];
      }
      stateSaveQueueCount--;
      continue;
    }
    i++;
  }
}

bool hasPendingStateSaves(){
  FUNCTION_LATENCY_SCOPE();
  return stateSaveQueueCount > 0;
}

bool isAnyButtonPressActiveNow(){
  FUNCTION_LATENCY_SCOPE();

  // Rely on debounced button states here. Raw pin reads can be noisy and
  // falsely block both queued state writes and sleep entry.
  bool edgeOrStateActive =
    playButton.CurrentState != UnPressed ||
    modeButton.CurrentState != UnPressed ||
    volumeButton.CurrentState != UnPressed;

  return edgeOrStateActive;
}

bool isAnyButtonPhysicallyPressedNow(){
  FUNCTION_LATENCY_SCOPE();

  // Buttons are wired active-low with INPUT_PULLUP.
  return digitalRead(_playPin) == LOW
    || digitalRead(_modePin) == LOW
    || digitalRead(_volumePin) == LOW;
}

uint8_t consumeButtonInterruptMaskIsr(){
  FUNCTION_LATENCY_SCOPE();

  noInterrupts();
  uint8_t mask = buttonInterruptMaskIsr;
  buttonInterruptMaskIsr = 0;
  interrupts();

  return mask;
}

uint8_t consumeButtonInterruptMaskMain(){
  FUNCTION_LATENCY_SCOPE();

  uint8_t mask = buttonInterruptMaskMain;
  buttonInterruptMaskMain = 0;
  return mask;
}

void consumeButtonInterruptMaskIntoMain(){
  FUNCTION_LATENCY_SCOPE();

  uint8_t isrMask = consumeButtonInterruptMaskIsr();
  if (isrMask == 0) {
    return;
  }

  buttonInterruptMaskMain |= isrMask;
  lastUserInputActivityMs = millis();

  // Capture explicit wake source as fallback in case the press is released
  // before the debounced button state machine can process it.
  uint8_t explicitMask = isrMask & (BUTTON_INT_MASK_PLAY | BUTTON_INT_MASK_VOLUME | BUTTON_INT_MASK_MODE);
  if (explicitMask != 0) {
    armWakeSinglePressFallback(explicitMask);
  }
}

void armWakeSinglePressFallback(uint8_t interruptMask){
  FUNCTION_LATENCY_SCOPE();

  uint8_t explicitMask = interruptMask & (BUTTON_INT_MASK_PLAY | BUTTON_INT_MASK_VOLUME | BUTTON_INT_MASK_MODE);
  if (explicitMask == 0) {
    return;
  }

  wakeSinglePressFallbackMask |= explicitMask;
  wakeSinglePressFallbackArmMs = millis();
  wakeSinglePressFallbackPending = true;
}

void clearWakeSinglePressFallback(uint8_t interruptMask){
  FUNCTION_LATENCY_SCOPE();

  wakeSinglePressFallbackMask &= ~interruptMask;
  if (wakeSinglePressFallbackMask == 0) {
    wakeSinglePressFallbackPending = false;
  }
}

void serviceWakeSinglePressFallback(){
  FUNCTION_LATENCY_SCOPE();

  if (!wakeSinglePressFallbackPending) {
    return;
  }

  if (millis() - wakeSinglePressFallbackArmMs < WAKE_SINGLE_PRESS_FALLBACK_DELAY_MS) {
    return;
  }

  if (isAnyButtonPhysicallyPressedNow() || isAnyButtonPressActiveNow()) {
    return;
  }

  uint8_t mask = wakeSinglePressFallbackMask;
  wakeSinglePressFallbackMask = 0;
  wakeSinglePressFallbackPending = false;

  if (mask & BUTTON_INT_MASK_PLAY) {
    #ifdef DEBUG
    Serial.println("WAKE FALLBACK: PLAY SINGLE");
    #endif
    PressUpCallback();
    return;
  }

  if (mask & BUTTON_INT_MASK_VOLUME) {
    #ifdef DEBUG
    Serial.println("WAKE FALLBACK: VOLUME SINGLE");
    #endif
    VolChangeCallBack();
    return;
  }

  if (mask & BUTTON_INT_MASK_MODE) {
    #ifdef DEBUG
    Serial.println("WAKE FALLBACK: MODE SINGLE");
    #endif
    ModePressUpCallback();
    return;
  }
}

bool consumeButtonInterruptEvent(){
  FUNCTION_LATENCY_SCOPE();

  consumeButtonInterruptMaskIntoMain();

  return consumeButtonInterruptMaskMain() != 0;
}

bool hasRecentInputActivity(){
  FUNCTION_LATENCY_SCOPE();
  return (millis() - lastUserInputActivityMs) < STATE_SAVE_QUIET_WINDOW_MS;
}

bool serviceStateSaveQueue(){
  FUNCTION_LATENCY_SCOPE();

  if (!hasPendingStateSaves()) {
    return false;
  }

  if (isAnyButtonPhysicallyPressedNow() || consumeButtonInterruptEvent()) {
    lastUserInputActivityMs = millis();
    return false;
  }

  if (hasRecentInputActivity()) {
    return false;
  }

  if ((millis() - lastUserInputActivityMs) < STATE_SAVE_IDLE_BEFORE_WRITE_MS) {
    return false;
  }

  unsigned long nowMs = millis();
  if (nowMs - lastStateSaveAttemptMs < STATE_SAVE_MIN_INTERVAL_MS) {
    return false;
  }

  lastStateSaveAttemptMs = nowMs;

  // Skip costly rewrite if persisted value already matches queued value.
  uint16_t persistedValue = readUIntFile(stateSaveQueue[0].path, UINT16_MAX);
  if (persistedValue == stateSaveQueue[0].value) {
    for (uint8_t i = 1; i < stateSaveQueueCount; i++) {
      stateSaveQueue[i - 1] = stateSaveQueue[i];
    }

    stateSaveQueueCount--;
    #ifdef DEBUG
    Serial.println("SKIP SAVE: value unchanged");
    #endif
    return true;
  }

  bool ok = writeUIntFile(stateSaveQueue[0].path, stateSaveQueue[0].value);

  if (!ok) {
    // Keep item queued for retry regardless of failure reason.
    return false;
  }

  for (uint8_t i = 1; i < stateSaveQueueCount; i++) {
    stateSaveQueue[i - 1] = stateSaveQueue[i];
  }

  stateSaveQueueCount--;
  return ok;
}

bool flushStateSaveQueueBeforeSleep(){
  FUNCTION_LATENCY_SCOPE();

  while (hasPendingStateSaves()) {
    // Keep debounced button state current while flushing.
    serviceButtonsOnce();

    if (isAnyButtonPhysicallyPressedNow() || consumeButtonInterruptEvent()) {
      lastUserInputActivityMs = millis();
      return false;
    }

    // Bypass idle deferral policy during explicit pre-sleep flush.
    lastUserInputActivityMs = millis() - STATE_SAVE_IDLE_BEFORE_WRITE_MS;
    lastStateSaveAttemptMs = 0;

    if (!serviceStateSaveQueue()) {
      return false;
    }

    #ifdef WATCHDOG
    watchdogReset();
    #endif
  }

  return true;
}

void queueActiveSelectionSave(){
  FUNCTION_LATENCY_SCOPE();
  ensureStateDir();

  // Active selection should always represent the latest snapshot only.
  removeQueuedStateSaveByPath(state_path_prefix + active_version_state_file);
  removeQueuedStateSaveByPath(state_path_prefix + active_mode_state_file);
  removeQueuedStateSaveByPath(state_path_prefix + active_set_state_file);

  enqueueStateSave(state_path_prefix + active_version_state_file, curr_version);
  enqueueStateSave(state_path_prefix + active_mode_state_file, curr_mode);
  enqueueStateSave(state_path_prefix + active_set_state_file, curr_set);
}

void queueCurrentPositionSave(){
  FUNCTION_LATENCY_SCOPE();
  setCachedSetPlaybackState(curr_version, curr_mode, curr_set, curr_file_idx + 1, true);
  enqueueStateSave(stateFilePathFor(curr_version, curr_mode, curr_set), curr_file_idx + 1);
}

// One press: play the next file in the active static list.
void PressUpCallback(){
  FUNCTION_LATENCY_SCOPE();
  clearWakeSinglePressFallback(BUTTON_INT_MASK_PLAY);
  #ifdef DEBUG
  Serial.println("PLAY BUTTON SINGLE PRESS");
  #endif
  #ifdef WATCHDOG
  watchdogReset();
  #endif
  logPressInterval("PLAY SINGLE");
  idleTime = millis();

  if (!tryEnterAudioTransition()) {
    queuePendingSinglePress();
    return;
  }

  // if(isPaused){
  //   TriplePressUpCallback(); // resume
  //   return;
  // }

  runSinglePressAction();
  leaveAudioTransition();
}

// Double press: play the previous file in the active static list.
// Example: if 3.wav just played, double press plays 2.wav.
void DoublePressUpCallback()
{
  FUNCTION_LATENCY_SCOPE();
  clearWakeSinglePressFallback(BUTTON_INT_MASK_PLAY);
  #ifdef DEBUG
  Serial.println("PLAY BUTTON DOUBLE PRESS");
  #endif

  #ifdef WATCHDOG
  watchdogReset();
  #endif
  logPressInterval("PLAY DOUBLE");

  idleTime = millis();

  if (!tryEnterAudioTransition()) {
    return;
  }

  // if(isPaused){
  //   TriplePressUpCallback(); // resume
  //   return;
  // }

  if (isPlaying) {
    if (!ensureBackendStoppedForTransition()) {
      leaveAudioTransition();
      return;
    }
  }

  if (has_last_played) {
    if (last_played_idx > 0) {
      curr_file_idx = last_played_idx - 1;
    } else {
      curr_file_idx = 0;
    }
  } else {
    if (curr_file_idx > 1) {
      curr_file_idx -= 2;
    } else {
      curr_file_idx = 0;
    }
  }
 
  playCurrentStaticIndexAndAdvance();
  leaveAudioTransition();
}

// Triple press: pause if playing, resume if paused, otherwise replay the last file.
void TriplePressUpCallback(){
  FUNCTION_LATENCY_SCOPE();
  clearWakeSinglePressFallback(BUTTON_INT_MASK_PLAY);
  #ifdef DEBUG
  Serial.println("PLAY BUTTON TRIPLE PRESS");
  #endif
  #ifdef WATCHDOG
  watchdogReset();
  #endif
  logPressInterval("PLAY TRIPLE");
  //USBDevice.attach();
  idleTime = millis();

  if (!tryEnterAudioTransition()) {
    return;
  }

  if(hornPlaying) {
    leaveAudioTransition();
    return;
  }

  if(AudioOutI2S.isPlaying() || isPlaying){
    #ifdef DEBUG
    Serial.println("PAUSING PLAYBACK");
    #endif
    AudioOutI2S.pause();
    isPlaying = false;
    isPaused = true;
    leaveAudioTransition();
    return;
  }

  if(AudioOutI2S.isPaused() || isPaused){
    #ifdef DEBUG
    Serial.println("RESUMING PLAYBACK");
    #endif
    AudioOutI2S.resume();
    isPlaying = true;
    isPaused = false;
    playStartTime = millis();
    leaveAudioTransition();
    return;
  }

  if(has_last_played){
    String basePath = getPlayableBasePathForCurrentSet();
    file_name = "/" + (String)(last_played_idx + 1) + ".wav";
    FilePath = basePath + file_name;
    myPlaySelect(FilePath);
  }

  leaveAudioTransition();
}

// Hold play: replay the most recently selected file without advancing the saved position.
void PressAndHoldDownCallback(){
  FUNCTION_LATENCY_SCOPE();
  clearWakeSinglePressFallback(BUTTON_INT_MASK_PLAY);
  #ifdef DEBUG
  Serial.println("PLAY BUTTON HELD");
  #endif
  #ifdef WATCHDOG
  watchdogReset();
  #endif
  logPressInterval("PLAY HOLD");
  idleTime = millis();

  if (!tryEnterAudioTransition()) {
    return;
  }

  if(AudioOutI2S.isPaused()){
    leaveAudioTransition();
    TriplePressUpCallback(); // resume
    return;
  }

  if(isPlaying){
    if (!ensureBackendStoppedForTransition()) {
      leaveAudioTransition();
      return;
    }
  }

  if(has_last_played){
    String basePath = getPlayableBasePathForCurrentSet();
    file_name = "/" + (String)(last_played_idx + 1) + ".wav";
    FilePath = basePath + file_name;
    myPlaySelect(FilePath);
  }
  else{
    leaveAudioTransition();
    PressUpCallback();
    return;
  }

  leaveAudioTransition();
}

// Hold volume: change Bible version. WEB modes 3,4,5,7 use KJV content/state; other WEB modes use WEB content/state.
void VolHoldCallback(){
  FUNCTION_LATENCY_SCOPE();
  clearWakeSinglePressFallback(BUTTON_INT_MASK_VOLUME);
  #ifdef DEBUG
  Serial.println("VOLUME BUTTON HELD");
  #endif
  #ifdef WATCHDOG
  watchdogReset();
  #endif
  logPressInterval("VOLUME HOLD");
  //USBDevice.attach();
  idleTime = millis();

  if (!tryEnterAudioTransition()) {
    return;
  }

  if (isPlaying || isPaused || AudioOutI2S.isPlaying() || AudioOutI2S.isPaused()) {
    if (!ensureBackendStoppedForTransition()) {
      leaveAudioTransition();
      return;
    }
  }

  if (num_versions <= 0) {
    num_versions = countAudioFiles(version_path_prefix);
    if (num_versions <= 0) {
      #ifdef DEBUG
      Serial.println("WARN: no versions found; ignoring volume-hold version change.");
      #endif
      leaveAudioTransition();
      return;
    }
  }

  queueCurrentPositionSave();

  curr_version = (curr_version + 1) % num_versions;
  curr_mode = 0;
  curr_set = 0;
  has_last_played = false;

  applyCurrentSelectionPaths();
  num_sets = countAudioFiles(sets_path_prefix + mode_path_name);
  if(num_sets <= 0) num_sets = 1;
  loadPositionForCurrentSet();
  queueActiveSelectionSave();

  myPlaySelect(version_path_prefix + version_path_name + ".wav");
  leaveAudioTransition();
}

// Press volume: cycle volume 1-7 and play horn feedback at the new volume.
void VolChangeCallBack(){
  FUNCTION_LATENCY_SCOPE();
  clearWakeSinglePressFallback(BUTTON_INT_MASK_VOLUME);
  #ifdef DEBUG
  Serial.println("VOLUME BUTTON SINGLE PRESS");
  #endif
  #ifdef WATCHDOG
  watchdogReset();
  #endif
  logPressInterval("VOLUME SINGLE");
  idleTime = millis();

  // If software still thinks playback is active after expected duration,
  // clear stale state before deciding volume-only vs horn behavior.
  if (isPlaying && (millis() - playStartTime >= playDuration)) {
    isPlaying = false;
    hornPlaying = false;
    #ifdef DEBUG
    Serial.println("VOL PATH: cleared stale isPlaying after duration elapsed");
    #endif
  }

  bool backendPlaying = AudioOutI2S.isPlaying() || isPlaying;
  bool backendPaused = AudioOutI2S.isPaused() || isPaused;
  // Treat "normal playback active" as the firmware-level intent state.
  // Backend flags can remain active briefly after completion until later cleanup.
  bool normalPlaybackActive = (isPlaying || isPaused) && !hornPlaying;

  if(!normalPlaybackActive && !isPaused){
    bool stopResult = stopI2SIfActive(); // stop unless already normal playback is paused
    bool backendStillActive = AudioOutI2S.isPlaying() || AudioOutI2S.isPaused();
    if (!stopResult && backendStillActive) {
      #ifdef DEBUG
      Serial.println("VOLUME CHANGE DEFERRED: backend still active after stop attempt");
      #endif
      isPlaying = AudioOutI2S.isPlaying();
      isPaused = AudioOutI2S.isPaused();
      return;
    }
  }

  volume_setting_idx = (volume_setting_idx + 1) % 7;

  #ifdef DEBUG
  Serial.print("VOLUME: ");
  Serial.print(volume_setting_idx);
  Serial.print("->");
  Serial.println(volume_settings[volume_setting_idx]);
  #endif

  AudioOutI2S.volume(volume_settings[volume_setting_idx]);

  // During normal playback, a volume press should only change volume.
  if (normalPlaybackActive) {
    #ifdef DEBUG
    Serial.println("VOL PATH: volume-only (normal playback active)");
    #endif
    isPlaying = backendPlaying;
    isPaused = backendPaused;
    hornPlaying = false;
    return;
  }

  if((isPlaying && !hornPlaying) || isPaused){
    AudioOutI2S.resume();
    if(isPaused) playStartTime = millis(); // new start time
    isPlaying = true;
    isPaused = false;
  }
  else{
    #ifdef DEBUG
    Serial.println("VOL PATH: horn feedback");
    #endif
    delay(10);
    isPlaying = false;
    hornPlaying = false;
    myPlaySelect(hornPath);
  }
  
}

// Hold mode: change mode, then restore that mode/set's saved static position.
void ModeHoldCallback(){
  FUNCTION_LATENCY_SCOPE();
  clearWakeSinglePressFallback(BUTTON_INT_MASK_MODE);
  #ifdef DEBUG
  Serial.println("MODE BUTTON HELD");
  #endif

  #ifdef WATCHDOG
  watchdogReset();
  #endif
  logPressInterval("MODE HOLD");

  idleTime = millis();

  if (!tryEnterAudioTransition()) {
    return;
  }

  if (isPlaying || isPaused || AudioOutI2S.isPlaying() || AudioOutI2S.isPaused()) {
    if (!ensureBackendStoppedForTransition()) {
      leaveAudioTransition();
      return;
    }
  }

  if (num_modes <= 0) {
    num_modes = countAudioFiles(mode_path_prefix);
    if (num_modes <= 0) {
      #ifdef DEBUG
      Serial.println("WARN: no modes found; ignoring mode-hold change.");
      #endif
      leaveAudioTransition();
      return;
    }
  }

  queueCurrentPositionSave();

  curr_mode = (curr_mode + 1) % num_modes;
  curr_set = 0;
  num_sets = 0;
  has_last_played = false;

  applyCurrentSelectionPaths();
  num_sets = countAudioFiles(sets_path_prefix + mode_path_name);
  if(num_sets <= 0) num_sets = 1;
  loadPositionForCurrentSet();
  queueActiveSelectionSave();

  myPlaySelect(mode_path_prefix + mode_path_name + ".wav");
  leaveAudioTransition();
}

// Press mode: change set inside the current mode, then restore that set's saved static position.
void ModePressUpCallback(){
  FUNCTION_LATENCY_SCOPE();
  clearWakeSinglePressFallback(BUTTON_INT_MASK_MODE);
  #ifdef DEBUG
  Serial.println("MODE BUTTON SINGLE PRESS");
  #endif
  #ifdef WATCHDOG
  watchdogReset();
  #endif
  logPressInterval("MODE SINGLE");
  idleTime = millis();

  if (!tryEnterAudioTransition()) {
    return;
  }

  if (isPlaying || isPaused || AudioOutI2S.isPlaying() || AudioOutI2S.isPaused()) {
    if (!ensureBackendStoppedForTransition()) {
      leaveAudioTransition();
      return;
    }
  }

  queueCurrentPositionSave();

  // Reuse cached set count for current mode to avoid an SD rescan on every press.
  if(num_sets <= 0) {
    applyCurrentSelectionPaths();
    num_sets = countAudioFiles(sets_path_prefix + mode_path_name);
    if(num_sets <= 0) num_sets = 1;
  }

  curr_set = (curr_set + 1) % num_sets;
  has_last_played = false;

  applyCurrentSelectionPaths();
  loadPositionForCurrentSet();
  queueActiveSelectionSave();

  myPlaySelect(sets_path_prefix + mode_path_name + set_path_name + ".wav");
  leaveAudioTransition();
}


// ---- Helper methods merged from HelperMethods.ino ----
void ampOn(){
  FUNCTION_LATENCY_SCOPE();
#if AMP_EN_ACTIVE_HIGH
  digitalWrite(_AMP_EN, HIGH);
#else
  digitalWrite(_AMP_EN, LOW);
#endif
}

void ampOff(){
  FUNCTION_LATENCY_SCOPE();
#if AMP_EN_ACTIVE_HIGH
  digitalWrite(_AMP_EN, LOW);
#else
  digitalWrite(_AMP_EN, HIGH);
#endif
}

void wakeUp(){
  FUNCTION_LATENCY_SCOPE();
  // Keep ISR callback minimal and defer hardware bring-up to loop context.
  justWoke = true;

  uint8_t mask = 0;
  if (digitalRead(_playPin) == LOW) mask |= BUTTON_INT_MASK_PLAY;
  if (digitalRead(_volumePin) == LOW) mask |= BUTTON_INT_MASK_VOLUME;
  if (digitalRead(_modePin) == LOW) mask |= BUTTON_INT_MASK_MODE;
  if (mask == 0) mask = BUTTON_INT_MASK_ANY;

  buttonInterruptMaskIsr |= mask;
}

void applyCurrentSelectionPaths(){
  FUNCTION_LATENCY_SCOPE();
  version_path_name = "/v" + (String)(curr_version + 1);
  mode_path_name = "/m" + (String)(curr_mode + 1);
  set_path_name = "/s" + (String)(curr_set + 1);
}

void logActiveSelection(const char* prefix){
  FUNCTION_LATENCY_SCOPE();
  if (!Serial) {
    return;
  }

  Serial.print(prefix);
  Serial.print(": v=");
  Serial.print(curr_version);
  Serial.print(" m=");
  Serial.print(curr_mode);
  Serial.print(" s=");
  Serial.println(curr_set);
}

void logPersistedActiveSelection(const char* prefix){
  FUNCTION_LATENCY_SCOPE();
  if (!Serial) {
    return;
  }

  uint16_t persistedVersion = readUIntFile(state_path_prefix + active_version_state_file, UINT16_MAX);
  uint16_t persistedMode = readUIntFile(state_path_prefix + active_mode_state_file, UINT16_MAX);
  uint16_t persistedSet = readUIntFile(state_path_prefix + active_set_state_file, UINT16_MAX);

  Serial.print(prefix);
  Serial.print(": v=");
  Serial.print(persistedVersion);
  Serial.print(" m=");
  Serial.print(persistedMode);
  Serial.print(" s=");
  Serial.println(persistedSet);
}

void myPlaySelect(String path){
  FUNCTION_LATENCY_SCOPE();
  // Keep playback type state in sync with the currently requested file.
  hornPlaying = (path == hornPath);

  // If prior callback used pause as a non-blocking stop workaround,
  // clear backend paused state before issuing a new play command.
  if (AudioOutI2S.isPaused() || isPaused) {
    AudioOutI2S.resume();
    delay(2);
    isPlaying = false;
    isPaused = false;
  }

  if(isPlaying) return;

  // Defensive re-assertion in case sleep/wake left output path muted.
  ampOn();
  AudioOutI2S.volume(volume_settings[volume_setting_idx]);

  String resolvedPath = path;
  if (!resolveExistingPathLowerThenUpper(path, &resolvedPath)) {
    Serial.println("ERROR: target file does not exist.");
    Serial.print("Missing path: ");
    Serial.println(path);
    isPlaying = false;
    isPaused = false;
    return;
  }

  waveFile = SDWaveFile(resolvedPath);
  if (!waveFile) {
    #ifdef DEBUG
    Serial.println("ERROR: SDWaveFile failed to open.");
    Serial.print("Failed path: ");
    Serial.println(resolvedPath);
    #endif

    isPlaying = false;
    isPaused = false;
    return;
  }

  if (!AudioOutI2S.canPlay(waveFile)) {
    #ifdef DEBUG
    Serial.println("ERROR: AudioOutI2S cannot play this WAV file.");
    Serial.print("Path: ");
    Serial.println(resolvedPath);
    #endif

    isPlaying = false;
    isPaused = false;
    return;
  }

  idleTime = millis() + (waveFile.duration() * 1000);
  uint32_t metadataDurationMs = (uint32_t)(waveFile.duration() * 1000.0f);
  WavFormatInfo wavInfo;
  bool hasWavInfo = getWavFormatInfo(resolvedPath, &wavInfo);
  uint32_t parsedDurationMs = 0;

  if (hasWavInfo && wavInfo.durationMs > 0) {
    parsedDurationMs = wavInfo.durationMs;
  }
  uint32_t effectiveDurationMs = metadataDurationMs;
  if (parsedDurationMs > effectiveDurationMs) {
    effectiveDurationMs = parsedDurationMs;
  }

  currentTrackDurationMs = effectiveDurationMs;

  if (Serial) {
    Serial.print("WAV duration (parsed ms): ");
    Serial.println(parsedDurationMs);
    Serial.print("WAV duration (metadata ms): ");
    Serial.println(metadataDurationMs);
    Serial.print("WAV duration (effective ms): ");
    Serial.println(effectiveDurationMs);

    if (hasWavInfo) {
      Serial.print("WAV format code: ");
      Serial.println(wavInfo.audioFormat);
      Serial.print("WAV channels: ");
      Serial.println(wavInfo.numChannels);
      Serial.print("WAV sample rate: ");
      Serial.println(wavInfo.sampleRate);
      Serial.print("WAV byte rate: ");
      Serial.println(wavInfo.byteRate);
      Serial.print("WAV block align: ");
      Serial.println(wavInfo.blockAlign);
      Serial.print("WAV bits per sample: ");
      Serial.println(wavInfo.bitsPerSample);
      Serial.print("WAV data bytes: ");
      Serial.println(wavInfo.dataSize);
    } else {
      Serial.println("WAV header parse: failed");
    }
  }

  playStartTime = millis();
  isPlaying = true;
  isPaused = false;
  playbackCompleteHandled = false;
  endFadeActive = currentTrackDurationMs >= END_FADE_MIN_TRACK_MS;
  endFadeLastVolume = 255;
  endMuteHoldActive = false;
  playDuration = effectiveDurationMs + 1000;
  AudioOutI2S.play(waveFile);
  #ifdef DEBUG
  Serial.println("PLAYING...");
  Serial.print("path:");
  Serial.println(resolvedPath);
  Serial.print("duration_ms:");
  Serial.println(effectiveDurationMs);
  #endif
}

bool getWavDurationMs(const String& resolvedPath, uint32_t* outDurationMs)
{
  FUNCTION_LATENCY_SCOPE();

  if (!outDurationMs) return false;
  *outDurationMs = 0;

  WavFormatInfo info;
  if (!getWavFormatInfo(resolvedPath, &info)) {
    return false;
  }

  *outDurationMs = info.durationMs;
  return *outDurationMs > 0;
}

bool getWavFormatInfo(const String& resolvedPath, WavFormatInfo* outInfo)
{
  FUNCTION_LATENCY_SCOPE();

  if (!outInfo) return false;
  *outInfo = WavFormatInfo();

  auto readLe16 = [](const uint8_t* b) -> uint16_t {
    return (uint16_t)b[0] | ((uint16_t)b[1] << 8);
  };

  auto readLe32 = [](const uint8_t* b) -> uint32_t {
    return (uint32_t)b[0] |
      ((uint32_t)b[1] << 8) |
      ((uint32_t)b[2] << 16) |
      ((uint32_t)b[3] << 24);
  };

  File f = SD.open(resolvedPath.c_str(), FILE_READ);
  if (!f) return false;

  uint8_t header[12];
  if (f.read(header, sizeof(header)) != (int)sizeof(header)) {
    f.close();
    return false;
  }

  bool riff = header[0] == 'R' && header[1] == 'I' && header[2] == 'F' && header[3] == 'F';
  bool wave = header[8] == 'W' && header[9] == 'A' && header[10] == 'V' && header[11] == 'E';
  if (!riff || !wave) {
    f.close();
    return false;
  }

  WavFormatInfo info;

  bool hasFmt = false;
  bool hasData = false;

  while (f.available()) {
    uint8_t chunkHeader[8];
    if (f.read(chunkHeader, sizeof(chunkHeader)) != (int)sizeof(chunkHeader)) {
      break;
    }

    uint32_t chunkSize = readLe32(chunkHeader + 4);

    bool isFmt = chunkHeader[0] == 'f' && chunkHeader[1] == 'm' && chunkHeader[2] == 't' && chunkHeader[3] == ' ';
    bool isData = chunkHeader[0] == 'd' && chunkHeader[1] == 'a' && chunkHeader[2] == 't' && chunkHeader[3] == 'a';

    if (isFmt) {
      uint32_t toRead = chunkSize;
      if (toRead > 64) toRead = 64;
      uint8_t fmtData[64];
      if (f.read(fmtData, toRead) != (int)toRead) {
        break;
      }

      if (chunkSize > toRead) {
        f.seek(f.position() + (chunkSize - toRead));
      }

      if (toRead >= 16) {
        info.audioFormat = readLe16(fmtData + 0);
        info.numChannels = readLe16(fmtData + 2);
        info.sampleRate = readLe32(fmtData + 4);
        info.byteRate = readLe32(fmtData + 8);
        info.blockAlign = readLe16(fmtData + 12);
        info.bitsPerSample = readLe16(fmtData + 14);

        hasFmt =
          info.byteRate > 0 &&
          info.sampleRate > 0 &&
          info.numChannels > 0 &&
          info.blockAlign > 0;
      }
    } else if (isData) {
      info.dataSize = chunkSize;
      hasData = info.dataSize > 0;
      break;
    } else {
      f.seek(f.position() + chunkSize);
    }

    // Chunks are word-aligned.
    if (chunkSize & 1) {
      f.seek(f.position() + 1);
    }
  }

  f.close();

  if (!hasFmt || !hasData || info.byteRate == 0) {
    return false;
  }

  info.durationMs = (uint32_t)(((uint64_t)info.dataSize * 1000ULL) / (uint64_t)info.byteRate);
  *outInfo = info;
  return info.durationMs > 0;
}

void ensureStateDir(){
  FUNCTION_LATENCY_SCOPE();
  String resolvedStateDir;
  if(!resolveExistingPathLowerThenUpper(state_path_prefix, &resolvedStateDir)){
    SD.mkdir(state_path_prefix);
  }
}

uint16_t readUIntFile(const String& path, uint16_t defaultValue)
{
  FUNCTION_LATENCY_SCOPE();
  String resolvedPath = path;
  if (!resolveExistingPathLowerThenUpper(path, &resolvedPath)) {
    return defaultValue;
  }

  File f = SD.open(resolvedPath.c_str(), FILE_READ);

  if (!f) {
    return defaultValue;
  }

  uint32_t fileSize = f.size();
  if (fileSize == 0) {
    f.close();
    return defaultValue;
  }

  // FILE_WRITE may append on some SD stacks. Read the latest value from the
  // last non-empty line so persisted state matches the most recent save.
  int32_t pos = (int32_t)fileSize - 1;

  while (pos >= 0) {
    if (!f.seek((uint32_t)pos)) {
      f.close();
      return defaultValue;
    }

    int ch = f.read();
    if (ch < 0) {
      f.close();
      return defaultValue;
    }

    if (ch != '\n' && ch != '\r' && ch != ' ' && ch != '\t') {
      break;
    }

    pos--;
  }

  if (pos < 0) {
    f.close();
    return defaultValue;
  }

  String reversedLine;
  while (pos >= 0) {
    if (!f.seek((uint32_t)pos)) {
      f.close();
      return defaultValue;
    }

    int ch = f.read();
    if (ch < 0) {
      f.close();
      return defaultValue;
    }

    if (ch == '\n' || ch == '\r') {
      break;
    }

    reversedLine += (char)ch;
    pos--;
  }

  String s;
  s.reserve(reversedLine.length());
  for (int32_t i = (int32_t)reversedLine.length() - 1; i >= 0; i--) {
    s += reversedLine[(uint32_t)i];
  }

  f.close();

  s.trim();

  if (s.length() == 0) {
    return defaultValue;
  }

  char *endptr = nullptr;
  unsigned long value = strtoul(s.c_str(), &endptr, 10);

  // Reject if no valid digits were parsed
  if (endptr == s.c_str()) {
    return defaultValue;
  }

  // Reject out-of-range values
  if (value > UINT16_MAX) {
    return defaultValue;
  }

  return (uint16_t)value;
}


bool writeUIntFile(const String& path, uint16_t value)
{
  FUNCTION_LATENCY_SCOPE();
  ensureStateDir();

  String writePath = path;

  // Always write into the existing state directory variant (/state or /STATE).
  // This avoids parent-dir mismatches when creating a new file that does not
  // yet exist and therefore cannot be case-resolved as a full path.
  String resolvedStateDir = state_path_prefix;
  if (resolveExistingPathLowerThenUpper(state_path_prefix, &resolvedStateDir)) {
    int slashPos = path.lastIndexOf('/');
    String fileName = (slashPos >= 0) ? path.substring(slashPos + 1) : path;
    writePath = resolvedStateDir + "/" + fileName;
  }

  String resolvedExistingPath;
  if (resolveExistingPathLowerThenUpper(writePath, &resolvedExistingPath)) {
    writePath = resolvedExistingPath;
  }

  File f = SD.open(writePath.c_str(), FILE_WRITE);

  if (!f) {
    #ifdef DEBUG
    Serial.print("ERROR: failed to open state file for write: ");
    Serial.println(writePath);
    Serial.print("STATE DIR EXISTS LOWER: ");
    Serial.println(SD.exists(state_path_prefix.c_str()) ? "yes" : "no");
    String statePathUpper = state_path_prefix;
    statePathUpper.toUpperCase();
    Serial.print("STATE DIR EXISTS UPPER: ");
    Serial.println(SD.exists(statePathUpper.c_str()) ? "yes" : "no");
    #endif
    return false;
  }

  char buf[8];
  int len = snprintf(buf, sizeof(buf), "%u\n", value);

  if (len <= 0 || len >= (int)sizeof(buf)) {
    f.close();
    return false;
  }

  size_t written = f.write((const uint8_t *)buf, len);

  // close() commits data; skipping explicit flush lowers save latency.
  f.close();

  if (written != (size_t)len) {
    #ifdef DEBUG
    Serial.print("ERROR: incomplete write to state file: ");
    Serial.println(writePath);
    #endif
    return false;
  }
  #ifdef DEBUG
  Serial.print("successfully wrote: ");
  Serial.println(value);
  #endif

  // Keep steady-state writes low latency (append), then compact only when
  // the file grows past threshold.
  File sizeProbe = SD.open(writePath.c_str(), FILE_READ);
  if (sizeProbe) {
    uint32_t fileSize = sizeProbe.size();
    sizeProbe.close();

    if (fileSize > STATE_FILE_COMPACT_THRESHOLD_BYTES) {
      if (SD.remove(writePath.c_str())) {
        File compactFile = SD.open(writePath.c_str(), FILE_WRITE);
        if (compactFile) {
          size_t compactWritten = compactFile.write((const uint8_t *)buf, len);
          compactFile.close();
          if (compactWritten != (size_t)len) {
            #ifdef DEBUG
            Serial.print("WARN: compact write incomplete for state file: ");
            Serial.println(writePath);
            #endif
          }
          #ifdef DEBUG
          Serial.print("Compacted state file: ");
          Serial.println(writePath);
          #endif
        }
        else {
          #ifdef DEBUG
          Serial.print("WARN: failed to reopen state file for compaction: ");
          Serial.println(writePath);
          #endif
        }
      }
      else {
        #ifdef DEBUG
        Serial.print("WARN: failed to remove oversized state file for compaction: ");
        Serial.println(writePath);
        #endif
      }
    }
  }

  return true;
}

bool isWebModeMirroredToKJV(uint16_t version, uint16_t mode){
  FUNCTION_LATENCY_SCOPE();
  // version and mode are zero-based. WEB is v2 => index 1.
  // Only WEB modes 3, 4, 5, and 7 mirror KJV content/state.
  return (version == 1) && (mode == 2 || mode == 3 || mode == 4 || mode == 6);
}

uint16_t resolveContentVersionForSet(uint16_t version, uint16_t mode, uint16_t set){
  FUNCTION_LATENCY_SCOPE();
  if(isWebModeMirroredToKJV(version, mode)){
    return 0;
  }
  return version;
}

String getPlayableBasePathForCurrentSet(){
  FUNCTION_LATENCY_SCOPE();
  uint16_t contentVersion = resolveContentVersionForSet(curr_version, curr_mode, curr_set);
  return lib_path_prefix + "/v" + (String)(contentVersion + 1) + mode_path_name + set_path_name;
}

String stateFilePathFor(uint16_t version, uint16_t mode, uint16_t set){
  FUNCTION_LATENCY_SCOPE();
  uint16_t contentVersion = resolveContentVersionForSet(version, mode, set);

  // Keep per-set state filenames 8.3-safe for broader SD compatibility.
  // pVVMMSS.txt where VV/MM/SS are one-based uppercase hex bytes.
  char stem[8];
  uint8_t v = (uint8_t)(contentVersion + 1);
  uint8_t m = (uint8_t)(mode + 1);
  uint8_t s = (uint8_t)(set + 1);
  snprintf(stem, sizeof(stem), "p%02X%02X%02X", v, m, s);

  return state_path_prefix + "/" + String(stem) + ".txt";
}

String stateFilePathForContentKey(uint8_t contentVersionOneBased, uint8_t modeOneBased, uint8_t setOneBased){
  FUNCTION_LATENCY_SCOPE();

  char stem[8];
  snprintf(stem, sizeof(stem), "p%02X%02X%02X", contentVersionOneBased, modeOneBased, setOneBased);
  return state_path_prefix + "/" + String(stem) + ".txt";
}

String legacyStateFilePathFor(uint16_t version, uint16_t mode, uint16_t set){
  FUNCTION_LATENCY_SCOPE();
  uint16_t contentVersion = resolveContentVersionForSet(version, mode, set);
  return state_path_prefix + "/v" + (String)(contentVersion + 1) + "_m" + (String)(mode + 1) + "_s" + (String)(set + 1) + ".txt";
}

void saveActiveSelection(){
  FUNCTION_LATENCY_SCOPE();
  ensureStateDir();
  writeUIntFile(state_path_prefix + active_version_state_file, curr_version);
  writeUIntFile(state_path_prefix + active_mode_state_file, curr_mode);
  writeUIntFile(state_path_prefix + active_set_state_file, curr_set);
}

void loadActiveSelection(){
  FUNCTION_LATENCY_SCOPE();
  ensureStateDir();
  curr_version = readUIntFile(state_path_prefix + active_version_state_file, 0);
  curr_mode = readUIntFile(state_path_prefix + active_mode_state_file, 0);
  curr_set = readUIntFile(state_path_prefix + active_set_state_file, 0);

  if(curr_version >= num_versions) curr_version = 0;
  if(curr_mode >= num_modes) curr_mode = 0;
}

void loadPositionForCurrentSet()
{
  FUNCTION_LATENCY_SCOPE();

  uint16_t cachedFileNumber = 1;
  if (getCachedSetPlaybackState(curr_version, curr_mode, curr_set, &cachedFileNumber)) {
    if (cachedFileNumber < 1) {
      cachedFileNumber = 1;
    }

    curr_file_idx = cachedFileNumber - 1;

    #if LOG_SET_STATE_CACHE
    Serial.println("STATE CACHE: RAM HIT");
    #endif

    #ifdef DEBUG
    Serial.print("Loaded current file index from RAM cache: ");
    Serial.println(curr_file_idx);
    #endif

    return;
  }

  String path = stateFilePathFor(curr_version, curr_mode, curr_set);

  // Backward-compatibility fallback for older long filenames.
  if (!SD.exists(path.c_str())) {
    String legacyPath = legacyStateFilePathFor(curr_version, curr_mode, curr_set);
    if (SD.exists(legacyPath.c_str())) {
      path = legacyPath;
    }
  }

  #if LOG_SET_STATE_CACHE
  Serial.println("STATE CACHE: SD FALLBACK");
  #endif

  // Stored value is one-based: 1 means 1.wav.
  uint16_t savedFileNumber = readUIntFile(path, 1);

  if (savedFileNumber < 1) {
    savedFileNumber = 1;
  }

  setCachedSetPlaybackState(curr_version, curr_mode, curr_set, savedFileNumber, false);
  curr_file_idx = savedFileNumber - 1;

  #ifdef DEBUG
  Serial.print("Loaded current file index: ");
  Serial.println(curr_file_idx);
  #endif
}

void savePositionForCurrentSet()
{
  FUNCTION_LATENCY_SCOPE();
  setCachedSetPlaybackState(curr_version, curr_mode, curr_set, curr_file_idx + 1, true);
  String path = stateFilePathFor(curr_version, curr_mode, curr_set);
  #ifdef DEBUG
  Serial.print("Saving next file index: ");
  Serial.println(curr_file_idx);
  #endif
  // Store as one-based so the file contains the actual next file number.
  writeUIntFile(path, curr_file_idx + 1);
}

void playCurrentStaticIndexAndAdvance()
{
  FUNCTION_LATENCY_SCOPE();
  String basePath = getPlayableBasePathForCurrentSet();
  String resolvedBasePath = basePath;
  resolveExistingPathLowerThenUpper(basePath, &resolvedBasePath);

  // Fast path: if the expected indexed WAV exists, play it immediately.
  String candidatePath = audioPathForIndex(resolvedBasePath, curr_file_idx);
  if (!resolveExistingPathLowerThenUpper(candidatePath, &candidatePath)) {
    uint16_t resolvedIndex = curr_file_idx;
    if (!resolveExistingPlayableIndex(basePath, curr_file_idx, &resolvedIndex)) {
      #ifdef DEBUG
      Serial.println("No WAV files found in active set folder starting from current index:");
      Serial.println(curr_file_idx);
      Serial.print("Base path: ");
      Serial.println(basePath);
      #endif
      has_last_played = false;
      curr_file_idx = 0;
      resolvedIndex = 0;
      savePositionForCurrentSet();
      //return;
    }

    curr_file_idx = resolvedIndex;
    candidatePath = audioPathForIndex(resolvedBasePath, curr_file_idx);

    // At this point candidatePath should exist, but keep a defensive check.
    if (!resolveExistingPathLowerThenUpper(candidatePath, &candidatePath)) {
      #ifdef DEBUGe
      Serial.println("Resolved file unexpectedly missing. Nothing to play.");
      #endif
      has_last_played = false;
      savePositionForCurrentSet();
      return;
    }
  }

  #ifdef DEBUG
  Serial.print("Trying file index: ");
  Serial.println(curr_file_idx);
  Serial.print("Candidate path: ");
  Serial.println(candidatePath);
  #endif

  curr_file = curr_file_idx + 1;
  file_name = "/" + String(curr_file) + ".wav";
  FilePath = candidatePath;

  last_played_idx = curr_file_idx;
  has_last_played = true;

  #ifdef DEBUG
  Serial.print("Selected existing file: ");
  Serial.println(FilePath);
  #endif

  myPlaySelect(FilePath);

  // Advance in RAM only.
  // Position will be saved when the user changes version/mode/set.
  curr_file_idx++;
  setCachedSetPlaybackState(curr_version, curr_mode, curr_set, curr_file_idx + 1, true);

  #ifdef DEBUG
  Serial.print("Advanced RAM file index to: ");
  Serial.println(curr_file_idx);
  #endif
}

bool buildSetPlaybackCacheKey(uint16_t version, uint16_t mode, uint16_t set, uint8_t* outContentVersionOneBased, uint8_t* outModeOneBased, uint8_t* outSetOneBased){
  FUNCTION_LATENCY_SCOPE();

  if (!outContentVersionOneBased || !outModeOneBased || !outSetOneBased) {
    return false;
  }

  uint16_t contentVersion = resolveContentVersionForSet(version, mode, set);
  *outContentVersionOneBased = (uint8_t)(contentVersion + 1);
  *outModeOneBased = (uint8_t)(mode + 1);
  *outSetOneBased = (uint8_t)(set + 1);
  return true;
}

int16_t findSetPlaybackCacheIndex(uint8_t contentVersionOneBased, uint8_t modeOneBased, uint8_t setOneBased){
  FUNCTION_LATENCY_SCOPE();

  for (uint8_t i = 0; i < SET_PLAYBACK_CACHE_CAPACITY; i++) {
    if (!setPlaybackCache[i].valid) {
      continue;
    }

    if (setPlaybackCache[i].contentVersionOneBased == contentVersionOneBased
      && setPlaybackCache[i].modeOneBased == modeOneBased
      && setPlaybackCache[i].setOneBased == setOneBased) {
      return (int16_t)i;
    }
  }

  return -1;
}

int16_t findOrCreateSetPlaybackCacheIndex(uint8_t contentVersionOneBased, uint8_t modeOneBased, uint8_t setOneBased){
  FUNCTION_LATENCY_SCOPE();

  int16_t existing = findSetPlaybackCacheIndex(contentVersionOneBased, modeOneBased, setOneBased);
  if (existing >= 0) {
    return existing;
  }

  for (uint8_t i = 0; i < SET_PLAYBACK_CACHE_CAPACITY; i++) {
    if (!setPlaybackCache[i].valid) {
      setPlaybackCache[i].valid = true;
      setPlaybackCache[i].dirty = false;
      setPlaybackCache[i].contentVersionOneBased = contentVersionOneBased;
      setPlaybackCache[i].modeOneBased = modeOneBased;
      setPlaybackCache[i].setOneBased = setOneBased;
      setPlaybackCache[i].nextFileOneBased = 1;
      return (int16_t)i;
    }
  }

  return -1;
}

bool getCachedSetPlaybackState(uint16_t version, uint16_t mode, uint16_t set, uint16_t* outNextFileOneBased){
  FUNCTION_LATENCY_SCOPE();

  if (!outNextFileOneBased) {
    return false;
  }

  uint8_t keyVersion = 0;
  uint8_t keyMode = 0;
  uint8_t keySet = 0;
  if (!buildSetPlaybackCacheKey(version, mode, set, &keyVersion, &keyMode, &keySet)) {
    return false;
  }

  int16_t idx = findSetPlaybackCacheIndex(keyVersion, keyMode, keySet);
  if (idx < 0) {
    return false;
  }

  *outNextFileOneBased = setPlaybackCache[idx].nextFileOneBased;
  return true;
}

void serviceButtonsOnce(){
  FUNCTION_LATENCY_SCOPE();

  playButton.Update();
  modeButton.Update();
  volumeButton.Update();
  servicePendingSinglePress();
}

void setCachedSetPlaybackState(uint16_t version, uint16_t mode, uint16_t set, uint16_t nextFileOneBased, bool markDirty){
  FUNCTION_LATENCY_SCOPE();

  if (nextFileOneBased < 1) {
    nextFileOneBased = 1;
  }

  uint8_t keyVersion = 0;
  uint8_t keyMode = 0;
  uint8_t keySet = 0;
  if (!buildSetPlaybackCacheKey(version, mode, set, &keyVersion, &keyMode, &keySet)) {
    return;
  }

  int16_t idx = findOrCreateSetPlaybackCacheIndex(keyVersion, keyMode, keySet);
  if (idx < 0) {
    #ifdef DEBUG
    Serial.println("WARN: playback RAM cache full; using SD-backed state only for this set");
    #endif
    return;
  }

  setPlaybackCache[idx].nextFileOneBased = nextFileOneBased;
  if (markDirty) {
    setPlaybackCache[idx].dirty = true;
  }
}

void queueDirtyCachedSetStatesForSave(){
  FUNCTION_LATENCY_SCOPE();

  uint8_t queuedDirtyCount = 0;

  for (uint8_t i = 0; i < SET_PLAYBACK_CACHE_CAPACITY; i++) {
    if (!setPlaybackCache[i].valid || !setPlaybackCache[i].dirty) {
      continue;
    }

    String path = stateFilePathForContentKey(
      setPlaybackCache[i].contentVersionOneBased,
      setPlaybackCache[i].modeOneBased,
      setPlaybackCache[i].setOneBased
    );

    enqueueStateSave(path, setPlaybackCache[i].nextFileOneBased);
    setPlaybackCache[i].dirty = false;
    queuedDirtyCount++;
  }

  #if LOG_SET_STATE_CACHE
  Serial.print("STATE CACHE: queued dirty set states before sleep: ");
  Serial.println(queuedDirtyCount);
  if (queuedDirtyCount > 0) {
    Serial.print("STATE CACHE: total pending state-save queue items: ");
    Serial.println(stateSaveQueueCount);
  }
  #endif
}

void printSdTree(const String& path, uint8_t depth)
{
  FUNCTION_LATENCY_SCOPE();
  File dir = SD.open(path.c_str());
  if (!dir) {
    Serial.print("[ERR] cannot open: ");
    Serial.println(path);
    return;
  }

  if (!dir.isDirectory()) {
    for (uint8_t i = 0; i < depth; i++) Serial.print("  ");
    Serial.print("- ");
    Serial.println(path);
    return;
  }

  if (depth == 0) {
    Serial.println("/");
  }

  for (File entry = dir.openNextFile(); entry; entry = dir.openNextFile()) {
    const char* entryName = entry.name();

    if (entry.isDirectory()) {
      String childPath = path;
      if (!childPath.endsWith("/")) childPath += "/";
      childPath += String(entryName);

      Serial.println(childPath);

      entry.close();
      printSdTree(childPath, depth + 1);
    } else {
      entry.close();
    }
  }
}

void printResetCause()
{
  FUNCTION_LATENCY_SCOPE();
  uint8_t rcause = PM->RCAUSE.reg;
  Serial.print("RESET CAUSE: 0x");
  Serial.println(rcause, HEX);

  if (rcause & PM_RCAUSE_WDT) Serial.println("- WDT");
  if (rcause & PM_RCAUSE_BOD33) Serial.println("- BOD33");
  if (rcause & PM_RCAUSE_BOD12) Serial.println("- BOD12");
  if (rcause & PM_RCAUSE_EXT) Serial.println("- EXT");
  if (rcause & PM_RCAUSE_SYST) Serial.println("- SYST");
  if (rcause & PM_RCAUSE_POR) Serial.println("- POR");
}

void idleSleepSlice()
{
  FUNCTION_LATENCY_SCOPE();
  // Use a tiny cooperative delay instead of raw WFI to avoid
  // post-sleep lockups when interrupt/tick state is not fully restored.
  delay(1);
}

void sleepFiveSecondsOnSdFailure()
{
  FUNCTION_LATENCY_SCOPE();
  if (Serial) {
    Serial.println("SD check failed; deep sleeping for 5s before retry.");
    Serial.flush();
  }
  LowPower.deepSleep(DEEP_SLEEP_SLICE_MS);
}

static void preSleepRoutineImpl(bool skipStop){
  FUNCTION_LATENCY_SCOPE();
  if (!skipStop) {
    bool stopResult = stopI2SIfActive();
    #ifdef DEBUG
    if (!stopResult && (AudioOutI2S.isPlaying() || AudioOutI2S.isPaused())) {
      Serial.println("WARN: backend still active entering sleep routine");
    }
    #endif
  }
  isPlaying = false;
  isPaused = false;
  hornPlaying = false;

  // Mute and release audio path before standby.
  AudioOutI2S.volume(0);
  AudioOutI2S.preSleep();
  pinMode(I2S_LRC_PIN, INPUT); // HIGH-Z
  pinMode(I2S_BCLK_PIN, INPUT); // HIGH-Z
  pinMode(I2S_DIN_PIN, INPUT); // HIGH-Z

  // Release SD/SPI to reduce standby current from bus/card circuitry.
  pinMode(_SDPin, INPUT); // HIGH-Z
  //digitalWrite(_SDPin, HIGH); // external pullup
  SD.end();
  SPI.end();
  pinMode(SD_CARD_EN, INPUT); // HIGH-Z
  pinMode(SCK, INPUT); // HIGH-Z
  pinMode(MOSI, INPUT); // HIGH-Z
  pinMode(MISO, INPUT); // HIGH-Z

  // Disable analog blocks while asleep.
  ADC->CTRLA.bit.ENABLE = 0;
  while (ADC->STATUS.bit.SYNCBUSY);

  DAC->CTRLA.bit.ENABLE = 0;
  while (DAC->STATUS.bit.SYNCBUSY);

  SYSCTRL->VREF.bit.TSEN = 0;
  SYSCTRL->VREF.bit.BGOUTEN = 0;

  // Park non-essential GPIO as high-impedance to avoid sink current.
  for (int pin = 0; pin <= 21; pin++) {
    bool skip = false;
    for (int i = 0; i < sizeof(protectedPinSetup)/sizeof(protectedPinSetup[0]); i++) {
      if (pin == protectedPinSetup[i]) {
        skip = true;
        break;
      }
    }

    if (!skip) {
      pinMode(pin, INPUT);
    }
  }

  ampOff();
  // Built-in LED can add measurable current on some boards when driven.
  pinMode(LED_BUILTIN, INPUT);
#if !KEEP_USB_ATTACHED_IN_SLEEP
  USBDevice.detach();
  delay(20);
#endif
}

void preSleepRoutineWithoutI2SStop(){
  FUNCTION_LATENCY_SCOPE();
  preSleepRoutineImpl(true);
}

void preSleepRoutine(){
  FUNCTION_LATENCY_SCOPE();
  preSleepRoutineImpl(false);
}

void postWakeRoutine(){
  FUNCTION_LATENCY_SCOPE();
#if !KEEP_USB_ATTACHED_IN_SLEEP
  USBDevice.attach();
  delay(50);
#endif

  pinMode(SD_CARD_EN, OUTPUT);
  digitalWrite(SD_CARD_EN, SD_CARD_EN_ON);
  delay(2);
  SPI.begin();
  pinMode(_SDPin, OUTPUT);
  digitalWrite(_SDPin, HIGH);
  bool sdReady = SD.begin(_SDPin);
  while (!sdReady) {
    #ifdef DEBUG
    Serial.println("ERROR: SD card not detected after wake.");
    #endif
    sleepFiveSecondsOnSdFailure();
    digitalWrite(SD_CARD_EN, SD_CARD_EN_ON);
    delay(2);
    SPI.begin();
    pinMode(_SDPin, OUTPUT);
    digitalWrite(_SDPin, HIGH);
    sdReady = SD.begin(_SDPin);
  }
  root = SD.open("/");

  pinMode(I2S_LRC_PIN, OUTPUT);
  pinMode(I2S_BCLK_PIN, OUTPUT);
  pinMode(I2S_DIN_PIN, OUTPUT);

  // Ensure analog/audio support blocks are enabled after standby wake.
  ADC->CTRLA.bit.ENABLE = 1;
  while (ADC->STATUS.bit.SYNCBUSY);

  DAC->CTRLA.bit.ENABLE = 1;
  while (DAC->STATUS.bit.SYNCBUSY);

  SYSCTRL->VREF.bit.TSEN = 1;
  SYSCTRL->VREF.bit.BGOUTEN = 1;

  AudioOutI2S.wake();
  AudioOutI2S.volume(volume_settings[volume_setting_idx]);
  ampOn();

  // Restore original policy for non-essential pins after wake.
  for (int pin = 0; pin <= 21; pin++) {
    bool skip = false;
    for (int i = 0; i < sizeof(protectedPinSetup)/sizeof(protectedPinSetup[0]); i++) {
      if (pin == protectedPinSetup[i]) {
        skip = true;
        break;
      }
    }

    if (!skip) {
      pinMode(pin, OUTPUT);
      digitalWrite(pin, LOW);
    }
  }
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

}

bool restoreAfterDeepSleep()
{
  FUNCTION_LATENCY_SCOPE();
  postWakeRoutine();

  // Re-assert key IO state after deep sleep.
  pinMode(_AMP_EN, OUTPUT);
  pinMode(_playPin, INPUT_PULLUP);
  pinMode(_volumePin, INPUT_PULLUP);
  pinMode(_modePin, INPUT_PULLUP);
  ampOn();
  AudioOutI2S.volume(volume_settings[volume_setting_idx]);

  // Re-initialize SD bus; some boards lose peripheral state across deep sleep.
  pinMode(SD_CARD_EN, OUTPUT);
  digitalWrite(SD_CARD_EN, SD_CARD_EN_ON);
  delay(2);
  bool sdReady = SD.begin(_SDPin);
  while (!sdReady) {
    #ifdef DEBUG
    Serial.println("ERROR: SD card not detected after deep sleep wake.");
    #endif
    sleepFiveSecondsOnSdFailure();
    digitalWrite(SD_CARD_EN, SD_CARD_EN_ON);
    delay(2);
    SPI.begin();
    pinMode(_SDPin, OUTPUT);
    digitalWrite(_SDPin, HIGH);
    sdReady = SD.begin(_SDPin);
  }

  root = SD.open("/");

  #ifdef WATCHDOG
  watchdogSetup();
  watchdogReset();
  #endif

  return sdReady;
}

static void syncWatchdog() {
  FUNCTION_LATENCY_SCOPE();
  while (WDT->STATUS.bit.SYNCBUSY == 1);
}

void watchdogSetup(){
  FUNCTION_LATENCY_SCOPE();
  WDT->CTRL.reg = 0;
  syncWatchdog();

  REG_GCLK_GENDIV = GCLK_GENDIV_DIV(4) | GCLK_GENDIV_ID(2);
  syncWatchdog();

  REG_GCLK_GENCTRL = GCLK_GENCTRL_DIVSEL |
                     GCLK_GENCTRL_IDC |
                     GCLK_GENCTRL_GENEN |
                     GCLK_GENCTRL_SRC_OSCULP32K |
                     GCLK_GENCTRL_ID(2);

  syncWatchdog();

  REG_GCLK_CLKCTRL = GCLK_CLKCTRL_CLKEN |
                     GCLK_CLKCTRL_GEN_GCLK2 |
                     GCLK_CLKCTRL_ID_WDT;
  syncWatchdog();

  REG_WDT_CONFIG = WDT_RESET_TIME;
  syncWatchdog();

  REG_WDT_CTRL = WDT_CTRL_ENABLE;
  syncWatchdog();
}

void watchdogReset(){
  FUNCTION_LATENCY_SCOPE();
  WDT->CLEAR.reg = 0xA5;
  syncWatchdog();
}

void watchdogDisable(){
  FUNCTION_LATENCY_SCOPE();
  WDT->CTRL.reg = 0;
  syncWatchdog();
}

void testExistenceBasedPlayback()
{
  FUNCTION_LATENCY_SCOPE();
  static bool hasRun = false;
  if (hasRun) return;
  hasRun = true;

  Serial.begin(115200);

  uint32_t serialStart = millis();
  while (!Serial && millis() - serialStart < 3000) {
    delay(10);
  }

  Serial.println();
  Serial.println("===== EXISTENCE-BASED PLAYBACK TEST START =====");

  pinMode(SD_CARD_EN, OUTPUT);
  digitalWrite(SD_CARD_EN, SD_CARD_EN_ON);
  delay(2);

  while (!SD.begin(_SDPin)) {
    Serial.println("SD.begin failed.");
    sleepFiveSecondsOnSdFailure();
    digitalWrite(SD_CARD_EN, SD_CARD_EN_ON);
    delay(2);
  }

  curr_version = 0;
  curr_mode = 0;
  curr_set = 0;
  applyCurrentSelectionPaths();

  String basePath = getPlayableBasePathForCurrentSet();

  Serial.print("Base path: ");
  Serial.println(basePath);

  for (uint16_t i = 0; i < 10; i++) {
    String path = audioPathForIndex(basePath, i);

    Serial.print("Checking ");
    Serial.print(path);
    Serial.print(" ... ");

    if (!SD.exists(path.c_str())) {
      Serial.println("missing");
      continue;
    }

    Serial.print("exists, ");

    SDWaveFile testFile = SDWaveFile(path);

    if (!testFile) {
      Serial.println("SDWaveFile open failed");
      continue;
    }

    Serial.print("open OK, canPlay=");

    if (AudioOutI2S.canPlay(testFile)) {
      Serial.print("YES, duration=");
      Serial.println(testFile.duration());
    } else {
      Serial.println("NO");
    }

    yield();
  }

  Serial.println();
  Serial.println("Testing actual playCurrentStaticIndexAndAdvance() once.");
  curr_file_idx = 0;
  playCurrentStaticIndexAndAdvance();

  Serial.println("===== EXISTENCE-BASED PLAYBACK TEST END =====");
}
