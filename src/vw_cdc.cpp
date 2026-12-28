// ============================================================================
//  vw_cdc.cpp — VW CD Changer Bus Emulator (vwcdpic / VWCDC_Driver protocol)
//
//  PROTOCOL ARCHITECTURE & DATA FLOW
//  ---------------------------------------------------------------------------
//  This driver manages two independent half-duplex signaling channels between
//  the ESP32-C3 and a VW RCD300 / RCD310 head unit:
//
//  1. TX Channel (ESP -> Radio, CLOCK + DATA IN, 62.5 kHz SPI Mode 1 bit-bang):
//     - The emulator generates its own clock (8 us HIGH, 8 us LOW = 16 us/bit)
//       with an 874 us inter-byte pause between bytes 0..6 of each 8-byte frame.
//       Each 8-bit byte (128 us) executes from IRAM/ROM inside a short critical
//       section using direct GPIO W1TS/W1TC registers so BLE/Wi-Fi/AsyncTCP
//       cannot stall CLOCK mid-byte, while interrupts stay enabled during each
//       874 us inter-byte pause and between frames.
//     - Frames are transmitted every 30 ms (~33.3 Hz) via a startup/runtime
//       handshake that mimics a physical Panasonic/Sony VW CD changer:
//         [0] SEQ_IDLE (after 0x10 radio disable; wakes on enable/command):
//             Idle presence frames (0x74 ... 0x8F 0x7C).
//         [1] SEQ_ANNOUNCE_PRESENCE (30 frames on boot):
//             Idle presence frames (0x74 ... 0x7C) telling the head unit a CDC
//             is connected on the bus.
//         [2] SEQ_LOAD_DISC (24 frames: 2 full 6-disc passes; also entered on 0xE4):
//             Alternates magazine-slot announcement (0x2E..0x29) and status
//             frames so the radio shows "LOAD CDx".
//         [3] SEQ_LEAD_IN (14 frames):
//             Alternating disc lead-in sequence transitioning into playback.
//         [4] SEQ_PLAYING (continuous loop):
//             Live status frames reporting disc, BCD track, BCD mm:ss, and
//             active-low SCAN/MIX mode flags:
//               f0 = 0x34 (PLAY frame header, &= 0xDF during 2-frame command ACK)
//               f1 = 0xBF - disc (bitwise complement encoding used by VW CDC)
//               f2 = 0xFF - BCD(track)
//               f3 = 0xFF - BCD(minutes)
//               f4 = 0xFF - BCD(seconds)
//               f5 = playbackModeByte (0xFF=PLAY, 0xDF=MIX, 0xEF=SCAN, 0xCF=both)
//               f6 = 0xCF (PLAY flags)
//               f7 = 0x3C (PLAY frame trailer, always f0 ^ 0x08)
//
//  2. RX Channel (Radio -> ESP, DATA OUT, Pulse-Width Modulated):
//     - The head unit encodes commands as LOW pulse widths on DATA OUT:
//         <  256 us        : electrical noise (ignored)
//         3200..7000 us    : START marker (~4500 us) -> begins a new 32-bit frame
//         >  7000 us       : stale/masked pulse -> reset incomplete RX frame
//         >= 1248 us       : logic '1' (~1700 us)
//         otherwise        : logic '0' (~570 us)
//     - dataOutPulseIsr() runs in IRAM, assembles bits MSB-first into bytes,
//       and pushes completed bytes into a lock-free SPSC ring buffer.
//     - dispatchReceivedCommands() drains the ring buffer in CDC task context,
//       resynchronizes byte-by-byte, and validates 4-byte command frames:
//         0x53 0x2C <cmd> <~cmd>   (where cmd + ~cmd == 0xFF and (cmd & 0x03) == 0)
//       This checksum and alignment reject noise and periodic bus-polling zero frames.
//     - Protocol-level control codes (0x10 disable, 0x14 hold-repeat, 0x38 disc ACK,
//       0xE4 radio enable) are handled internally; all other valid <cmd> bytes are
//       forwarded to the application callback so any button can be learned.
//
//  Inspired by: https://github.com/ValeraBat/VWCDC_Driver and the vwcdpic project.
// ============================================================================

#include "vw_cdc.h"
#include "bus_log.h"
#include "config.h"
#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_intr_alloc.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <soc/gpio_reg.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// ============================================================================
//  PROTOCOL CONSTANTS
// ============================================================================

// RX command frame header & timing thresholds (verified on VW RCD300/RCD310)
static constexpr uint8_t  CMD_HEADER_BYTE0        = 0x53;
static constexpr uint8_t  CMD_HEADER_BYTE1        = 0x2C;
static constexpr uint32_t RX_PULSE_MIN_VALID_US   = 256;
static constexpr uint32_t RX_PULSE_MIN_BIT1_US    = 1248;
static constexpr uint32_t RX_PULSE_MIN_START_US   = 3200;
static constexpr uint32_t RX_PULSE_MAX_START_US   = 7000; // Guard against NVS-masked edges
static constexpr uint8_t  RX_FRAME_BITS           = 32;
static constexpr uint8_t  RX_RING_SIZE            = 24;   // 6 command frames buffer

// Protocol-internal RX control commands (not forwarded as user buttons)
static constexpr uint8_t  RX_CMD_RADIO_DISABLE    = 0x10;
static constexpr uint8_t  RX_CMD_HOLD_REPEAT      = 0x14;
static constexpr uint8_t  RX_CMD_DISC_ACK         = 0x38;
static constexpr uint8_t  RX_CMD_RADIO_HELLO      = 0xE4;

// TX bit-bang timing & cadence
static constexpr uint32_t TX_HALF_BIT_US               = 8;    // 16 us/bit = 62.5 kHz
static constexpr uint32_t TX_INTERBYTE_GAP_US          = 874;  // Pause after bytes 0..6
static constexpr uint32_t TX_MAX_INTERBYTE_GAP_US      = 2500; // Abort split frame if RF/NVS stalled gap
static constexpr uint32_t TX_INTERFRAME_QUIET_MS       = 23;   // Post-TX quiet gap (~30.1 ms total period)
static constexpr uint32_t TX_SPLIT_RETRY_DELAY_MS      = 25;   // Clean bus-reset silence after aborted split frame
static constexpr uint32_t TX_MIN_QUIET_GAP_MS          = 20;   // Guaranteed >=20 ms quiet gap on immediate ACK/mode TX
static constexpr uint32_t RX_HELLO_RELOAD_COOLDOWN_MS  = 2500; // Cooldown against back-to-back 0xE4 reloads in PLAYING

// TX frame headers, trailers & field encodings
static constexpr uint8_t  TX_HDR_IDLE           = 0x74;
static constexpr uint8_t  TX_TRL_IDLE           = 0x7C;
static constexpr uint8_t  TX_HDR_PLAY           = 0x34;
static constexpr uint8_t  TX_TRL_PLAY           = 0x3C;
static constexpr uint8_t  TX_ACK_FRAME_MASK     = 0xDF; // Clears bit 5 on f0/f7 to ACK a valid command
static constexpr uint8_t  TX_ACK_FRAME_COUNT    = 2;    // Send 2 ACK frames (matches vwcdpic ACKcount=-4)

static constexpr uint8_t  TX_DISC_BASE          = 0xBF; // f1 = 0xBF - disc
static constexpr uint8_t  TX_STATUS_IDLE_F6     = 0x8F;
static constexpr uint8_t  TX_STATUS_LOAD_F6     = 0xEF;
static constexpr uint8_t  TX_STATUS_LEADIN_F6   = 0xAE;
static constexpr uint8_t  TX_ANNOUNCE_F5        = 0xB7;
static constexpr uint8_t  TX_PLAY_FLAGS_F6      = 0xCF;
static constexpr uint8_t  TX_ANNOUNCE_TRACK_INV = (uint8_t)(0xFF - 0x99);
static constexpr uint8_t  TX_ANNOUNCE_SEC_INV   = (uint8_t)(0xFF - 0x59);

static constexpr uint8_t  TX_SLOT_ANNOUNCE_BASE  = 0x2F; // f1 = 0x2F - disc (0x2E=CD1..0x29=CD6)
static constexpr uint8_t  TX_SLOT_ANNOUNCE_FIRST = 0x2E;
static constexpr uint8_t  TX_SLOT_ANNOUNCE_LAST  = 0x29;

// Byte 5 (playback mode) active-low wire bytes (VW RCD300-1 / vwcdavr / OEM 6-CD changer)
static constexpr uint8_t  TX_MODE_NORMAL        = 0xFF; // ~0x00: PLAY (normal)
static constexpr uint8_t  TX_MODE_MIX           = 0xDF; // ~0x20: MIX / Random (bit 5 low)
static constexpr uint8_t  TX_MODE_SCAN          = 0xEF; // ~0x10: SCAN (bit 4 low)
static constexpr uint8_t  TX_MODE_MIX_SCAN      = 0xCF; // ~0x30: MIX + SCAN (bits 4 & 5 low)

// Startup state machine phase frame counts (~30.1 ms cadence)
static constexpr uint16_t PHASE_FRAMES_ANNOUNCE_BOOT  = 48; // ~1.45 s idle presence
static constexpr uint16_t PHASE_FRAMES_LOAD_BOOT      = 36; // ~1.08 s (3x 6-disc pass)
static constexpr uint16_t PHASE_FRAMES_LOAD_RESTART   = 24; // ~0.72 s (2x 6-disc pass)
static constexpr uint16_t PHASE_FRAMES_LEAD_IN        = 16; // ~0.48 s lead-in

// ============================================================================
//  HARDWARE PINS, CALLBACK & SYNCHRONIZATION
// ============================================================================
static int s_pinClockToRadio  = -1;
static int s_pinDataToRadio   = -1;
static int s_pinDataFromRadio = -1;

static uint32_t           s_clkBitMask      = 0;
static uint32_t           s_dataBitMask     = 0;
static bool               s_rxIsrAttached   = false;

static CdcCommandCallback s_commandCallback = nullptr;
static portMUX_TYPE       s_cdcMux          = portMUX_INITIALIZER_UNLOCKED;
static portMUX_TYPE       s_txMux           = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t  s_pauseMutex      = nullptr;
static SemaphoreHandle_t  s_txMutex         = nullptr;
static uint32_t           s_pauseDepth      = 0;
static volatile bool      s_txPaused        = false;

// ============================================================================
//  EMULATED CHANGER STATE & COUNTERS (protected by s_cdcMux)
// ============================================================================
enum class TxSequenceState : uint8_t {
    IDLE,
    ANNOUNCE_PRESENCE,
    LOAD_DISC,
    LEAD_IN,
    PLAYING
};

static uint8_t         s_disc             = 1;
static uint8_t         s_track            = 1;
static bool            s_randomOn         = false;
static bool            s_scanOn           = false;
static uint8_t         s_playbackModeByte = TX_MODE_NORMAL;
static uint8_t         s_playTimeMinutes  = 0;
static uint8_t         s_playTimeSeconds  = 0;
static uint32_t        s_lastSecondTickMs = 0;
static uint32_t        s_scanOnSinceMs    = 0;
static uint32_t        s_lastLoadDiscStartMs = 0;

static TxSequenceState s_sequenceState      = TxSequenceState::ANNOUNCE_PRESENCE;
static uint16_t        s_phaseFrameIndex    = 0;
static uint16_t        s_phaseFrameTarget   = PHASE_FRAMES_ANNOUNCE_BOOT;
static uint8_t         s_discAnnounceByte   = TX_SLOT_ANNOUNCE_FIRST;
static uint8_t         s_ackFramesRemaining = 0;

static uint32_t        s_txFrameCount       = 0;
static uint32_t        s_txAbortedSplits    = 0;
static uint32_t        s_rxFrameCount       = 0;
static uint32_t        s_rxHelloCount       = 0;

// Exclusive to cdcTask (single caller of cdc_loop) + cross-task resume trigger
static uint32_t        s_lastFrameEndMs     = 0;
static uint32_t        s_nextQuietGapMs     = TX_INTERFRAME_QUIET_MS;
static bool            s_txClockArmed       = false;
static bool            s_lastTxAborted      = false;
static volatile bool   s_forceImmediateTx   = false;

// ============================================================================
//  RX RING BUFFER & ISR DECODER STATE (single-producer ISR, single-consumer task)
// ============================================================================
static volatile uint8_t  s_rxRing[RX_RING_SIZE];
static volatile uint8_t  s_rxWriteIdx        = 0;
static volatile uint8_t  s_rxReadIdx         = 0;
static volatile bool     s_rxFrameInProgress = false;
static volatile uint8_t  s_rxBitsLeftInByte  = 8;
static volatile uint8_t  s_rxBitsLeftInFrame = 0;
static volatile uint8_t  s_rxAssembledByte   = 0;
static volatile uint32_t s_rxFallingEdgeUs   = 0;
static volatile bool     s_rxInsideLowPulse  = false;

// ============================================================================
//  INTERNAL HELPERS
// ============================================================================

/**
 * @brief Convert an integer 0..99 into packed BCD (e.g. 42 -> 0x42).
 */
static inline uint8_t toBCD(uint8_t value) {
    if (value > 99) value = 99;
    return (uint8_t)(((value / 10U) << 4) | (value % 10U));
}

/**
 * @brief Recompute byte 5 (SCAN / MIX flags) of PLAY frames.
 * @note  Caller must hold s_cdcMux.
 */
static void updatePlaybackModeByteLocked() {
    if (s_scanOn && s_randomOn)      s_playbackModeByte = TX_MODE_MIX_SCAN;
    else if (s_scanOn)               s_playbackModeByte = TX_MODE_SCAN;
    else if (s_randomOn)             s_playbackModeByte = TX_MODE_MIX;
    else                             s_playbackModeByte = TX_MODE_NORMAL;
}

/**
 * @brief Update SCAN/MIX flags, timestamp SCAN activation, and recompute byte 5.
 * @return true if s_playbackModeByte changed.
 * @note  Caller must hold s_cdcMux.
 */
static bool setPlayModeLocked(bool scanOn, bool randomOn, uint32_t nowMs) {
    if (scanOn && !s_scanOn) {
        s_scanOnSinceMs = nowMs;
    }
    s_scanOn   = scanOn;
    s_randomOn = randomOn;
    uint8_t prevByte = s_playbackModeByte;
    updatePlaybackModeByteLocked();
    return (s_playbackModeByte != prevByte);
}

/**
 * @brief Reset all RX pulse-decoder state variables (used on init and resume).
 */
static void resetRxDecoderState(bool clearRingIndices) {
    if (clearRingIndices) {
        s_rxWriteIdx = 0;
        s_rxReadIdx  = 0;
    }
    s_rxFrameInProgress = false;
    s_rxBitsLeftInByte  = 8;
    s_rxBitsLeftInFrame = 0;
    s_rxAssembledByte   = 0;
    s_rxInsideLowPulse  = false;
    s_rxFallingEdgeUs   = 0;
}

/**
 * @brief Bit-bang one 8-bit byte onto CLOCK and DATA IN (SPI Mode 1) atomically.
 *
 * Keeps the 128 us byte window free from FreeRTOS/BLE/Wi-Fi preemption using
 * IRAM/ROM primitives only, leaving the 874 us inter-byte gaps interruptible.
 */
static void __attribute__((noinline)) IRAM_ATTR txSendOneByte(uint8_t byteVal) {
    const uint32_t clkMask  = s_clkBitMask;
    const uint32_t dataMask = s_dataBitMask;

    portENTER_CRITICAL(&s_txMux);
    for (int bitIdx = 7; bitIdx >= 0; --bitIdx) {
        if (((byteVal >> bitIdx) & 0x01U) != 0) {
            REG_WRITE(GPIO_OUT_W1TS_REG, dataMask);
        } else {
            REG_WRITE(GPIO_OUT_W1TC_REG, dataMask);
        }
        REG_WRITE(GPIO_OUT_W1TS_REG, clkMask);
        esp_rom_delay_us(TX_HALF_BIT_US);
        REG_WRITE(GPIO_OUT_W1TC_REG, clkMask);
        esp_rom_delay_us(TX_HALF_BIT_US);
    }
    portEXIT_CRITICAL(&s_txMux);
}

/**
 * @brief Transmit all 8 bytes + 874 us inter-byte pauses from IRAM.
 * @return true if all 8 bytes transmitted cleanly, false if stalled past gap limit.
 */
static bool __attribute__((noinline)) IRAM_ATTR txSendFrameBytes(const uint8_t frame[8]) {
    const uint32_t bothMask = s_clkBitMask | s_dataBitMask;
    int64_t byteEndUs = 0;
    for (int byteIdx = 0; byteIdx < 8; ++byteIdx) {
        if (byteIdx > 0) {
            while ((esp_timer_get_time() - byteEndUs) < (int64_t)TX_INTERBYTE_GAP_US) {
                // Keep interrupts enabled during the 874 us inter-byte pause
            }
            if ((esp_timer_get_time() - byteEndUs) > (int64_t)TX_MAX_INTERBYTE_GAP_US) {
                REG_WRITE(GPIO_OUT_W1TC_REG, bothMask);
                return false;
            }
        }
        txSendOneByte(frame[byteIdx]);
        byteEndUs = esp_timer_get_time();
    }
    REG_WRITE(GPIO_OUT_W1TC_REG, bothMask);
    return true;
}

/**
 * @brief Transmit an 8-byte status frame MSB-first and return lines to idle LOW.
 * @return true if all 8 bytes transmitted cleanly, false if paused or aborted on split gap.
 */
static bool sendFrameToRadio(const uint8_t frame[8]) {
    if (s_clkBitMask == 0 || s_dataBitMask == 0) return false;

    if (s_txMutex) {
        xSemaphoreTake(s_txMutex, portMAX_DELAY);
    }
    if (s_txPaused) {
        if (s_txMutex) xSemaphoreGive(s_txMutex);
        return false;
    }

    bool ok = txSendFrameBytes(frame);

    portENTER_CRITICAL(&s_cdcMux);
    if (ok) {
        s_txFrameCount++;
    } else {
        s_txAbortedSplits++;
    }
    portEXIT_CRITICAL(&s_cdcMux);

    if (s_txMutex) {
        xSemaphoreGive(s_txMutex);
    }
    return ok;
}

/**
 * @brief Advance the mm:ss playback clock once per second while in PLAYING state.
 */
static void tickPlayTime(uint32_t nowMs) {
    portENTER_CRITICAL(&s_cdcMux);
    if (s_sequenceState == TxSequenceState::PLAYING &&
        (nowMs - s_lastSecondTickMs) >= 1000U) {
        s_lastSecondTickMs = nowMs;
        if (++s_playTimeSeconds >= 60) {
            s_playTimeSeconds = 0;
            if (s_playTimeMinutes < 99) {
                s_playTimeMinutes++;
            }
        }
    }
    portEXIT_CRITICAL(&s_cdcMux);
}

/**
 * @brief Populate the next 8-byte TX frame without advancing the state machine.
 */
static void peekNextTxFrame(uint8_t frame[8]) {
    portENTER_CRITICAL(&s_cdcMux);

    uint8_t disc = s_disc;
    if (disc < 1) disc = 1;
    if (disc > 6) disc = 6;

    uint8_t track = s_track;
    if (track < 1)  track = 1;
    if (track > 99) track = 99;

    const uint8_t trackInv = (uint8_t)(0xFF - toBCD(track));

    switch (s_sequenceState) {
    case TxSequenceState::IDLE:
    case TxSequenceState::ANNOUNCE_PRESENCE:
        frame[0] = TX_HDR_IDLE;
        frame[1] = (uint8_t)(TX_DISC_BASE - disc);
        frame[2] = trackInv;
        frame[3] = 0xFF;
        frame[4] = 0xFF;
        frame[5] = 0xFF;
        frame[6] = TX_STATUS_IDLE_F6;
        frame[7] = TX_TRL_IDLE;
        break;

    case TxSequenceState::LOAD_DISC:
        if ((s_phaseFrameIndex & 1U) == 0U) {
            frame[0] = TX_HDR_PLAY;
            frame[1] = s_discAnnounceByte;
            frame[2] = TX_ANNOUNCE_TRACK_INV;
            frame[3] = TX_ANNOUNCE_TRACK_INV;
            frame[4] = TX_ANNOUNCE_SEC_INV;
            frame[5] = TX_ANNOUNCE_F5;
            frame[6] = 0xFF;
            frame[7] = TX_TRL_PLAY;
        } else {
            frame[0] = TX_HDR_PLAY;
            frame[1] = (uint8_t)(TX_DISC_BASE - disc);
            frame[2] = trackInv;
            frame[3] = 0xFF;
            frame[4] = 0xFF;
            frame[5] = 0xFF;
            frame[6] = TX_STATUS_LOAD_F6;
            frame[7] = TX_TRL_PLAY;
        }
        break;

    case TxSequenceState::LEAD_IN:
        if ((s_phaseFrameIndex & 1U) == 0U) {
            frame[0] = TX_HDR_PLAY;
            frame[1] = (uint8_t)(TX_SLOT_ANNOUNCE_BASE - disc);
            frame[2] = TX_ANNOUNCE_TRACK_INV;
            frame[3] = TX_ANNOUNCE_TRACK_INV;
            frame[4] = TX_ANNOUNCE_SEC_INV;
            frame[5] = TX_ANNOUNCE_F5;
            frame[6] = 0xFF;
            frame[7] = TX_TRL_PLAY;
        } else {
            frame[0] = TX_HDR_PLAY;
            frame[1] = (uint8_t)(TX_DISC_BASE - disc);
            frame[2] = trackInv;
            frame[3] = 0xFF;
            frame[4] = 0xFF;
            frame[5] = 0xFF;
            frame[6] = TX_STATUS_LEADIN_F6;
            frame[7] = TX_TRL_PLAY;
        }
        break;

    case TxSequenceState::PLAYING:
        frame[0] = TX_HDR_PLAY;
        frame[1] = (uint8_t)(TX_DISC_BASE - disc);
        frame[2] = trackInv;
        frame[3] = (uint8_t)(0xFF - toBCD(s_playTimeMinutes));
        frame[4] = (uint8_t)(0xFF - toBCD(s_playTimeSeconds));
        frame[5] = s_playbackModeByte;
        frame[6] = TX_PLAY_FLAGS_F6;
        frame[7] = TX_TRL_PLAY;
        break;
    }

    if (s_ackFramesRemaining > 0) {
        frame[0] &= TX_ACK_FRAME_MASK;
        frame[7] &= TX_ACK_FRAME_MASK;
    }

    portEXIT_CRITICAL(&s_cdcMux);
}

/**
 * @brief Advance startup state machine and ACK counter after a clean 8-byte TX.
 */
static void advanceTxSequence() {
    uint32_t nowMs = millis();
    portENTER_CRITICAL(&s_cdcMux);

    if (s_ackFramesRemaining > 0) {
        s_ackFramesRemaining--;
    }

    switch (s_sequenceState) {
    case TxSequenceState::IDLE:
        break;

    case TxSequenceState::ANNOUNCE_PRESENCE:
        if (++s_phaseFrameIndex >= s_phaseFrameTarget) {
            s_sequenceState       = TxSequenceState::LOAD_DISC;
            s_phaseFrameIndex     = 0;
            s_phaseFrameTarget    = PHASE_FRAMES_LOAD_BOOT;
            s_discAnnounceByte    = TX_SLOT_ANNOUNCE_FIRST;
            s_lastLoadDiscStartMs = nowMs;
        }
        break;

    case TxSequenceState::LOAD_DISC:
        if ((s_phaseFrameIndex & 1U) == 0U) {
            // Cycle through magazine slots 0x2E..0x29 (6 discs) then wrap
            s_discAnnounceByte = (s_discAnnounceByte == TX_SLOT_ANNOUNCE_LAST)
                                 ? TX_SLOT_ANNOUNCE_FIRST
                                 : (uint8_t)(s_discAnnounceByte - 1);
        }
        if (++s_phaseFrameIndex >= s_phaseFrameTarget) {
            s_sequenceState    = TxSequenceState::LEAD_IN;
            s_phaseFrameIndex  = 0;
            s_phaseFrameTarget = PHASE_FRAMES_LEAD_IN;
        }
        break;

    case TxSequenceState::LEAD_IN:
        if (++s_phaseFrameIndex >= s_phaseFrameTarget) {
            s_sequenceState = TxSequenceState::PLAYING;
        }
        break;

    case TxSequenceState::PLAYING:
        break;
    }

    portEXIT_CRITICAL(&s_cdcMux);
}

// ============================================================================
//  RX — INTERRUPT SERVICE ROUTINE
// ============================================================================

/**
 * @brief GPIO CHANGE ISR on DATA OUT measuring LOW pulse durations.
 *
 * IRAM_ATTR is mandatory because flash cache is disabled during NVS/OTA writes.
 * UART logging or blocking calls are forbidden here; decoded bytes are pushed
 * into s_rxRing[] for processing inside cdc_loop().
 */
static void IRAM_ATTR dataOutPulseIsr(void* arg) {
    (void)arg;
    if (s_pinDataFromRadio < 0 || s_pinDataFromRadio >= 32) return;

    uint32_t nowUs = (uint32_t)esp_timer_get_time();
    bool level = ((REG_READ(GPIO_IN_REG) >> (uint32_t)s_pinDataFromRadio) & 1U) != 0;

    if (!level) {
        // Falling edge: start measuring LOW pulse
        s_rxFallingEdgeUs  = nowUs;
        s_rxInsideLowPulse = true;
        return;
    }

    // Rising edge: classify completed LOW pulse
    if (!s_rxInsideLowPulse) return;
    uint32_t lowDurationUs = nowUs - s_rxFallingEdgeUs;
    s_rxInsideLowPulse = false;

    if (lowDurationUs < RX_PULSE_MIN_VALID_US) return;
    if (lowDurationUs > RX_PULSE_MAX_START_US) {
        s_rxFrameInProgress = false;
        return;
    }

    if (lowDurationUs >= RX_PULSE_MIN_START_US) {
        s_rxFrameInProgress = true;
        s_rxBitsLeftInFrame = RX_FRAME_BITS;
        s_rxBitsLeftInByte  = 8;
        s_rxAssembledByte   = 0;
        return;
    }

    if (!s_rxFrameInProgress) return;

    s_rxAssembledByte = (uint8_t)((s_rxAssembledByte << 1)
                      | ((lowDurationUs >= RX_PULSE_MIN_BIT1_US) ? 1U : 0U));
    s_rxBitsLeftInByte  = (uint8_t)(s_rxBitsLeftInByte - 1U);
    s_rxBitsLeftInFrame = (uint8_t)(s_rxBitsLeftInFrame - 1U);

    if (s_rxBitsLeftInByte == 0) {
        uint8_t nextWriteIdx = (uint8_t)((s_rxWriteIdx + 1U) % RX_RING_SIZE);
        if (nextWriteIdx != s_rxReadIdx) {
            s_rxRing[s_rxWriteIdx] = s_rxAssembledByte;
            s_rxWriteIdx = nextWriteIdx;
        }
        s_rxBitsLeftInByte = 8;
        s_rxAssembledByte  = 0;
    }

    if (s_rxBitsLeftInFrame == 0) {
        s_rxFrameInProgress = false;
    }
}

// ============================================================================
//  RX — TASK-CONTEXT FRAME DECODER
// ============================================================================

/**
 * @brief Queue a 2-frame ACK and transition into LOAD_DISC if waking from IDLE
 *        (or from ANNOUNCE_PRESENCE on 0xE4 enable).
 * @note  Caller must hold s_cdcMux.
 */
static void queueAckAndMaybeLoadDiscLocked(bool wakeFromAnnounce, uint16_t targetFrames,
                                           bool resetPlayClock, uint32_t nowMs) {
    s_ackFramesRemaining = TX_ACK_FRAME_COUNT;
    s_forceImmediateTx   = true;

    bool shouldLoad = (s_sequenceState == TxSequenceState::IDLE) ||
                      (wakeFromAnnounce && s_sequenceState == TxSequenceState::ANNOUNCE_PRESENCE);
    if (!shouldLoad) {
        return;
    }
    if (s_sequenceState != TxSequenceState::LOAD_DISC) {
        s_discAnnounceByte = TX_SLOT_ANNOUNCE_FIRST;
    }
    s_sequenceState       = TxSequenceState::LOAD_DISC;
    s_phaseFrameIndex     = 0;
    s_phaseFrameTarget    = targetFrames;
    s_lastLoadDiscStartMs = nowMs;
    if (resetPlayClock) {
        s_playTimeMinutes  = 0;
        s_playTimeSeconds  = 0;
        s_lastSecondTickMs = nowMs;
    }
}

/**
 * @brief Scan s_rxRing[] for valid `53 2C <cmd> <~cmd>` command frames.
 */
static void dispatchReceivedCommands() {
    while (true) {
        uint8_t bytesReady =
            (uint8_t)((s_rxWriteIdx - s_rxReadIdx + RX_RING_SIZE) % RX_RING_SIZE);
        if (bytesReady < 4) break;

        uint8_t b0 = s_rxRing[s_rxReadIdx];
        uint8_t b1 = s_rxRing[(s_rxReadIdx + 1U) % RX_RING_SIZE];
        uint8_t b2 = s_rxRing[(s_rxReadIdx + 2U) % RX_RING_SIZE];
        uint8_t b3 = s_rxRing[(s_rxReadIdx + 3U) % RX_RING_SIZE];

        if (b0 != CMD_HEADER_BYTE0 ||
            b1 != CMD_HEADER_BYTE1 ||
            (uint8_t)(b2 + b3) != 0xFF ||
            (b2 & 0x03U) != 0U) {
            // Advance by 1 byte to resynchronize on the next valid frame header
            s_rxReadIdx = (uint8_t)((s_rxReadIdx + 1U) % RX_RING_SIZE);
            continue;
        }

        if (b2 == 0x00U) {
            // Ignore periodic zero-poll frame (53 2C 00 FF)
            s_rxReadIdx = (uint8_t)((s_rxReadIdx + 4U) % RX_RING_SIZE);
            continue;
        }

        portENTER_CRITICAL(&s_cdcMux);
        s_rxFrameCount++;
        if (b2 == RX_CMD_RADIO_HELLO) {
            s_rxHelloCount++;
        }
        portEXIT_CRITICAL(&s_cdcMux);

        if (b2 == RX_CMD_HOLD_REPEAT) {
            busLog_push(BusLogCat::CDC_RX, "RX %02X %02X %02X %02X (hold repeat)",
                        b0, b1, b2, b3);
        } else if (b2 == RX_CMD_RADIO_DISABLE) {
            busLog_push(BusLogCat::CDC_RX, "RX %02X %02X %02X %02X (radio disable)",
                        b0, b1, b2, b3);
            uint32_t nowMs = millis();
            portENTER_CRITICAL(&s_cdcMux);
            s_ackFramesRemaining = TX_ACK_FRAME_COUNT;
            s_sequenceState      = TxSequenceState::IDLE;
            s_phaseFrameIndex    = 0;
            setPlayModeLocked(false, false, nowMs);
            portEXIT_CRITICAL(&s_cdcMux);
            s_forceImmediateTx = true;
        } else if (b2 == RX_CMD_DISC_ACK) {
            busLog_push(BusLogCat::CDC_RX, "RX %02X %02X %02X %02X (disc ACK)",
                        b0, b1, b2, b3);
            uint32_t nowMs = millis();
            portENTER_CRITICAL(&s_cdcMux);
            queueAckAndMaybeLoadDiscLocked(true, PHASE_FRAMES_LOAD_BOOT, false, nowMs);
            portEXIT_CRITICAL(&s_cdcMux);
        } else if (b2 == RX_CMD_RADIO_HELLO) {
            busLog_push(BusLogCat::CDC_RX, "RX %02X %02X %02X %02X (radio enable)",
                        b0, b1, b2, b3);
            uint32_t nowMs = millis();
            portENTER_CRITICAL(&s_cdcMux);
            s_ackFramesRemaining = TX_ACK_FRAME_COUNT;
            s_forceImmediateTx   = true;
            if (s_sequenceState == TxSequenceState::PLAYING && s_scanOn) {
                // Head units that emit 0xE4 (Do_PLAY) to exit SCAN back to normal PLAY
                setPlayModeLocked(false, s_randomOn, nowMs);
            } else {
                bool canReloadFromPlaying =
                    (s_sequenceState == TxSequenceState::PLAYING) &&
                    ((nowMs - s_lastLoadDiscStartMs) >= RX_HELLO_RELOAD_COOLDOWN_MS);
                if (s_sequenceState == TxSequenceState::IDLE ||
                    s_sequenceState == TxSequenceState::ANNOUNCE_PRESENCE ||
                    canReloadFromPlaying) {
                    s_discAnnounceByte    = TX_SLOT_ANNOUNCE_FIRST;
                    s_sequenceState       = TxSequenceState::LOAD_DISC;
                    s_phaseFrameIndex     = 0;
                    s_phaseFrameTarget    = PHASE_FRAMES_LOAD_BOOT;
                    s_lastLoadDiscStartMs = nowMs;
                    s_playTimeMinutes     = 0;
                    s_playTimeSeconds     = 0;
                    s_lastSecondTickMs    = nowMs;
                }
            }
            portEXIT_CRITICAL(&s_cdcMux);
        } else {
            uint32_t nowMs = millis();
            portENTER_CRITICAL(&s_cdcMux);
            queueAckAndMaybeLoadDiscLocked(false, PHASE_FRAMES_LOAD_BOOT, false, nowMs);
            portEXIT_CRITICAL(&s_cdcMux);
            busLog_push(BusLogCat::CDC_RX, "RX %02X %02X %02X %02X (cmd 0x%02X)",
                        b0, b1, b2, b3, b2);
            if (s_commandCallback) {
                // Invoke application handler in CDC task context (for mapped or learned buttons)
                s_commandCallback(b2);
            }
        }

        s_rxReadIdx = (uint8_t)((s_rxReadIdx + 4U) % RX_RING_SIZE);
    }
}

// ============================================================================
//  PUBLIC API
// ============================================================================

void cdc_init(int clockPin, int dataToRadioPin, int dataFromRadioPin,
              CdcCommandCallback onCommand) {
    Serial.printf("[CDC] Init (bit-bang): CLK=%d DATA-IN=%d DATA-OUT=%d\n",
                  clockPin, dataToRadioPin, dataFromRadioPin);

    if (!s_pauseMutex) {
        s_pauseMutex = xSemaphoreCreateMutex();
    }
    if (!s_txMutex) {
        s_txMutex = xSemaphoreCreateMutex();
    }
    s_pauseDepth = 0;
    s_txPaused   = false;

    s_pinClockToRadio  = clockPin;
    s_pinDataToRadio   = dataToRadioPin;
    s_pinDataFromRadio = dataFromRadioPin;
    s_clkBitMask  = (clockPin >= 0 && clockPin < 32) ? (1UL << (uint32_t)clockPin) : 0;
    s_dataBitMask = (dataToRadioPin >= 0 && dataToRadioPin < 32) ? (1UL << (uint32_t)dataToRadioPin) : 0;
    s_commandCallback  = onCommand;

    REG_WRITE(GPIO_OUT_W1TC_REG, s_clkBitMask | s_dataBitMask);
    uint64_t txPinMask = 0;
    if (s_pinClockToRadio >= 0 && s_pinClockToRadio < 32) {
        txPinMask |= (1ULL << (uint32_t)s_pinClockToRadio);
    }
    if (s_pinDataToRadio >= 0 && s_pinDataToRadio < 32) {
        txPinMask |= (1ULL << (uint32_t)s_pinDataToRadio);
    }
    if (txPinMask != 0) {
        gpio_config_t txCfg = {};
        txCfg.pin_bit_mask = txPinMask;
        txCfg.mode         = GPIO_MODE_OUTPUT;
        txCfg.pull_up_en   = GPIO_PULLUP_DISABLE;
        txCfg.pull_down_en = GPIO_PULLDOWN_ENABLE;
        txCfg.intr_type    = GPIO_INTR_DISABLE;
        gpio_config(&txCfg);
        REG_WRITE(GPIO_OUT_W1TC_REG, s_clkBitMask | s_dataBitMask);
    }

    resetRxDecoderState(true);

    if (s_pinDataFromRadio >= 0 && s_pinDataFromRadio < 32) {
        esp_err_t svcErr = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
        (void)svcErr;
        if (s_rxIsrAttached) {
            gpio_intr_disable((gpio_num_t)s_pinDataFromRadio);
            gpio_isr_handler_remove((gpio_num_t)s_pinDataFromRadio);
            s_rxIsrAttached = false;
        }
        gpio_config_t rxCfg = {};
        rxCfg.pin_bit_mask = (1ULL << (uint32_t)s_pinDataFromRadio);
        rxCfg.mode         = GPIO_MODE_INPUT;
        rxCfg.pull_up_en   = GPIO_PULLUP_ENABLE;
        rxCfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        rxCfg.intr_type    = GPIO_INTR_ANYEDGE;
        gpio_config(&rxCfg);
        if (gpio_isr_handler_add((gpio_num_t)s_pinDataFromRadio,
                                 dataOutPulseIsr, nullptr) == ESP_OK) {
            s_rxIsrAttached = true;
            gpio_intr_enable((gpio_num_t)s_pinDataFromRadio);
        }
    }

    uint32_t initMs = millis();
    portENTER_CRITICAL(&s_cdcMux);
    s_disc                = 1;
    s_track               = 1;
    s_randomOn            = false;
    s_scanOn              = false;
    s_scanOnSinceMs       = 0;
    s_lastLoadDiscStartMs = initMs;
    s_playbackModeByte    = TX_MODE_NORMAL;
    s_playTimeMinutes     = 0;
    s_playTimeSeconds     = 0;
    s_lastSecondTickMs    = initMs;
    s_sequenceState       = TxSequenceState::ANNOUNCE_PRESENCE;
    s_phaseFrameIndex     = 0;
    s_phaseFrameTarget    = PHASE_FRAMES_ANNOUNCE_BOOT;
    s_discAnnounceByte    = TX_SLOT_ANNOUNCE_FIRST;
    s_ackFramesRemaining  = 0;
    s_txFrameCount        = 0;
    s_txAbortedSplits     = 0;
    s_rxFrameCount        = 0;
    s_rxHelloCount        = 0;
    portEXIT_CRITICAL(&s_cdcMux);

    s_txClockArmed     = false;
    s_lastTxAborted    = false;
    s_lastFrameEndMs   = initMs - TX_INTERFRAME_QUIET_MS;
    s_nextQuietGapMs   = TX_INTERFRAME_QUIET_MS;
    s_forceImmediateTx = false;
    Serial.println("[CDC] Init complete");
}

void cdc_loop() {
    dispatchReceivedCommands();

#if CDC_SCAN_AUTO_OFF_MS > 0U
    {
        uint32_t checkMs = millis();
        portENTER_CRITICAL(&s_cdcMux);
        if (s_scanOn && (checkMs - s_scanOnSinceMs) >= CDC_SCAN_AUTO_OFF_MS) {
            if (setPlayModeLocked(false, s_randomOn, checkMs)) {
                s_forceImmediateTx = true;
            }
        }
        portEXIT_CRITICAL(&s_cdcMux);
    }
#endif

    if (s_txPaused) {
        return;
    }

    uint32_t nowMs = millis();
    if (!s_txClockArmed) {
        s_txClockArmed   = true;
        s_lastFrameEndMs = nowMs - TX_INTERFRAME_QUIET_MS;
        s_nextQuietGapMs = TX_INTERFRAME_QUIET_MS;
        portENTER_CRITICAL(&s_cdcMux);
        s_lastSecondTickMs = nowMs;
        portEXIT_CRITICAL(&s_cdcMux);
    }

    uint32_t quietElapsedMs  = nowMs - s_lastFrameEndMs;
    uint32_t requiredQuietMs = (s_forceImmediateTx && !s_lastTxAborted)
                             ? TX_MIN_QUIET_GAP_MS
                             : s_nextQuietGapMs;
    if (quietElapsedMs < requiredQuietMs) {
        return;
    }
    s_forceImmediateTx = false;

    tickPlayTime(nowMs);

    uint8_t frame[8];
    peekNextTxFrame(frame);
    bool sentOk = sendFrameToRadio(frame);
    uint32_t endMs = millis();
    if (sentOk) {
        advanceTxSequence();
        s_lastTxAborted  = false;
        s_lastFrameEndMs = endMs;
        s_nextQuietGapMs = TX_INTERFRAME_QUIET_MS;
    } else if (!s_txPaused) {
        // Split frame aborted: enforce full bus-reset silence before retrying
        s_lastTxAborted  = true;
        s_lastFrameEndMs = endMs;
        s_nextQuietGapMs = TX_SPLIT_RETRY_DELAY_MS;
    }
}

void cdc_setDiscTrack(uint8_t disc, uint8_t track) {
    portENTER_CRITICAL(&s_cdcMux);
    s_disc  = disc;
    s_track = track;
    portEXIT_CRITICAL(&s_cdcMux);
}

void cdc_restartInit() {
    uint8_t discSnapshot;
    uint32_t nowMs = millis();
    portENTER_CRITICAL(&s_cdcMux);
    if (s_sequenceState != TxSequenceState::LOAD_DISC) {
        s_discAnnounceByte = TX_SLOT_ANNOUNCE_FIRST;
    }
    s_sequenceState       = TxSequenceState::LOAD_DISC;
    s_phaseFrameIndex     = 0;
    s_phaseFrameTarget    = PHASE_FRAMES_LOAD_RESTART;
    s_lastLoadDiscStartMs = nowMs;
    s_lastSecondTickMs    = nowMs;
    discSnapshot          = s_disc;
    portEXIT_CRITICAL(&s_cdcMux);

    s_forceImmediateTx = true;
    Serial.printf("[CDC] Restart init -> CD%u\n", discSnapshot);
}

void cdc_setRandom(bool on) {
    uint32_t nowMs = millis();
    portENTER_CRITICAL(&s_cdcMux);
    if (setPlayModeLocked(s_scanOn, on, nowMs)) {
        s_forceImmediateTx = true;
    }
    portEXIT_CRITICAL(&s_cdcMux);
}

void cdc_setScan(bool on) {
    uint32_t nowMs = millis();
    portENTER_CRITICAL(&s_cdcMux);
    if (setPlayModeLocked(on, s_randomOn, nowMs)) {
        s_forceImmediateTx = true;
    }
    portEXIT_CRITICAL(&s_cdcMux);
}

void cdc_setPlayMode(bool scanOn, bool randomOn) {
    uint32_t nowMs = millis();
    portENTER_CRITICAL(&s_cdcMux);
    if (setPlayModeLocked(scanOn, randomOn, nowMs)) {
        s_forceImmediateTx = true;
    }
    portEXIT_CRITICAL(&s_cdcMux);
}

bool cdc_toggleScan() {
    uint32_t nowMs = millis();
    portENTER_CRITICAL(&s_cdcMux);
    bool next = !s_scanOn;
    if (setPlayModeLocked(next, s_randomOn, nowMs)) {
        s_forceImmediateTx = true;
    }
    portEXIT_CRITICAL(&s_cdcMux);
    return next;
}

bool cdc_toggleRandom() {
    uint32_t nowMs = millis();
    portENTER_CRITICAL(&s_cdcMux);
    bool next = !s_randomOn;
    if (setPlayModeLocked(s_scanOn, next, nowMs)) {
        s_forceImmediateTx = true;
    }
    portEXIT_CRITICAL(&s_cdcMux);
    return next;
}

bool cdc_isScan() {
    portENTER_CRITICAL(&s_cdcMux);
    bool active = s_scanOn;
    portEXIT_CRITICAL(&s_cdcMux);
    return active;
}

bool cdc_isRandom() {
    portENTER_CRITICAL(&s_cdcMux);
    bool active = s_randomOn;
    portEXIT_CRITICAL(&s_cdcMux);
    return active;
}

void cdc_setPlayTime(uint8_t minutes, uint8_t seconds) {
    if (minutes > 99) minutes = 99;
    if (seconds > 59) seconds = 59;

    portENTER_CRITICAL(&s_cdcMux);
    s_playTimeMinutes  = minutes;
    s_playTimeSeconds  = seconds;
    s_lastSecondTickMs = millis();
    portEXIT_CRITICAL(&s_cdcMux);
}

void cdc_pause(bool pause) {
    if (s_pauseMutex) xSemaphoreTake(s_pauseMutex, portMAX_DELAY);
    if (pause) {
        if (s_pauseDepth == 0) {
            s_txPaused = true;
            // Lock order is strictly s_pauseMutex -> s_txMutex; wait for any
            // in-flight TX frame to finish before NVS/flash writes proceed.
            if (s_txMutex) {
                xSemaphoreTake(s_txMutex, portMAX_DELAY);
                xSemaphoreGive(s_txMutex);
            }
            if (s_pinDataFromRadio >= 0 && s_rxIsrAttached) {
                gpio_intr_disable((gpio_num_t)s_pinDataFromRadio);
            }
        }
        s_pauseDepth++;
    } else if (s_pauseDepth > 0) {
        s_pauseDepth--;
        if (s_pauseDepth == 0) {
            resetRxDecoderState(false);
            if (s_pinDataFromRadio >= 0 && s_rxIsrAttached) {
                gpio_intr_enable((gpio_num_t)s_pinDataFromRadio);
            }
            s_lastTxAborted    = false;
            s_txPaused         = false;
            s_forceImmediateTx = true;
        }
    }
    if (s_pauseMutex) xSemaphoreGive(s_pauseMutex);
}

CdcStats cdc_getStats() {
    CdcStats stats = {};
    portENTER_CRITICAL(&s_cdcMux);
    stats.txFrames        = s_txFrameCount;
    stats.txAbortedSplits = s_txAbortedSplits;
    stats.rxFrames        = s_rxFrameCount;
    stats.rxHelloCount    = s_rxHelloCount;
    portEXIT_CRITICAL(&s_cdcMux);
    return stats;
}
