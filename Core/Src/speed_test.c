#include "speed_test.h"
#include "test_console.h"
#include "fdcan.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* CubeMars AK V3 software manual §§2.1.4, 2.1.8, 2.3.1.
 * All motion is owned by the foreground state machine. IRQs only capture data. */
enum {
    MOTOR_COUNT = 2, BOTH_MOTORS = (1U << MOTOR_COUNT) - 1U, ERPM_PER_RPM = 21 * 16,
    CURRENT_BASE = 1 << 8, SPEED_BASE = 3 << 8, DISABLE_BASE = 15 << 8, FEEDBACK_BASE = 0x29 << 8,
    PERIOD_MS = 20, FEEDBACK_MAX_MS = 100, HOLD_MS = 800, LIMIT_MS = 8000,
    SPEED_TEST_MS = 5000, SPEED_TEST_RPM_MILLI = 5000,
    RELEASE_MS = 200, REST_MS = 250, TRACK_MS = 200, HEARTBEAT_MS = 500,
    IQ_TRIP_CENTIAMPS = 500, BOARD_TRIP_C = 50, REST_IQ_CENTIAMPS = 50,
    RX_SLOTS = 16, MAX_RPM_MILLI = 65000, COMMISSION_RPM_MILLI = 10000,
    COMMISSION_ERPM = COMMISSION_RPM_MILLI * ERPM_PER_RPM / 1000,
    MIN_HOLD_MS = 300, TORQUE_TRIP_ERPM = 10 * ERPM_PER_RPM,
    MAX_COMMAND_MA = 4000, CURRENT_SLEW_MA_PER_S = 1000,
    /* V3 manual §§2.1, 2.2: AKH70-16 KV41 output Kt = 2.8334 Nm/A. */
    KT_TIMES_10000 = 28334, MAX_TORQUE_MNM = MAX_COMMAND_MA * KT_TIMES_10000 / 10000
};

typedef enum { IDLE, RAMP_UP, HOLD, RELEASING, FAULT } State;
static const char *const stateName[] = {"idle","ramp-up","hold","disable","fault"};
typedef struct { uint32_t tick; uint8_t motor, data[8]; } Sample;
typedef struct {
    bool seen, rest, tracking, qualified;
    uint32_t lastRx, restSince, trackingSince, lastTracked, rxCount;
    int erpm, iq, temp, error;
    uint32_t txSlot, firstDisable;
} Motor;
static Motor motors[MOTOR_COUNT]; /* Index 0 is CAN ID 1, index 1 is CAN ID 2. */
/* For a forward speed request the mirrored ID 2 needs negative drive-native ERPM. */
static const int speedDirection[MOTOR_COUNT] = {1, -1};
static Sample samples[RX_SLOTS];
static volatile unsigned rxHead, rxTail;
typedef struct {
    const char *source;
    uint32_t detail, lec, tec, rec;
} CanIncident;
static volatile CanIncident irqIncident;
static CanIncident firstCanIncident;
static CanIncident retryIncident;
typedef enum { ACK_UNUSED, ACK_PENDING, ACK_RECOVERED } SpeedAckRetry;
static SpeedAckRetry speedAck;
static uint32_t recoveredAcks;
static volatile uint32_t irqErrors, handledErrors;
static State state;
typedef enum { NO_CONTROL, SPEED_CONTROL, CHART_SPEED, TORQUE_CONTROL, ID1_SPEED_TEST, ID2_SPEED_TEST, BOTH_SPEED_TEST } ControlMode;
static ControlMode mode;
static const char *const modeName[] = {"none","speed","chart-speed","torque-current","id1-speed-test","id2-speed-test","both-speed-test"};
static const char *fault;
/* Only a manual reset starts this check. Motion stays latched off throughout. */
typedef enum { CHECK_OFF, CHECK_FEEDBACK, CHECK_DISABLE_ACK, CHECK_STANDSTILL } CanResetCheck;
static const char *const checkName[] = {"off","feedback","disable-ack","standstill"};
static CanResetCheck canResetCheck;
static bool canCheckRequired;
static uint32_t checkStarted;
static bool canReady, commissioned, regen, lowPassCandidate, stopUnconfirmed;
static bool busOff, busDegraded, pendingDisable;
static unsigned disableIssued, disableDelivered, disableAcked, faultMotor;
static uint32_t testStart, holdStart, lastTx, stopStart;
static uint32_t txCount, canErrors, lastStatus, lastBusCheck, runElapsed;
static bool streamEnabled;
static uint32_t pending, pendingSince;
static FDCAN_ErrorCountersTypeDef counters;
static int commandErpm, targetErpm;
static int targetRpmMilli, requestedMNm, fixtureLimitMNm, activeFixtureMNm;
/* A nonzero RAM-only session limit confirms the fixture and regen for torque.
 * The separate fixture/regen commands still grant permission for one run. */
static int benchLimitMNm;
static int commandMA, targetMA, rampMilliErpm;
static int accelMilli = 20000; /* Milli-RPM/s. A stop releases the drive to coast. */
static bool checkingLowSpeed, monitorHeartbeat, heartbeatSeen;
static volatile bool stopRequested;
static uint32_t lastHeartbeat;
static uint32_t holdMs = HOLD_MS;
static char line[40];
static unsigned lineLen;
static bool discardLine;

static bool driving(void)
{
    return state == RAMP_UP || state == HOLD;
}

static unsigned targetsForMode(ControlMode requested)
{
    if (requested == ID1_SPEED_TEST) return 1U << 0;
    if (requested == ID2_SPEED_TEST) return 1U << 1;
    return BOTH_MOTORS;
}

static bool timedSpeedTest(ControlMode requested)
{
    return requested == ID1_SPEED_TEST || requested == ID2_SPEED_TEST || requested == BOTH_SPEED_TEST;
}

static unsigned commandTargets(void)
{
    /* A manual CAN reset always checks both drives before clearing a fault. */
    return canResetCheck == CHECK_OFF ? targetsForMode(mode) : BOTH_MOTORS;
}

static void notice(const char *s)
{
    Console_Write(s);
    Console_Write("\r\n");
}

static bool startCan(void)
{
    FDCAN_FilterTypeDef f = {0};
    f.IdType = FDCAN_EXTENDED_ID;
    f.FilterType = FDCAN_FILTER_DUAL;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1 = FEEDBACK_BASE + 1;
    f.FilterID2 = FEEDBACK_BASE + 2;
    /* NBTP stores each setting minus one. H7 CCU divider code zero means /1. */
    const uint32_t nbtp = (2U << FDCAN_NBTP_NBRP_Pos) | (11U << FDCAN_NBTP_NTSEG1_Pos) |
                          (2U << FDCAN_NBTP_NTSEG2_Pos) | (2U << FDCAN_NBTP_NSJW_Pos);
    if (HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN) != 48000000U ||
        (FDCAN_CCU->CCFG & FDCANCCU_CCFG_CDIV) || hfdcan1.Instance->NBTP != nbtp) return false;
    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                    FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) return false;
    const uint32_t events = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
        FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING |
        FDCAN_IT_ARB_PROTOCOL_ERROR | FDCAN_IT_DATA_PROTOCOL_ERROR | FDCAN_IT_RAM_ACCESS_FAILURE;
    return HAL_FDCAN_ActivateNotification(&hfdcan1, events, 0) == HAL_OK &&
           HAL_FDCAN_Start(&hfdcan1) == HAL_OK;
}

/* Only FDCAN1 IT0 writes this record. Keep the first event in a batch until
 * foreground has copied it. A later successful CAN frame can clear LEC. */
static void recordCanIrq(const char *source, uint32_t detail)
{
    if (irqErrors == handledErrors) {
        FDCAN_ProtocolStatusTypeDef p;
        FDCAN_ErrorCountersTypeDef c;
        HAL_FDCAN_GetProtocolStatus(&hfdcan1, &p);
        HAL_FDCAN_GetErrorCounters(&hfdcan1, &c);
        irqIncident = (CanIncident){source, detail, p.LastErrorCode, c.TxErrorCnt, c.RxErrorCnt};
    }
    irqErrors++;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *h, uint32_t events)
{
    if (h != &hfdcan1) return;
    if (events & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) recordCanIrq("rx-fifo-lost", events);
    unsigned n = HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0);
    while (n--) {
        FDCAN_RxHeaderTypeDef hdr;
        Sample s;
        /* HAL copies by wire DLC before returning the header for validation. */
        uint8_t payload[64];
        if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &hdr, payload) != HAL_OK) {
            recordCanIrq("rx-read", h->ErrorCode);
            break;
        }
        if ((hdr.Identifier != FEEDBACK_BASE + 1 && hdr.Identifier != FEEDBACK_BASE + 2) ||
            hdr.IdType != FDCAN_EXTENDED_ID ||
            hdr.RxFrameType != FDCAN_DATA_FRAME || hdr.FDFormat != FDCAN_CLASSIC_CAN ||
            hdr.DataLength != FDCAN_DLC_BYTES_8) {
            recordCanIrq("rx-invalid-header", hdr.Identifier);
            continue;
        }
        unsigned next = (rxHead + 1U) % RX_SLOTS;
        if (next == rxTail) {
            recordCanIrq("rx-queue-full", 0);
            continue;
        }
        s.motor = (uint8_t)(hdr.Identifier - FEEDBACK_BASE - 1);
        s.tick = HAL_GetTick();
        memcpy(s.data, payload, sizeof s.data);
        samples[rxHead] = s;
        __DMB();
        rxHead = next;
    }
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *h, uint32_t events)
{
    if (h == &hfdcan1 && events) recordCanIrq("controller-status", events);
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *h)
{
    if (h == &hfdcan1) {
        uint32_t flags = h->ErrorCode;
        const char *source = "HAL";
        if (flags & HAL_FDCAN_ERROR_PROTOCOL_ARBT) source = "nominal-protocol";
        else if (flags & HAL_FDCAN_ERROR_PROTOCOL_DATA) source = "data-protocol";
        else if (flags & HAL_FDCAN_ERROR_RAM_ACCESS) source = "message-RAM";
        recordCanIrq(source, flags);
        h->ErrorCode = HAL_FDCAN_ERROR_NONE; /* HAL otherwise repeats this callback. */
    }
}

static void cancelTx(void)
{
    if (canReady && pending) (void)HAL_FDCAN_AbortTxRequest(&hfdcan1, pending);
}

static void failCanCheck(const char *reason)
{
    if (canResetCheck == CHECK_OFF) return;
    cancelTx();
    canResetCheck = CHECK_OFF;
    notice(reason);
}

static bool updateTxCompletion(void)
{
    bool ok = true;
    for (unsigned i = 0; i < MOTOR_COUNT; i++) {
        uint32_t slot = motors[i].txSlot;
        if (!slot || (hfdcan1.Instance->TXBRP & slot)) continue;
        if (hfdcan1.Instance->TXBTO & slot) {
            txCount++;
            if (pendingDisable) disableDelivered |= 1U << i;
        } else ok = false;
        pending &= ~slot;
        motors[i].txSlot = 0;
    }
    return ok;
}

static bool transmit(bool disable, uint32_t now)
{
    FDCAN_TxHeaderTypeDef h = {0};
    unsigned base = disable ? DISABLE_BASE : (mode == TORQUE_CONTROL ? CURRENT_BASE : SPEED_BASE);
    h.IdType = FDCAN_EXTENDED_ID;
    h.TxFrameType = FDCAN_DATA_FRAME;
    h.DataLength = disable ? FDCAN_DLC_BYTES_0 : FDCAN_DLC_BYTES_4;
    h.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    h.BitRateSwitch = FDCAN_BRS_OFF;
    h.FDFormat = FDCAN_CLASSIC_CAN;
    h.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    if (pending || !canReady || busOff) return false;
    bool ok = true;
    pendingDisable = disable;
    pendingSince = now;
    lastTx = now;
    for (unsigned i = 0; i < MOTOR_COUNT; i++) {
        unsigned bit = 1U << i;
        if (!(commandTargets() & bit)) continue;
        if (disable && (disableAcked & bit)) continue;
        h.Identifier = base + i + 1;
        uint32_t v = (uint32_t)(mode == TORQUE_CONTROL ? commandMA : commandErpm * speedDirection[i]);
        uint8_t bytes[4] = {(uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8), (uint8_t)v};
        if ((!disable && irqErrors != handledErrors) || HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, bytes) != HAL_OK) {
            ok = false;
            if (!disable) break; /* Caller cancels pending motion and stops both. */
            continue; /* Still attempt to disable the other drive. */
        }
        motors[i].txSlot = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&hfdcan1);
        pending |= motors[i].txSlot;
        if (disable && !(disableIssued & bit)) {
            motors[i].firstDisable = now;
            disableIssued |= bit;
        }
    }
    return ok;
}

static void releaseDrive(uint32_t now, bool normal)
{
    if (driving()) runElapsed = now - testStart;
    if (!normal || fault) lowPassCandidate = false;
    cancelTx(); /* A retried speed frame must never sit behind a disable. */
    commandErpm = 0;
    commandMA = 0;
    fixtureLimitMNm = 0;
    disableIssued = disableDelivered = disableAcked = 0;
    pendingDisable = false;
    stopUnconfirmed = true;
    stopStart = now;
    lastTx = now - PERIOD_MS;
    regen = false;
    state = RELEASING;
}

static void clearTorqueSetup(void)
{
    benchLimitMNm = 0;
    fixtureLimitMNm = 0;
    regen = false;
}

static void latch(const char *why, uint32_t now)
{
    failCanCheck(why);
    if (!fault) {
        fault = why;
        notice(why);
    }
    commissioned = false;
    clearTorqueSetup();
    lowPassCandidate = false;
    if (driving()) releaseDrive(now, false);
    else if (state != RELEASING) state = FAULT;
}

static int signed16(const uint8_t *p)
{
    int v = (int)p[0] * 256 + p[1];
    return v < 32768 ? v : v - 65536;
}

static bool motorFresh(const Motor *m, uint32_t now) { return m->seen && now - m->lastRx < FEEDBACK_MAX_MS; }

static unsigned missingFeedback(unsigned targets, uint32_t now)
{
    for (unsigned i = 0; i < MOTOR_COUNT; i++) {
        if ((targets & (1U << i)) && !motorFresh(&motors[i], now)) return i + 1;
    }
    return 0;
}

static bool fresh(uint32_t now) { return missingFeedback(BOTH_MOTORS, now) == 0; }

static bool bothTracking(void) { return motors[0].qualified && motors[1].qualified; }

static bool motorSettled(const Motor *m, uint32_t now)
{
    return motorFresh(m, now) && m->rest && m->lastRx - m->restSince >= REST_MS;
}

static bool settled(uint32_t now) { return motorSettled(&motors[0], now) && motorSettled(&motors[1], now); }

static bool exceedsFixtureLimit(int limitMNm)
{
    int total = abs(motors[0].iq) + abs(motors[1].iq);
    return (int64_t)total * KT_TIMES_10000 > (int64_t)limitMNm * 1000;
}

static void acceptSample(const Sample *s, uint32_t now)
{
    Motor *m = &motors[s->motor];
    m->rxCount++;
    if (s->data[7] == 0x77) {
        bool linkCheck = canResetCheck == CHECK_DISABLE_ACK;
        if (linkCheck || state == RELEASING) {
            updateTxCompletion();
            unsigned bit = 1U << s->motor;
            if (!(disableDelivered & bit) || s->tick - m->firstDisable >= RELEASE_MS ||
                now - (linkCheck ? checkStarted : stopStart) >= RELEASE_MS ||
                now - s->tick >= FEEDBACK_MAX_MS) return;
            disableAcked |= bit;
            if (disableAcked != commandTargets()) return;
            stopUnconfirmed = false;
            for (unsigned i = 0; i < MOTOR_COUNT; i++) motors[i].seen = motors[i].rest = false;
            if (linkCheck) {
                checkStarted = now;
                canResetCheck = CHECK_STANDSTILL;
                return;
            }
            cancelTx();
            if (lowPassCandidate && !fault) {
                commissioned = true;
                notice("Both drives passed 10 rpm commissioning and acknowledged disable.");
            } else if (mode == ID1_SPEED_TEST) notice("ID 1 acknowledged disable.");
            else if (mode == ID2_SPEED_TEST) notice("ID 2 acknowledged disable.");
            else notice("Both drives acknowledged disable.");
            state = fault ? FAULT : IDLE;
            mode = NO_CONTROL;
            lineLen = 0;
            Console_FlushInput();
        } else if (driving() && (commandTargets() & (1U << s->motor))) latch("Drive disabled unexpectedly", now);
        return;
    }
    int pos = signed16(s->data);
    int speed = signed16(s->data + 2);
    int current = signed16(s->data + 4);
    int temp = s->data[6] < 128 ? s->data[6] : (int)s->data[6] - 256;
    if (abs(pos) > 32000 || abs(speed) > 32000 || abs(current) > 6000 || temp < -20) {
        m->seen = m->rest = false;
        latch("Invalid V3 feedback values", now);
        return;
    }
    bool gap = !m->seen || s->tick - m->lastRx >= FEEDBACK_MAX_MS;
    bool commanded = (commandTargets() & (1U << s->motor)) != 0;
    if (commanded && (gap || now - s->tick >= FEEDBACK_MAX_MS) && driving())
        latch("CAN feedback gap", now);
    m->lastRx = s->tick;
    m->seen = true;
    int measuredErpm = speed * 10;
    m->erpm = measuredErpm;
    m->iq = current;
    m->temp = temp;
    m->error = s->data[7];
    bool quiet = abs(measuredErpm) <= ERPM_PER_RPM && abs(current) <= REST_IQ_CENTIAMPS && !m->error;
    if (!m->rest || gap || !quiet) m->restSince = s->tick;
    m->rest = quiet;
    if (m->error) latch("Motor reports fault", now);
    else if (abs(current) >= IQ_TRIP_CENTIAMPS) latch("Iq current trip", now);
    else if (temp >= BOARD_TRIP_C) latch("Drive temperature trip", now);
    if (!driving()) return;
    if (!commanded) {
        if (!quiet) latch("Uncommanded motor left standstill", now);
        return;
    }
    if (mode == TORQUE_CONTROL) {
        if (abs(measuredErpm) >= TORQUE_TRIP_ERPM || measuredErpm < -ERPM_PER_RPM)
            latch("Torque-mode overspeed or reverse motion", now);
        else if (exceedsFixtureLimit(activeFixtureMNm))
            latch("Estimated torque above fixture limit", now);
        else if (s->tick - testStart < LIMIT_MS &&
                 measuredErpm > ERPM_PER_RPM + (int64_t)accelMilli * ERPM_PER_RPM * (s->tick - testStart) / 1000000)
            latch("Torque-mode speed ramp exceeded", now);
        return;
    }
    /* Keep status in native drive units; evaluate speed and opposing torque along the requested direction. */
    measuredErpm *= speedDirection[s->motor];
    current *= speedDirection[s->motor];
    int goal = checkingLowSpeed ? COMMISSION_ERPM : targetErpm;
    bool lowSpeed = goal <= COMMISSION_ERPM;
    if (measuredErpm < -ERPM_PER_RPM || measuredErpm > goal + (lowSpeed ? 2 : 5) * ERPM_PER_RPM) {
        latch("Overspeed or reverse motion", now);
        return;
    }
    if (!regen && (current < -REST_IQ_CENTIAMPS || measuredErpm > commandErpm + ERPM_PER_RPM)) {
        latch("Overrunning load or negative Iq during coast-stop speed test", now);
        return;
    }
    if (state == HOLD) {
        int tolerance = (lowSpeed ? 1 : 3) * ERPM_PER_RPM;
        if (tolerance > goal / 2) tolerance = goal / 2;
        bool inBand = abs(measuredErpm - goal) <= tolerance;
        if (!inBand || !m->tracking || gap) m->trackingSince = s->tick;
        m->tracking = inBand;
        m->qualified = inBand && s->tick - m->trackingSince >= TRACK_MS;
        if (m->qualified) m->lastTracked = s->tick;
    }
}

static void serviceCan(uint32_t now)
{
    if (!canReady) return;
    uint32_t errors = irqErrors;
    if (now - lastBusCheck >= 5 || errors != handledErrors) {
        FDCAN_ProtocolStatusTypeDef p;
        HAL_FDCAN_GetProtocolStatus(&hfdcan1, &p);
        HAL_FDCAN_GetErrorCounters(&hfdcan1, &counters);
        lastBusCheck = now;
        busOff = p.BusOff != 0;
        busDegraded = p.Warning || p.ErrorPassive;
        uint32_t count = errors - handledErrors;
        canErrors += count;
        bool event = count != 0;
        /* Allow one isolated ACK error only if every outstanding frame in
         * this speed update completes in its original 20 ms TX window. */
        if (count == 1 && driving() && (mode == SPEED_CONTROL || mode == CHART_SPEED) && speedAck == ACK_UNUSED &&
            pending && now - pendingSince < PERIOD_MS && fresh(now) && !busOff && !busDegraded &&
            !strcmp(irqIncident.source, "nominal-protocol") &&
            irqIncident.detail == HAL_FDCAN_ERROR_PROTOCOL_ARBT && irqIncident.lec == FDCAN_PROTOCOL_ERROR_ACK &&
            irqIncident.tec <= 8 && !irqIncident.rec && counters.TxErrorCnt <= 8 && !counters.RxErrorCnt) {
            speedAck = ACK_PENDING;
            retryIncident = irqIncident;
            event = false;
        }
        if (!firstCanIncident.source) {
            if (event) firstCanIncident = irqIncident;
            else if (busOff || busDegraded) {
                const char *source = busOff ? "bus-off" : (p.ErrorPassive ? "error-passive" : "error-warning");
                firstCanIncident = (CanIncident){source, 0, p.LastErrorCode, counters.TxErrorCnt, counters.RxErrorCnt};
            }
        }
        handledErrors = errors;
        if (busOff || busDegraded || event) canCheckRequired = true;
        if (busOff) latch("CAN bus-off", now);
        else if (event || busDegraded) latch("CAN communication error", now);
    }
    bool sent = updateTxCompletion();
    if (!sent && driving() && speedAck != ACK_PENDING) {
        canCheckRequired = true;
        latch("CAN motion frame cancelled", now);
    }
    if (driving() && speedAck == ACK_PENDING) {
        if (now - pendingSince >= PERIOD_MS || !sent) {
            firstCanIncident = retryIncident;
            canCheckRequired = true;
            latch("CAN speed frame unacknowledged by deadline", now);
        } else if (!pending) {
            speedAck = ACK_RECOVERED;
            recoveredAcks++;
        }
    }
    /* Drain only the entries present at the snapshot, keeping control deadlines bounded. */
    unsigned end = rxHead;
    while (rxTail != end) {
        __DMB();
        Sample s = samples[rxTail];
        __DMB();
        rxTail = (rxTail + 1U) % RX_SLOTS;
        /* ISR can timestamp a frame after the caller sampled 'now'. */
        bool hadFault = fault != NULL;
        acceptSample(&s, HAL_GetTick());
        if (!hadFault && fault) faultMotor = s.motor + 1;
    }
}

static void clearFault(void)
{
    fault = NULL;
    faultMotor = 0;
    firstCanIncident = (CanIncident){0};
    state = IDLE;
    mode = NO_CONTROL;
    lineLen = 0;
    Console_FlushInput();
    notice("Software fault cleared; new commissioning required.");
}

static void serviceCanCheck(uint32_t now)
{
    if (canResetCheck == CHECK_OFF) return;
    if (!canReady || busOff || busDegraded || counters.TxErrorCnt || counters.RxErrorCnt ||
        irqErrors != handledErrors || (hfdcan1.Instance->CCCR & FDCAN_CCCR_INIT)) {
        failCanCheck("Reset failed: CAN error during link check; fault held.");
        return;
    }
    if (canResetCheck == CHECK_DISABLE_ACK) {
        if (now - checkStarted >= RELEASE_MS)
            failCanCheck("Reset failed: missing drive disable reply. See status for each ID.");
        return;
    }
    /* Allow initial feedback to arrive and establish 250 ms continuous rest. */
    if (now - checkStarted >= REST_MS + 2U * FEEDBACK_MAX_MS) {
        failCanCheck("Reset failed: no sustained healthy standstill feedback; fault held.");
        return;
    }
    if (!settled(now) || motors[0].temp >= BOARD_TRIP_C || motors[1].temp >= BOARD_TRIP_C) return;
    if (canResetCheck == CHECK_FEEDBACK) {
        disableIssued = disableDelivered = disableAcked = 0;
        stopUnconfirmed = true;
        if (!transmit(true, now)) {
            failCanCheck("Reset failed: cannot send CAN disable check; fault held.");
            return;
        }
        checkStarted = now;
        canResetCheck = CHECK_DISABLE_ACK;
    } else {
        canResetCheck = CHECK_OFF;
        canCheckRequired = false;
        clearFault();
    }
}

static void control(uint32_t now)
{
    uint32_t elapsed = now - testStart;
    if (driving()) {
        unsigned missing = missingFeedback(commandTargets(), now);
        if (missing) {
            faultMotor = missing;
            latch("100 ms feedback timeout", now);
        }
        else if ((mode == TORQUE_CONTROL || state == RAMP_UP) && elapsed >= LIMIT_MS) latch("Overall test timeout", now);
        else if (now - lastTx > 2U * PERIOD_MS) latch("Control deadline missed", now);
        else if (pending && now - pendingSince >= PERIOD_MS) latch("Motion TX deadline missed", now);
        else if (timedSpeedTest(mode) && elapsed >= SPEED_TEST_MS) releaseDrive(now, true);
    }
    if (state == HOLD) {
        uint32_t atTarget = now - holdStart;
        if (mode == TORQUE_CONTROL) {
            if (atTarget >= holdMs) releaseDrive(now, true);
        } else if (checkingLowSpeed) {
            if (atTarget >= HOLD_MS && bothTracking()) {
                checkingLowSpeed = false;
                for (unsigned i = 0; i < MOTOR_COUNT; i++) motors[i].tracking = motors[i].qualified = false;
                state = RAMP_UP;
            } else if (atTarget >= HOLD_MS) {
                faultMotor = motors[0].qualified ? 2 : 1;
                latch("10 rpm feedback check failed", now);
            }
        } else {
            for (unsigned i = 0; i < MOTOR_COUNT; i++) {
                if (!(commandTargets() & (1U << i))) continue;
                if (now - motors[i].lastTracked >= HOLD_MS) {
                    faultMotor = i + 1;
                    latch("Target speed tracking lost", now);
                    break;
                }
            }
        }
    }
    if (state == RELEASING) {
        if (now - stopStart >= RELEASE_MS) {
            cancelTx();
            state = FAULT;
            latch("Disable unconfirmed; use independent stop", now);
            notice("STOP UNCONFIRMED. Use independent stop.");
        } else if (!pending && canReady && !busOff && now - lastTx >= PERIOD_MS) {
            (void)transmit(true, now);
        }
        return;
    }
    if (!driving() || now - lastTx < PERIOD_MS) return;
    if (mode == TORQUE_CONTROL) {
        if (state == RAMP_UP) {
            commandMA += CURRENT_SLEW_MA_PER_S * PERIOD_MS / 1000;
            if (commandMA >= targetMA) {
                commandMA = targetMA;
                holdStart = now;
                state = HOLD;
            }
        }
    } else if (state == RAMP_UP) {
        int goal = checkingLowSpeed ? COMMISSION_ERPM : targetErpm;
        rampMilliErpm += accelMilli * ERPM_PER_RPM * PERIOD_MS / 1000;
        commandErpm = rampMilliErpm / 1000;
        if (commandErpm >= goal) {
            commandErpm = goal;
            rampMilliErpm = goal * 1000;
            holdStart = now;
            for (unsigned i = 0; i < MOTOR_COUNT; i++) motors[i].lastTracked = now;
            state = HOLD;
        }
    }
    if (driving() && !transmit(false, now)) latch("Cannot queue motion frame", now);
}

static void formatMilli(char out[20], int value)
{
    int magnitude = abs(value);
    snprintf(out, 20, "%s%d.%03d", value < 0 ? "-" : "", magnitude / 1000, magnitude % 1000);
}

/* Arguments are milli-RPM and milli-Nm. Chart torque is a lookup key only. */
static void startTest(ControlMode request, int rpmMilli, int torqueMNm, uint32_t now)
{
    if (canResetCheck != CHECK_OFF) { notice("Checking CAN. Wait for the result before starting."); return; }
    if (state == RELEASING) { notice("Stopping. Waiting for drive disable acknowledgement."); return; }
    if (fault) { Console_Write("Stopped: "); Console_Write(fault); notice(". Send reset at standstill."); return; }
    if (state != IDLE) { notice("Run active. Send stop to end it."); return; }
    bool torque = request == TORQUE_CONTROL;
    int fixtureLimit = benchLimitMNm ? benchLimitMNm : fixtureLimitMNm;
    bool commissioning = request == SPEED_CONTROL && rpmMilli == COMMISSION_RPM_MILLI;
    int currentMA = 0;
    if (torque) {
        if (torqueMNm < 30) {
            notice("Torque request must be at least +0.030 Nm. Send stop to release.");
            return;
        }
        /* Floor the SERVO mA command. Use wide arithmetic even for requests
         * that will only be displayed and rejected. */
        currentMA = (int)((int64_t)torqueMNm * 10000 / KT_TIMES_10000);
        if (torqueMNm > MAX_TORQUE_MNM) {
            char amps[20], message[128];
            formatMilli(amps, currentMA);
            snprintf(message, sizeof message,
                     "Torque refused: about %s A Iq required per motor. Per-motor limit 11.333 Nm (4 A command ceiling, 5 A trip).", amps);
            notice(message);
            return;
        }
        if (!fixtureLimit) {
            notice("Set the rated fixture limit once with bench confirmed N after checking both loads and regen (N = combined Nm).");
            return;
        }
        if (MOTOR_COUNT * torqueMNm > fixtureLimit) {
            char needed[20], limit[20], message[110];
            formatMilli(needed, MOTOR_COUNT * torqueMNm);
            formatMilli(limit, fixtureLimit);
            snprintf(message, sizeof message, "Requested %s Nm combined exceeds the %s Nm fixture limit.", needed, limit);
            notice(message);
            return;
        }
    } else if (rpmMilli < 1000 || rpmMilli > MAX_RPM_MILLI) {
        notice("Speed refused: allowed output speed 1..65 rpm.");
        return;
    }
    unsigned missing = missingFeedback(targetsForMode(request), now);
    if (missing) {
        notice(missing == 1 ? "Waiting for ID 1 feedback." : "Waiting for ID 2 feedback.");
        return;
    }
    for (unsigned i = 0; i < MOTOR_COUNT; i++) {
        if (motorFresh(&motors[i], now) && !motorSettled(&motors[i], now)) {
            notice("Waiting for 250 ms at standstill with low current.");
            return;
        }
    }
    if (pending || !canReady || busOff || busDegraded ||
        irqErrors != handledErrors || counters.TxErrorCnt || counters.RxErrorCnt) {
        notice("CAN link needs checking. Send status, then reset at standstill."); return;
    }
    if (torque && exceedsFixtureLimit(fixtureLimit)) {
        notice("Torque refused: measured Iq already exceeds the fixture torque allowance."); return;
    }
    if (torque && !commissioned) { notice("Torque requires a passed 10 rpm commissioning run (2)."); return; }
    if (torque && !benchLimitMNm && !regen) {
        notice("Verify supply can absorb regen or external protection is installed, then type: regen confirmed");
        return;
    }
    checkingLowSpeed = !torque && !commissioned && rpmMilli > COMMISSION_RPM_MILLI;
    targetErpm = torque ? 0 : (rpmMilli * ERPM_PER_RPM + 500) / 1000;
    if (commissioning) commissioned = false;
    mode = request;
    monitorHeartbeat = !torque && heartbeatSeen && now - lastHeartbeat < HEARTBEAT_MS;
    speedAck = ACK_UNUSED;
    disableIssued = disableDelivered = disableAcked = 0;
    targetRpmMilli = rpmMilli;
    requestedMNm = torqueMNm;
    activeFixtureMNm = torque ? fixtureLimit : 0;
    fixtureLimitMNm = 0;
    targetMA = currentMA;
    commandMA = 0;
    rampMilliErpm = 0;
    commandErpm = 0;
    testStart = now;
    lastTx = now - PERIOD_MS;
    lowPassCandidate = false;
    for (unsigned i = 0; i < MOTOR_COUNT; i++) motors[i].tracking = motors[i].qualified = false;
    state = RAMP_UP;
    if (torque) {
        char nm[20], amps[20], message[128];
        formatMilli(nm, torqueMNm);
        formatMilli(amps, currentMA);
        snprintf(message, sizeof message, "Requested %s Nm per motor. Ramping each to %s A Iq. Hold %lu ms, then disable both.",
                 nm, amps, (unsigned long)holdMs);
        notice(message);
    } else if (timedSpeedTest(request)) {
        const char *which = request == BOTH_SPEED_TEST ? "both IDs" : (request == ID1_SPEED_TEST ? "ID 1" : "ID 2");
        char rpm[20], message[100];
        formatMilli(rpm, rpmMilli);
        snprintf(message, sizeof message, "Testing %s at %s rpm for up to %u s including ramp. Send stop to coast early.",
                 which, rpm, (unsigned)SPEED_TEST_MS / 1000U);
        notice(message);
    } else notice("Speed run started on IDs 1 and 2. Send stop to coast both.");
}

static void resetFault(uint32_t now)
{
    if (canResetCheck != CHECK_OFF) { notice("CAN reset check already in progress."); return; }
    if (state == IDLE && (counters.TxErrorCnt || counters.RxErrorCnt))
        latch("CAN link requires verification", now);
    if (state != FAULT) { notice("Reset requires a latched fault"); return; }
    bool restartNeeded = !canReady || busOff || busDegraded || (hfdcan1.Instance->CCCR & FDCAN_CCCR_INIT) || pending;
    if (!restartNeeded) {
        if (!fresh(now)) { notice("Reset requires fresh feedback from both drives."); return; }
        if (motors[0].error || motors[1].error) { notice("Reset refused: drive still reports a fault; see err in status."); return; }
        if (motors[0].temp >= BOARD_TRIP_C || motors[1].temp >= BOARD_TRIP_C) { notice("Reset refused: drive board temperature at trip limit."); return; }
        if (!settled(now)) { notice("Reset refused: need 250 ms at standstill with low Iq."); return; }
        if (irqErrors != handledErrors) { notice("Reset refused: new CAN error pending."); return; }
    }
    if (restartNeeded || canCheckRequired || counters.TxErrorCnt || counters.RxErrorCnt) {
        /* Rebuild the peripheral with an empty TX FIFO. Never replay pre-fault speed frames. */
        canCheckRequired = true;
        HAL_FDCAN_DeInit(&hfdcan1);
        __HAL_RCC_FDCAN_FORCE_RESET();
        __HAL_RCC_FDCAN_RELEASE_RESET();
        pending = 0;
        rxTail = rxHead;
        for (unsigned i = 0; i < MOTOR_COUNT; i++) {
            motors[i].seen = motors[i].rest = false;
            motors[i].txSlot = 0;
        }
        disableIssued = disableDelivered = disableAcked = 0;
        busOff = busDegraded = false;
        lastBusCheck = now - 5U; /* Read new hardware counters before validating the reset. */
        canReady = HAL_FDCAN_Init(&hfdcan1) == HAL_OK && startCan();
        if (!canReady) { notice("CAN restart failed; fault held."); return; }
        canResetCheck = CHECK_FEEDBACK;
        checkStarted = HAL_GetTick();
        notice("Checking CAN feedback and drive disable acknowledgement; motion locked.");
        return;
    }
    if (stopUnconfirmed) {
        releaseDrive(now, false);
        notice("Retrying disable at standstill; latch held."); return;
    }
    clearFault();
}

static void status(uint32_t now)
{
    char buffer[512], rpm[20], torque[20], erpm[20], bench[20];
    ControlMode active = (driving() || state == RELEASING) ? mode : NO_CONTROL;
    unsigned targets = targetsForMode(active);
    bool timedSpeed = timedSpeedTest(active);
    formatMilli(rpm, targetRpmMilli);
    formatMilli(torque, requestedMNm);
    formatMilli(bench, benchLimitMNm);
    snprintf(erpm, sizeof erpm, "%d", commandErpm);
    snprintf(buffer, sizeof buffer,
             "ids=1,2 %s mode=%s req_rpm=%s req_Nm_each=%s chart_load_Nm=%s cmd_erpm=%s cmd_mA=%d "
             "fresh=%u tx=%lu can_err=%lu TEC=%lu REC=%lu BO=%u "
             "speed_run_limit_ms=%u speed_hold_ms=%s torque_hold_ms=%lu elapsed_ms=%lu low_ok=%u regen=%u bench_Nm=%s "
             "run=%s ack_recovered=%lu disable_unconfirmed=%u can_check=%s fault_id=%u fault=%s\r\n",
             stateName[state], modeName[active],
             (active == SPEED_CONTROL || active == CHART_SPEED || timedSpeed) ? rpm : "NA",
             active == TORQUE_CONTROL ? torque : "NA", active == CHART_SPEED ? torque : "NA",
             active == TORQUE_CONTROL ? "NA" : erpm, commandMA,
             (unsigned)(missingFeedback(targets, now) == 0), (unsigned long)txCount,
             (unsigned long)canErrors, (unsigned long)counters.TxErrorCnt, (unsigned long)counters.RxErrorCnt,
             (unsigned)busOff, timedSpeed ? (unsigned)SPEED_TEST_MS : 0U,
             timedSpeed ? "timed" : "until-stop", (unsigned long)holdMs,
             (unsigned long)(driving() ? now-testStart : runElapsed),
             (unsigned)commissioned, (unsigned)(regen || (benchLimitMNm && (active == NO_CONTROL || active == TORQUE_CONTROL))),
             benchLimitMNm ? bench : "off", active == NO_CONTROL ? "idle" :
             (active == TORQUE_CONTROL || timedSpeed ? "timed" : "until-stop"), (unsigned long)recoveredAcks, (unsigned)stopUnconfirmed,
             checkName[canResetCheck], faultMotor, fault ? fault : "none");
    Console_Write(buffer);
    for (unsigned i = 0; i < MOTOR_COUNT; i++) {
        const Motor *m = &motors[i];
        char measured[110], est[20];
        if (m->seen) {
            int rpm100 = m->erpm * 100 / ERPM_PER_RPM;
            formatMilli(est, m->iq * KT_TIMES_10000 / 1000);
            snprintf(measured, sizeof measured, "rpm=%s%d.%02d Iq=%s%d.%02dA est_Nm=%s board=%dC err=0x%02X",
                     rpm100 < 0 ? "-" : "", abs(rpm100)/100, abs(rpm100)%100,
                     m->iq < 0 ? "-" : "", abs(m->iq)/100, abs(m->iq)%100, est, m->temp, (unsigned)m->error);
        } else strcpy(measured, "rpm=NA Iq=NA est_Nm=NA board=NA err=NA");
        snprintf(buffer, sizeof buffer, "id=%u %s fresh=%u last_ms=%lu rx=%lu disable_ack=%u\r\n",
                 i+1, measured, (unsigned)motorFresh(m,now), (unsigned long)m->lastRx,
                 (unsigned long)m->rxCount, (disableAcked >> i) & 1U);
        Console_Write(buffer);
    }
    if (firstCanIncident.source) {
        static const char *const lecName[] = {"none","stuff","form","ACK","bit1","bit0","CRC","no-change"};
        snprintf(buffer, sizeof buffer, "CAN detail source=%s LEC=%s TEC=%lu REC=%lu detail=0x%08lX\r\n",
                 firstCanIncident.source, lecName[firstCanIncident.lec & 7U],
                 (unsigned long)firstCanIncident.tec, (unsigned long)firstCanIncident.rec,
                 (unsigned long)firstCanIncident.detail);
        Console_Write(buffer);
    }
}

/* Restricted decimal grammar keeps the MCU and host parser identical. */
static bool decimalMilli(const char *s, int *result)
{
    bool negative = *s == '-';
    if (negative || *s == '+') s++;
    bool digits = false;
    int whole = 0, part = 0;
    while (*s >= '0' && *s <= '9') {
        digits = true;
        whole = whole * 10 + (*s++ - '0');
        if (whole > 1000) return false;
    }
    if (*s == '.') {
        s++;
        for (int scale = 100; scale && *s >= '0' && *s <= '9'; scale /= 10) {
            digits = true;
            part += (*s++ - '0') * scale;
        }
    }
    if (!digits || *s) return false;
    *result = (whole * 1000 + part) * (negative ? -1 : 1);
    return true;
}

static bool chartSpeed(int loadMNm, int *rpmMilli)
{
    static const struct { int nm, rpm; } points[] = {
        {0,104},{10,97},{20,92},{30,87},{40,81},{50,75},{60,68},{70,62},{80,56},{85,53}
    };
    if (loadMNm < 0) return false;
    for (size_t i = 1; i < sizeof points / sizeof points[0]; i++) {
        if (loadMNm <= points[i].nm * 1000) {
            int offset = loadMNm - points[i-1].nm * 1000;
            int drop = points[i-1].rpm - points[i].rpm;
            /* Round the descending curve upward to 0.001 rpm at the safety boundary. */
            *rpmMilli = points[i-1].rpm * 1000 - offset * drop / (points[i].nm - points[i-1].nm);
            return true;
        }
    }
    return false;
}

static void numericCommand(char *name, const char *arg, uint32_t now)
{
    int value;
    if (!decimalMilli(arg, &value)) {
        notice("Invalid number: use one decimal value with up to 3 fractional digits."); return;
    }
    if (!strcmp(name,"rpm")) startTest(SPEED_CONTROL, value, 0, now);
    else if (!strcmp(name,"both")) startTest(BOTH_SPEED_TEST, value, 0, now);
    else if (!strcmp(name,"torque")) startTest(TORQUE_CONTROL, 0, value, now);
    else if (!strcmp(name,"chart")) {
        int rpm;
        if (!chartSpeed(value, &rpm)) {
            notice("Chart-speed refused: chart spans 0..85 Nm; no extrapolation."); return;
        }
        char speed[20], message[100];
        formatMilli(speed, rpm);
        snprintf(message, sizeof message, "48 V chart -> %s output rpm. Speed control only; shaft torque is load-dependent.", speed);
        notice(message);
        startTest(CHART_SPEED, rpm, value, now);
    } else if (state != IDLE || fault) notice("Settings require idle with no latched fault.");
    else if (!strcmp(name,"duration")) {
        if (value >= MIN_HOLD_MS && value <= HOLD_MS) {
            holdMs = (uint32_t)value;
            notice("Torque hold updated. Speed runs until stop.");
        } else notice("Speed runs until stop. Torque duration accepts 0.300..0.800 s.");
    } else if (!strcmp(name,"accel")) {
        if (value < 10000 || value > 60000) notice("Acceleration must be 10..60 output rpm/s.");
        else { accelMilli = value; notice("Acceleration updated."); }
    } else if (!strcmp(name,"decel")) {
        notice("Speed runs until stop. Stopping releases the drive to coast.");
    } else if (!strcmp(name,"fixture confirmed") || !strcmp(name,"bench confirmed")) {
        if (value < 30) notice("Confirmation refused: specify a positive validated fixture test limit of at least 0.030 Nm.");
        else if (!strcmp(name,"bench confirmed")) {
            benchLimitMNm = value;
            notice(commissioned ? "Torque bench saved for this session." :
                   "Torque bench saved. Complete 10 rpm commissioning (2, then stop) before torque.");
        } else {
            fixtureLimitMNm = value;
            notice("Rated load fixture and test limit confirmed for one run.");
        }
    } else notice("Unknown command; type help.");
}

static void stopDrive(uint32_t now)
{
    failCanCheck("Reset check cancelled by stop; fault held.");
    regen = false;
    fixtureLimitMNm = 0;
    if (driving() || (state == FAULT && stopUnconfirmed)) {
        bool passed = state == HOLD && mode == SPEED_CONTROL && targetErpm == COMMISSION_ERPM &&
                      bothTracking() && fresh(now) && now - holdStart >= HOLD_MS;
        lowPassCandidate = passed;
        releaseDrive(now, passed);
    }
    notice(state == RELEASING ? "Stopping; waiting for disable ACK" : "No active STM32 motion command");
}

void SpeedTest_RequestStop(void)
{
    stopRequested = true;
}

static void command(uint32_t now)
{
    char *end = line + strlen(line);
    while (end > line && end[-1] == ' ') *--end = 0;
    char *name = line;
    while (*name == ' ') name++;
    if (name != line) memmove(line, name, strlen(name) + 1);
    if (!*line) return;
    if (!strcmp(line,"terminal?")) notice("AKH70 terminal v1 ready");
    else if (!strcmp(line,"heartbeat")) {
        heartbeatSeen = true;
        lastHeartbeat = now;
    } else if (!strcmp(line,"0") || !strcmp(line,"stop")) {
        stopDrive(now);
    } else if (!strcmp(line,"bench off")) {
        clearTorqueSetup();
        if (state != IDLE) stopDrive(now);
        notice("Torque bench session closed.");
    } else if (!strcmp(line,"1")) startTest(SPEED_CONTROL, MAX_RPM_MILLI, 0, now);
    else if (!strcmp(line,"2")) startTest(SPEED_CONTROL, COMMISSION_RPM_MILLI, 0, now);
    else if (!strncmp(line,"test",4)) {
        const char *id = line + 4;
        while (*id == ' ') id++;
        if (!strcmp(id,"1")) startTest(ID1_SPEED_TEST, SPEED_TEST_RPM_MILLI, 0, now);
        else if (!strcmp(id,"2")) startTest(ID2_SPEED_TEST, SPEED_TEST_RPM_MILLI, 0, now);
        else notice("Use test 1, test 2 or both.");
    } else if (!strcmp(line,"both")) startTest(BOTH_SPEED_TEST, SPEED_TEST_RPM_MILLI, 0, now);
    else if (!strcmp(line,"reset")) resetFault(now);
    else if (!strcmp(line,"status")) status(now);
    else if (!strcmp(line,"stream on")) {
        streamEnabled = true;
        lastStatus = now;
        notice("Telemetry stream on.");
    } else if (!strcmp(line,"stream off")) {
        streamEnabled = false;
        notice("Telemetry stream off.");
    } else if (!strcmp(line,"help")) {
        notice("IDs 1 and 2 run together: 2 = 10 rpm each, rpm N = 1..65 output rpm each, 1 = 65 rpm each. stop or 0 disables both.");
        notice("test 1, test 2 or both = 5 rpm. both N = both motors at 1..65 rpm. Timed tests coast after 5 s including ramp.");
        notice("Speed control reverses ID 2 for its mounting. Per-ID RPM and Iq show drive-native signs.");
        notice("rpm N runs until stop. The Nucleo USER button stops any test. First higher-speed ramp checks 10 rpm.");
        notice("chart N (0..85 Nm lookup) = 48 V chart-based speed control, subject to the same rpm limit.");
        notice("torque N = +N Nm per motor (0.030..11.333 each). Requires commissioning, regen and secured rated loads.");
        notice("bench confirmed N = save verified loads, combined Nm limit and regen for this session. bench off = stop and clear before changing the bench.");
        notice("fixture confirmed N = both loads secured and validated for N Nm combined. One run.");
        notice("Torque trips at 10 output rpm; current ramps at 1 A/s to at most 4 A. Measured Iq trips at 5 A.");
        notice("duration 0.300..0.800 sets the torque hold in seconds (default 0.800).");
        notice("reset = clear fault when safe; help = commands. Use CR or LF, decimals up to 3 places.");
        notice("For CAN faults, reset checks feedback and separate disable replies from both IDs with motion locked.");
        notice("status = one reading. stream on/off = periodic readings (off at boot).");
        notice("regen confirmed = supply absorbs regen or external protection installed; valid for one run.");
        notice("accel N = 10..60 output rpm/s (default 20). Stop releases the drive to coast.");
        notice("Vbus and winding temperature unavailable on CAN; monitor separately on AKConfig.");
    } else if (!strcmp(line,"regen confirmed") && state == IDLE) {
        regen = true;
        notice("Operator confirmed regenerative protection for next test.");
    } else {
        bool fixture = !strncmp(line,"fixture confirmed",17) && (line[17] == ' ' || !line[17]);
        bool bench = !strncmp(line,"bench confirmed",15) && (line[15] == ' ' || !line[15]);
        char *argStart = line;
        if (fixture || bench) {
            if (state == IDLE) {
                /* A replacement, even an invalid one, retires the old limit. */
                benchLimitMNm = fixtureLimitMNm = 0;
                if (bench) regen = false;
            }
            argStart += bench ? 15 : 17;
        }
        char *arg = strchr(argStart, ' ');
        if (!arg) { notice("Unknown or incomplete command; type help."); return; }
        *arg++ = 0;
        while (*arg == ' ') arg++;
        numericCommand(line, arg, now);
    }
}

void SpeedTest_Init(void)
{
    clearTorqueSetup();
    Console_Init();
    canReady = startCan();
    if (!canReady) latch("CAN clock/filter/start failure", HAL_GetTick());
    notice("AKH70-16 IDs 1 and 2. Idle on boot. Type help. Vbus and winding temperature unavailable via CAN.");
}

void SpeedTest_Poll(void)
{
    uint32_t now = HAL_GetTick();
    if (!Console_Service()) {
        discardLine = true;
        lineLen = 0;
        latch("UART transport error", now);
    }
    serviceCan(now);
    serviceCanCheck(HAL_GetTick());
    now = HAL_GetTick();
    if (heartbeatSeen && now - lastHeartbeat >= HEARTBEAT_MS) {
        heartbeatSeen = false;
        if (monitorHeartbeat && driving()) {
            releaseDrive(now, false);
            lineLen = 0;
            discardLine = false;
            Console_FlushInput();
            notice("Terminal heartbeat lost. Stopping.");
        }
    }
    uint8_t byte;
    for (unsigned i=0; i<32 && Console_Read(&byte); i++) {
        if (byte == '\r' || byte == '\n') {
            line[lineLen] = 0;
            if (discardLine) {
                /* Only invalidate the setup if the intact prefix could be a
                 * setup command. A mistyped rpm command does not change it. */
                const char *prefix = line + strspn(line, " ");
                size_t n = strcspn(prefix, " ");
                bool setup = !strncmp("bench", prefix, n) || !strncmp("fixture", prefix, n) || !strncmp("regen", prefix, n);
                if (state == IDLE && setup && (benchLimitMNm || fixtureLimitMNm)) {
                    clearTorqueSetup();
                    notice("Invalid command discarded. Bench confirmation cleared.");
                } else notice("Invalid or overlong command discarded.");
            }
            else if (lineLen) {
                command(HAL_GetTick());
            }
            discardLine = false;
            lineLen = 0;
        } else if (byte < 32 || byte > 126 || lineLen >= sizeof(line)-1U) {
            discardLine = true;
        } else if (!discardLine) line[lineLen++] = (char)byte;
    }
    now = HAL_GetTick();
    if (stopRequested) {
        stopRequested = false;
        lineLen = 0;
        discardLine = false;
        Console_FlushInput();
        stopDrive(now);
    }
    control(now);
    if (streamEnabled && now - lastStatus >= 200) {
        lastStatus = now;
        status(now);
    }
}
