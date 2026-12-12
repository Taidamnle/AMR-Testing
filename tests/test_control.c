/* Each CTest process boots a fresh copy of the real controller. Its UART and
 * FDCAN endpoints terminate here; it cannot discover or access a serial port. */
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include "../Core/Src/speed_test.c"

MockRegisters mockCcu;
static MockRegisters registers = {.NBTP = (2U << 25) | (2U << 16) | (11U << 8) | 2U};
FDCAN_HandleTypeDef hfdcan1 = {&registers, 0};
static FDCAN_ProtocolStatusTypeDef mockProtocol;
static FDCAN_ErrorCountersTypeDef mockCounters;
static unsigned peripheralResets;
static bool failInit;
static FDCAN_RxHeaderTypeDef header;
static uint8_t feedback[8];
static bool rxWaiting, stallTx, uartHealthy = true;
static uint32_t tick, lastId, latestSlot;
static unsigned failQueueId;
typedef struct {
    uint32_t speedFrames, currentFrames, disableFrames;
    int speed, current;
} MockDrive;
static MockDrive drive1, drive2;
static const char *input = "";
static char output[4096];

void Console_Init(void) {}
bool Console_Service(void) { return uartHealthy; }
void Console_FlushInput(void) { input = ""; }
bool Console_Read(uint8_t *byte)
{
    if (!*input) return false;
    *byte = (uint8_t)*input++;
    return true;
}
void Console_Write(const char *text)
{
    assert(strlen(output) + strlen(text) < sizeof output);
    strcat(output, text);
}

uint32_t HAL_GetTick(void) { return tick; }
uint32_t HAL_RCCEx_GetPeriphCLKFreq(int selection) { assert(selection == RCC_PERIPHCLK_FDCAN); return 48000000; }
int HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, FDCAN_FilterTypeDef *f)
{
    assert(h == &hfdcan1 && f->FilterType == FDCAN_FILTER_DUAL && f->FilterID1 == 0x2901 &&
           f->FilterID2 == 0x2902 && f->IdType == FDCAN_EXTENDED_ID);
    return HAL_OK;
}
int HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, int a, int b, int c, int d)
{
    assert(h == &hfdcan1 && a == FDCAN_REJECT && b == a && c == FDCAN_REJECT_REMOTE && d == c);
    return HAL_OK;
}
int HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, int flags, int reserved)
{
    assert(h == &hfdcan1 && (flags & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) && !reserved);
    return HAL_OK;
}
int HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { assert(h == &hfdcan1); return HAL_OK; }
int HAL_FDCAN_Init(FDCAN_HandleTypeDef *h) { return failInit ? 1 : HAL_FDCAN_Start(h); }
void HAL_FDCAN_DeInit(FDCAN_HandleTypeDef *h)
{
    h->Instance->CCCR = h->Instance->TXBRP = 0;
    mockProtocol.BusOff = 0;
}
void mockResetCanPeripheral(void)
{
    peripheralResets++;
    mockCounters = (FDCAN_ErrorCountersTypeDef){0};
    mockProtocol = (FDCAN_ProtocolStatusTypeDef){0};
    registers.TXBRP = registers.TXBTO = 0;
}
unsigned HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, int fifo)
{
    assert(h == &hfdcan1 && fifo == FDCAN_RX_FIFO0);
    return rxWaiting;
}
int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, int fifo, FDCAN_RxHeaderTypeDef *hdr, uint8_t *data)
{
    assert(HAL_FDCAN_GetRxFifoFillLevel(h, fifo));
    *hdr = header;
    memcpy(data, feedback, 8);
    rxWaiting = false;
    return HAL_OK;
}
void HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *h, FDCAN_ProtocolStatusTypeDef *p)
{
    assert(h == &hfdcan1);
    *p = mockProtocol;
}
void HAL_FDCAN_GetErrorCounters(FDCAN_HandleTypeDef *h, FDCAN_ErrorCountersTypeDef *p)
{
    assert(h == &hfdcan1);
    *p = mockCounters;
}
int HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *h, uint32_t mask)
{
    h->Instance->TXBRP &= ~mask;
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetLatestTxFifoQRequestBuffer(FDCAN_HandleTypeDef *h) { assert(h == &hfdcan1); return latestSlot; }
int HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, FDCAN_TxHeaderTypeDef *hdr, uint8_t *data)
{
    unsigned id = hdr->Identifier & 0xffU;
    assert(id == 1 || id == 2);
    if (failQueueId == hdr->Identifier) return 1;
    latestSlot = 1U << (id - 1);
    assert(h == &hfdcan1 && !(registers.TXBRP & latestSlot) && hdr->IdType == FDCAN_EXTENDED_ID);
    MockDrive *d = id == 1 ? &drive1 : &drive2;
    assert(hdr->TxFrameType == FDCAN_DATA_FRAME && hdr->FDFormat == FDCAN_CLASSIC_CAN);
    lastId = hdr->Identifier;
    if ((lastId >> 8) == 15) {
        assert(hdr->DataLength == 0);
        d->speed = d->current = 0;
        d->disableFrames++;
    } else {
        assert(hdr->DataLength == 4);
        uint32_t value = (uint32_t)data[0]<<24 | (uint32_t)data[1]<<16 | (uint32_t)data[2]<<8 | data[3];
        if ((lastId >> 8) == 3) {
            int32_t erpm = (int32_t)value;
            assert(erpm >= -21840 && erpm <= 21840);
            d->speed = erpm;
            d->speedFrames++;
        } else {
            assert((lastId >> 8) == 1 && value <= 4000);
            d->current = (int)value;
            d->currentFrames++;
        }
    }
    registers.TXBTO &= ~latestSlot;
    if (stallTx) registers.TXBRP |= latestSlot;
    else registers.TXBTO |= latestSlot;
    return HAL_OK;
}

static void put16(uint8_t *bytes, int value)
{
    uint16_t bits = (uint16_t)value;
    bytes[0] = (uint8_t)(bits >> 8);
    bytes[1] = (uint8_t)bits;
}
static void sampleOne(unsigned id, int erpm, int centiamps, int temp, int error)
{
    header.Identifier = 0x2900 + id;
    put16(feedback + 2, erpm / 10);
    put16(feedback + 4, centiamps);
    feedback[6] = (uint8_t)temp;
    feedback[7] = (uint8_t)error;
    rxWaiting = true;
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
}
static void sample(int erpm, int centiamps, int temp, int error)
{
    sampleOne(1,erpm,centiamps,temp,error);
    sampleOne(2,erpm,centiamps,temp,error);
}
static void advance(unsigned ms, bool feed)
{
    while (ms--) {
        tick++;
        if (feed && tick % 20 == 0) {
            sampleOne(1,drive1.speed,drive1.current / 10,25,0);
            sampleOne(2,drive2.speed,drive2.current / 10,25,0);
        }
        SpeedTest_Poll();
    }
}
static void send(const char *text)
{
    output[0] = 0;
    input = text;
    do { SpeedTest_Poll(); } while (*input);
}
static void expect(const char *needle) { assert(strstr(output, needle) != NULL); }
static void releaseNormally(void)
{
    uint32_t started = tick;
    while ((state != RELEASING || disableIssued != BOTH_MOTORS) && tick - started < 8100) advance(1, true);
    assert(state == RELEASING && disableIssued == BOTH_MOTORS && lastId == 0xF02 && !fault);
    sample(0,0,25,0x77);
    SpeedTest_Poll();
    assert(state == IDLE && !stopUnconfirmed && mode == NO_CONTROL);
    advance(320, true);
}
static void commission(void)
{
    send("2\r\n");
    assert(mode == SPEED_CONTROL && state == RAMP_UP);
    advance(1500,true);
    assert(bothTracking() && state == HOLD);
    send("stop\n");
    releaseNormally();
    assert(commissioned && !regen && !fixtureLimitMNm);
}
static void prepareTorque(void)
{
    commission();
    send("fixture confirmed 10\n");
    send("regen confirmed\n");
    send("torque 2.834\n");
    assert(mode == TORQUE_CONTROL && state == RAMP_UP && drive2.current == 20 && activeFixtureMNm == 10000);
}
static void testParser(void)
{
    const char *invalid[] = {"rpm -1\n","rpm nan\n","rpm +inf\n","rpm 1e2\n","rpm 65.001\n",
        "rpm 10.0001\n","rpm 99999999999999999999999999999\n","rpm 10 two\n","rpm +.\n",
        "rpm 10x\n","rpm 0\n","rpm \n","rpm 10\001\n","rpm 10                                     \n",
        "test\n","test 3\n","test 1 2\n","test 2x\n","both 0\n","both 65.001\n","both nan\n","both 6 0\n"};
    for (size_t i=0; i<sizeof invalid/sizeof invalid[0]; i++) {
        send(invalid[i]); assert(output[0] && state == IDLE && !drive1.speedFrames && !drive2.speedFrames && !drive2.currentFrames);
    }
    send("  accel  +12.345  \r\n"); assert(accelMilli == 12345);
    send("accel 9.999\n"); assert(accelMilli == 12345);
    send("decel .01\n"); expect("coast");
    send("duration .55\n"); assert(holdMs == 550);
    send("duration .299\n"); send("duration .801\n"); assert(holdMs == 550);
    assert(!drive2.speedFrames);
    send("duration .800\n"); send("rpm 10"); assert(!drive2.speedFrames);
    send("\r\n"); assert(drive2.speedFrames == 1);
    send("duration .3\n"); assert(holdMs == 800);
}
static void testChart(void)
{
    const int rpm[] = {104,97,92,87,81,75,68,62,56,53};
    int result = -1;
    for (int i=0; i<10; i++) {
        int nm = i == 9 ? 85 : 10*i;
        assert(chartSpeed(nm*1000,&result) && result == rpm[i]*1000);
        if (i < 9) {
            int half = i == 8 ? 2500 : 5000;
            assert(chartSpeed(nm*1000+half,&result) && result == (rpm[i]+rpm[i+1])*500);
        }
    }
    assert(!chartSpeed(-1,&result) && !chartSpeed(85001,&result));
    send("chart 60\n"); expect("68.000 output rpm"); expect("Speed refused");
    send("chart 64.999\n"); expect("Speed refused");
    send("chart 85.001\n"); expect("no extrapolation"); assert(!drive2.speedFrames);
    commission();
    send("accel 30\n"); send("chart 72.5\n");
    expect("60.500 output rpm"); assert(mode == CHART_SPEED && targetErpm == 20328);
    send("status\n"); expect("mode=chart-speed"); expect("chart_load_Nm=72.500"); expect("req_Nm_each=NA");
    advance(12000,true);
    assert(state == HOLD && bothTracking() && drive2.speed == -20328);
    send("stop\n");
    releaseNormally(); assert(!drive2.currentFrames);
}
static void testGates(void)
{
    send("rpm 65.001\n"); assert(!drive2.speedFrames);
    send("torque 60\n"); expect("4 A command ceiling");
    send("torque 0.029\n"); send("torque -1\n"); assert(!drive2.currentFrames);
    send("fixture confirmed 5\n"); send("regen confirmed\n"); send("torque 1\n");
    expect("commissioning"); assert(!drive2.currentFrames);
    commission();
    send("torque 1\n"); expect("fixture");
    send("fixture confirmed 3\n"); send("torque 3.001\n"); expect("fixture");
    send("torque 1\n"); expect("regen");
    send("regen confirmed\n"); send("fixture confirmed nan\n"); send("torque 1\n"); expect("fixture");
    send("fixture confirmed 24\n"); send("torque 11.334\n"); expect("4 A command ceiling");
    send("torque 11.333\n"); assert(mode == TORQUE_CONTROL && targetMA == 3999);
    releaseNormally();
    send("torque 1\n"); expect("fixture"); assert(state == IDLE && !regen);
}
static void testBenchTorque(void)
{
    send("torque 70\n"); expect("24.705 A Iq required");
    assert(!drive2.speedFrames && !drive2.currentFrames && state == IDLE);
    send("bench confirmed 70\n"); expect("commissioning");
    send("torque 10\n"); expect("commissioning");
    assert(!regen && !fixtureLimitMNm && benchLimitMNm == 70000 && !drive1.currentFrames && !drive2.currentFrames);
    commission();
    assert(benchLimitMNm == 70000);
    unsigned priorSpeed = drive2.speedFrames;
    send("bench confirmed 12\n"); send("bench confirmed nan\n");
    send("torque 10\n"); expect("rated fixture");
    assert(!drive2.currentFrames && !regen && !fixtureLimitMNm && !benchLimitMNm);
    send("bench confirmed 12\n"); send("bench confirmed 9                                      \n");
    expect("Bench confirmation cleared"); assert(!regen && !fixtureLimitMNm && !benchLimitMNm);
    send("bench confirmed 19.999\n"); send("torque 10\n");
    expect("20.000 Nm combined exceeds the 19.999 Nm fixture limit");
    assert(state == IDLE && !drive2.currentFrames);
    send("rpm 15                                             \n");
    expect("discarded"); assert(benchLimitMNm == 19999 && state == IDLE);
    send("bench confirmed 70\n");
    send("torque 70\n"); expect("24.705 A Iq required");
    send("torque 1000\n"); expect("4 A command ceiling");
    assert(state == IDLE && !drive2.currentFrames && drive2.speedFrames == priorSpeed);
    send("torque 10\n"); expect("Requested 10.000 Nm per motor. Ramping each to 3.529 A Iq. Hold 800 ms");
    assert(mode == TORQUE_CONTROL && lastId == 0x102 && targetMA == 3529);
    advance(3520,true);
    assert(state == HOLD && drive1.current == 3529 && drive2.current == 3529 && !fault);
    assert(drive1.currentFrames == drive2.currentFrames);
    advance(799,true); assert(state == HOLD);
    advance(1,true); assert(state == RELEASING && disableIssued == BOTH_MOTORS);
    releaseNormally();
    send("status\n"); expect("bench_Nm=70.000");
    send("torque 10\n"); assert(state == RAMP_UP && activeFixtureMNm == 70000);
    send("stop\n"); releaseNormally();
    assert(benchLimitMNm == 70000);
    send("torque 10\n"); assert(state == RAMP_UP && targetMA == 3529);
    send("bench off\n"); expect("session closed");
    assert(state == RELEASING && !benchLimitMNm);
    releaseNormally();
    unsigned priorCurrent = drive2.currentFrames;
    send("torque 10\n"); expect("rated fixture");
    assert(state == IDLE && drive2.speedFrames == priorSpeed && drive2.currentFrames == priorCurrent);
}

static void testBenchSession(const char *name)
{
    commission();
    send("bench confirmed 22\n"); assert(benchLimitMNm == 22000);
    if (!strcmp(name,"bench-init")) {
        SpeedTest_Init();
        assert(!benchLimitMNm);
    } else if (!strcmp(name,"bench-replace")) {
        send("fixture confirmed 8\n");
        send("torque 5\n"); expect("8.000 Nm fixture limit");
        send("torque 3\n"); expect("regen confirmed");
        assert(!benchLimitMNm && !drive1.currentFrames && !drive2.currentFrames);
        return;
    } else if (!strcmp(name,"bench-speed")) {
        send("rpm 15\n"); assert(driving() && !regen && !drive1.currentFrames);
        sampleOne(1,0,-60,25,0); SpeedTest_Poll();
        assert(fault && strstr(fault,"negative Iq") && !benchLimitMNm);
        return;
    } else {
        send("torque 10\n"); send("stop\n"); advance(RELEASE_MS + 1,true);
        assert(state == FAULT && stopUnconfirmed && !benchLimitMNm);
    }
    unsigned prior = drive2.currentFrames;
    send("torque 10\n"); assert(!driving() && drive2.currentFrames == prior);
    send("status\n"); expect("bench_Nm=off");
}

static void testTorque(void)
{
    prepareTorque();
    uint32_t priorSpeed = drive2.speedFrames;
    send("rpm 10\n"); expect("Run active"); assert(mode == TORQUE_CONTROL);
    for (int step=1; step<=50; step++) {
        assert(drive2.current == step*20);
        advance(20,true);
    }
    assert(state == HOLD && targetMA == 1000 && tick-holdStart == 20);
    send("status\n"); expect("mode=torque-current"); expect("req_Nm_each=2.834");
    expect("cmd_erpm=NA cmd_mA=1000"); expect("est_Nm=2.833");
    advance(779,true); assert(state == HOLD);
    advance(1,true); assert(state == RELEASING);
    releaseNormally(); assert(drive2.speedFrames == priorSpeed);
    send("regen confirmed\n"); send("rpm 15.5\n"); assert(mode == SPEED_CONTROL && lastId == 0x302);
}
static void testSpeed(void)
{
    commission();
    send("duration 0.35\n"); send("accel 16.125\n"); send("rpm 23.75\n");
    assert(!regen && targetErpm == 7980 && mode == SPEED_CONTROL);
    send("torque 1\n"); assert(mode == SPEED_CONTROL && !drive2.currentFrames);
    send("status\n"); expect("req_rpm=23.750"); expect("torque_hold_ms=350"); expect("run=until-stop");
    while (state == RAMP_UP) advance(1,true);
    assert(state == HOLD && drive2.speed == -7980);
    advance(12000,true); assert(state == HOLD && bothTracking());
    send("0\n"); assert(state == RELEASING && lastId == 0xF02);
    releaseNormally(); assert(!drive2.currentFrames);
}
static void verifyUntilStop(int rpm)
{
    const unsigned before = drive2.disableFrames;
    advance(12000, true);
    assert(!fault && state == HOLD && bothTracking() && drive2.speed == -rpm * ERPM_PER_RPM);
    assert(drive2.disableFrames == before && !drive2.currentFrames);
    uint32_t elapsed = tick - testStart;
    send("stop\n");
    assert(state == RELEASING && disableIssued == BOTH_MOTORS && drive2.disableFrames == before + 1);
    assert(lastId == 0xF02 && motors[1].firstDisable - testStart == elapsed && runElapsed == elapsed);
    releaseNormally();
    unsigned frames = drive2.speedFrames;
    advance(500, true);
    assert(state == IDLE && drive2.speedFrames == frames && drive2.disableFrames == before + 1);
}
static void testMonitorSpeed(bool cold)
{
    if (!cold) {
        send("2\n");
        assert(mode == SPEED_CONTROL && !checkingLowSpeed && targetErpm == 3360);
        verifyUntilStop(10);
        assert(commissioned);
    }
    send("rpm 15\n");
    assert(mode == SPEED_CONTROL && checkingLowSpeed == cold && targetErpm == 5040);
    if (cold) {
        advance(500, true);
        assert(checkingLowSpeed && state == HOLD && drive2.speed == -3360);
        advance(760, true);
        assert(checkingLowSpeed && drive2.speed == -3360);
        advance(320, true);
        assert(!checkingLowSpeed && drive2.speed == -5040);
    }
    send("status\n"); expect("speed_run_limit_ms=0 speed_hold_ms=until-stop");
    verifyUntilStop(15);
}
static void testCheckpointFault(void)
{
    send("rpm 15\n");
    for (unsigned ms = 0; ms < 1500 && !fault; ms++) {
        tick++;
        if (tick % 20 == 0) sample(0,0,25,0);
        SpeedTest_Poll();
        assert(drive2.speed <= 0 && drive2.speed >= -3360);
    }
    assert(fault && strstr(fault, "10 rpm feedback check") && disableIssued == BOTH_MOTORS && !commissioned);
    unsigned frames = drive2.speedFrames;
    send("rpm 15\n"); expect("Stopping");
    assert(drive2.speedFrames == frames && !drive2.currentFrames);
}
static void testFault(const char *name)
{
    if (!strncmp(name,"torque-",7) || !strcmp(name,"fixture-trip") || !strcmp(name,"accel-trip")) prepareTorque();
    else { stallTx = !strcmp(name,"tx-stall"); send("2\n"); }
    if (!strcmp(name,"current")) sample(0,-500,20,0);
    else if (!strcmp(name,"negative-iq")) sample(0,-51,20,0);
    else if (!strcmp(name,"temperature")) sample(0,0,50,0);
    else if (!strcmp(name,"drive-fault")) sample(0,0,20,3);
    else if (!strcmp(name,"reverse")) sample(-1000,0,20,0);
    else if (!strcmp(name,"speed-trip")) sample(13*336,0,20,0);
    else if (!strcmp(name,"torque-trip")) sample(3370,0,20,0);
    else if (!strcmp(name,"fixture-trip")) sample(0,354,20,0);
    else if (!strcmp(name,"accel-trip")) sample(1000,0,20,0);
    else if (!strcmp(name,"timeout") || !strcmp(name,"torque-timeout")) {
        tick = testStart + 8000; sample(0,0,20,0); motors[0].lastRx=motors[1].lastRx=tick; lastTx=tick;
    } else if (!strcmp(name,"stale") || !strcmp(name,"torque-stale")) advance(100,false);
    else if (!strcmp(name,"uart-error")) uartHealthy = false;
    else if (!strcmp(name,"invalid-frame")) { header.DataLength = 4; sample(0,0,20,0); }
    else if (!strcmp(name,"bus-off")) { mockProtocol.BusOff = 1; HAL_FDCAN_ErrorStatusCallback(&hfdcan1,4); }
    else if (!strcmp(name,"tx-stall")) advance(20,true);
    else if (!strcmp(name,"tracking")) {
        for (int i=0; i<=3000 && !fault; i++) { tick++; if (tick%20 == 0) sample(0,0,25,0); SpeedTest_Poll(); }
    } else assert(0);
    SpeedTest_Poll();
    assert(state == RELEASING && fault && !commissioned && !regen && !fixtureLimitMNm);
    if (strstr(name,"timeout")) assert(!strcmp(fault,"Overall test timeout"));
    if (!strcmp(name,"torque-trip")) assert(strstr(fault,"overspeed"));
    if (!strcmp(name,"fixture-trip")) assert(strstr(fault,"fixture"));
    if (!strcmp(name,"negative-iq")) assert(strstr(fault,"negative Iq"));
    if (!strcmp(name,"invalid-frame")) {
        send("status\n"); expect("CAN detail source=rx-invalid-header");
    }
    uartHealthy = true;
    uint32_t frames = drive2.speedFrames+drive2.currentFrames;
    advance(220,false); assert(state == FAULT && stopUnconfirmed);
    send("reset\n"); send("rpm 10\n");
    assert(state == FAULT && drive2.speedFrames+drive2.currentFrames == frames);
    if (!strcmp(name,"current")) {
        advance(320,true); send("reset\n"); assert(state == RELEASING && disableIssued == BOTH_MOTORS);
        sample(0,0,25,0x77); SpeedTest_Poll(); assert(state == FAULT && !stopUnconfirmed);
        advance(320,true); send("reset\n"); assert(!fault && state == IDLE && !commissioned);
        advance(1000,true); assert(drive2.speedFrames+drive2.currentFrames == frames);
    }
}
static void testCanReset(const char *name)
{
    if (!strcmp(name,"can-reset-idle")) {
        mockCounters.TxErrorCnt = 6;
        advance(20,true); send("2\n");
        assert(!fault && state == IDLE && !drive2.speedFrames);
    } else {
        /* Repeated TX errors end the test. The drive then confirms disable
         * and RX stays healthy while TEC remains at six. */
        send("2\n");
        mockCounters.TxErrorCnt = 8;
        mockProtocol.LastErrorCode = 3; /* Simulate a missing CAN ACK. */
        hfdcan1.ErrorCode = HAL_FDCAN_ERROR_PROTOCOL_ARBT;
        HAL_FDCAN_ErrorCallback(&hfdcan1);
        assert(hfdcan1.ErrorCode == HAL_FDCAN_ERROR_NONE);
        hfdcan1.ErrorCode = HAL_FDCAN_ERROR_PROTOCOL_ARBT;
        HAL_FDCAN_ErrorCallback(&hfdcan1);
        mockCounters.TxErrorCnt = 6;
        mockProtocol.LastErrorCode = 0; /* Successful traffic before foreground polls. */
        advance(1,true);
        assert(fault && disableIssued == BOTH_MOTORS && state == RELEASING);
        sample(0,0,25,0x77); SpeedTest_Poll(); advance(320,true);
        assert(state == FAULT && settled(tick) && !stopUnconfirmed && counters.TxErrorCnt == 6);
        send("status\n"); expect("TEC=6 REC=0");
        expect("CAN detail source=nominal-protocol LEC=ACK TEC=8 REC=0");
    }
    if (!strcmp(name,"can-reset-warning")) {
        mockProtocol.Warning = 1;
        mockCounters.TxErrorCnt = 100;
        advance(20,true);
        assert(busDegraded);
    }
    uint32_t faultsBefore = canErrors;
    unsigned motion = drive2.speedFrames + drive2.currentFrames, disables = drive2.disableFrames;
    failInit = !strcmp(name,"can-reset-init");
    send("reset\n");
    assert(peripheralResets == 1 && state == FAULT && !motors[0].seen && !motors[1].seen);
    if (failInit) {
        assert(canResetCheck == CHECK_OFF && !canReady && canCheckRequired);
        failInit = false; send("reset\n"); assert(peripheralResets == 2);
    }
    assert(canResetCheck == CHECK_FEEDBACK && drive2.disableFrames == disables);
    send("reset\n"); expect("already in progress");
    send("rpm 10\n"); expect("Checking CAN");
    sample(0,0,25,0x77); SpeedTest_Poll(); /* A reply before the probe is irrelevant. */
    if (!strcmp(name,"can-reset-no-rx")) {
        advance(500,false); assert(canResetCheck == CHECK_OFF && state == FAULT && drive2.disableFrames == disables); return;
    }
    if (!strcmp(name,"can-reset-stop")) {
        send("stop\n"); advance(500,true);
        assert(state == FAULT && canCheckRequired && canResetCheck == CHECK_OFF && drive2.disableFrames == disables); return;
    }
    advance(240,true); assert(drive2.disableFrames == disables);
    stallTx = !strcmp(name,"can-reset-no-tx");
    advance(80,true);
    assert(canResetCheck == CHECK_DISABLE_ACK && lastId == 0xF02 && drive2.disableFrames == disables+1);
    if (stallTx || !strcmp(name,"can-reset-no-ack")) {
        if (stallTx) { sample(0,0,25,0x77); SpeedTest_Poll(); assert(canResetCheck == CHECK_DISABLE_ACK); }
        advance(220,true);
        assert(state == FAULT && stopUnconfirmed && canCheckRequired && canResetCheck == CHECK_OFF);
        sample(0,0,25,0x77); SpeedTest_Poll(); assert(stopUnconfirmed);
        assert(drive2.disableFrames == disables+1 && !registers.TXBRP);
        stallTx = false; send("reset\n"); assert(canResetCheck == CHECK_FEEDBACK);
        advance(320,true); assert(canResetCheck == CHECK_DISABLE_ACK);
    }
    sample(0,0,25,0x77); SpeedTest_Poll();
    assert(canResetCheck == CHECK_STANDSTILL && !motors[0].seen && !motors[1].seen && !stopUnconfirmed);
    if (!strcmp(name,"can-reset-new-error")) {
        hfdcan1.ErrorCode = HAL_FDCAN_ERROR_PROTOCOL_ARBT;
        HAL_FDCAN_ErrorCallback(&hfdcan1);
        advance(350,true); assert(canErrors == faultsBefore+1 && state == FAULT && canCheckRequired); return;
    }
    if (!strcmp(name,"can-reset-rec")) {
        mockCounters.RxErrorCnt = 1;
        advance(350,true); assert(counters.RxErrorCnt == 1 && state == FAULT && canCheckRequired); return;
    }
    if (!strcmp(name,"can-reset-moving") || !strcmp(name,"can-reset-hot")) {
        for (unsigned i=0; i<500; i++) {
            tick++;
            if (tick % 20 == 0) sample(1000,0,!strcmp(name,"can-reset-hot") ? 55 : 25,0);
            SpeedTest_Poll();
        }
        assert(state == FAULT && canCheckRequired && canResetCheck == CHECK_OFF);
        assert(drive2.speedFrames+drive2.currentFrames == motion); return;
    }
    advance(240,true); assert(state == FAULT);
    send("2\n"); expect("Checking CAN");
    advance(100,true); assert(state == IDLE && !fault && canResetCheck == CHECK_OFF && !canCheckRequired);
    send("status\n"); assert(!strstr(output,"CAN detail"));
    assert(!commissioned && !regen && !fixtureLimitMNm && counters.TxErrorCnt == 0 && canErrors == faultsBefore);
    advance(1000,true); assert(drive2.speedFrames+drive2.currentFrames == motion);
    send("2\n"); assert(drive2.speedFrames+drive2.currentFrames == motion+1);
}

static void testLiveSpeed(const char *name)
{
    send("terminal?\n"); expect("AKH70 terminal v1 ready");
    send("heartbeat\n"); send("rpm 15\n");
    assert(monitorHeartbeat && checkingLowSpeed && !regen);
    for (unsigned beat = 0; beat < 120; beat++) {
        advance(100,true);
        send("heartbeat\n");
        assert(driving() && !fault && !drive2.disableFrames);
    }
    assert(state == HOLD && bothTracking() && drive2.speed == -5040);
    send("status\n"); expect("run=until-stop");
    if (!strcmp(name,"live-feedback") || !strcmp(name,"live-current")) {
        if (!strcmp(name,"live-feedback")) advance(FEEDBACK_MAX_MS,false);
        else { sampleOne(1,drive1.speed,500,25,0); SpeedTest_Poll(); }
        assert(fault && state == RELEASING && disableIssued == BOTH_MOTORS);
        unsigned frames = drive2.speedFrames;
        send("heartbeat\n"); advance(250,true);
        assert(state == FAULT && drive2.speedFrames == frames);
        return;
    }
    if (!strcmp(name,"live-tracking")) {
        for (unsigned ms = 0; ms < 900 && !fault; ms++) {
            tick++;
            if (tick % 20 == 0) sample(0,0,25,0);
            if (ms % 100 == 0) send("heartbeat\n");
            SpeedTest_Poll();
        }
        assert(fault && state == RELEASING && disableIssued == BOTH_MOTORS); return;
    }
    if (!strcmp(name,"live-disconnect")) {
        advance(499,true); assert(driving());
        advance(1,true); assert(state == RELEASING);
    } else send("stop\n");
    assert(disableIssued == BOTH_MOTORS && lastId == 0xF02 && !fault);
    unsigned frames = drive2.speedFrames;
    releaseNormally();
    send("heartbeat\n"); advance(600,true);
    assert(state == IDLE && drive2.speedFrames == frames && !drive2.currentFrames);
}

static void injectAckError(void)
{
    mockProtocol.LastErrorCode = FDCAN_PROTOCOL_ERROR_ACK;
    mockCounters.TxErrorCnt = 8;
    hfdcan1.ErrorCode = HAL_FDCAN_ERROR_PROTOCOL_ARBT;
    HAL_FDCAN_ErrorCallback(&hfdcan1);
}

static void testSingleMotor(unsigned id, const char *scenario)
{
    unsigned other = id == 1 ? 2 : 1;
    unsigned mask = 1U << (id - 1);
    MockDrive *target = id == 1 ? &drive1 : &drive2;
    MockDrive *stationary = id == 1 ? &drive2 : &drive1;
    const char *command = id == 1 ? "test 1\n" : "test 2\n";
    if (!strcmp(scenario, "stop")) command = id == 1 ? "test1\n" : "test2\n";
    bool onlyTarget = !strcmp(scenario, "only-connected");
    if (!strcmp(scenario, "missing")) {
        advance(FEEDBACK_MAX_MS, false);
        sampleOne(other,0,0,25,0); SpeedTest_Poll();
        send(command); expect(id == 1 ? "Waiting for ID 1 feedback" : "Waiting for ID 2 feedback");
        assert(state == IDLE && !drive2.speedFrames && !drive1.speedFrames);
        return;
    }
    if (onlyTarget) {
        for (unsigned ms=0; ms<120; ms++) {
            tick++;
            if (tick % 20 == 0) sampleOne(id,0,0,25,0);
            SpeedTest_Poll();
        }
    }
    send(command);
    assert(state == RAMP_UP && mode == (id == 1 ? ID1_SPEED_TEST : ID2_SPEED_TEST) && target->speedFrames == 1);
    send(id == 1 ? "test2\n" : "test1\n"); expect("Run active");
    send("rpm 15\n"); expect("Run active");
    send("status\n"); expect(id == 1 ? "mode=id1-speed-test req_rpm=5.000" : "mode=id2-speed-test req_rpm=5.000");
    expect("speed_run_limit_ms=5000");
    if (!strcmp(scenario, "can-fault")) {
        injectAckError(); SpeedTest_Poll();
        assert(fault && !strcmp(fault, "CAN communication error"));
    } else if (!strcmp(scenario, "stop")) {
        send("stop\n");
    } else if (!strcmp(scenario, "unexpected-motion")) {
        sampleOne(other, 2 * ERPM_PER_RPM, 0, 25, 0); SpeedTest_Poll();
        assert(fault && faultMotor == other);
    } else {
        for (unsigned ms=1; ms<=SPEED_TEST_MS; ms++) {
            tick++;
            if (tick % 20 == 0) {
                if (!onlyTarget) sampleOne(other,0,0,25,0);
                sampleOne(id,target->speed,0,25,0);
            }
            SpeedTest_Poll();
            if (ms == 600) assert(target->speed == (id == 1 ? 5 : -5) * ERPM_PER_RPM && motors[id-1].qualified);
            if (ms < SPEED_TEST_MS) assert(driving() && !target->disableFrames);
        }
        assert(!fault && runElapsed == SPEED_TEST_MS);
    }
    assert(state == RELEASING && disableIssued == mask && lastId == 0xF00 + id);
    unsigned sent = target->speedFrames;
    sampleOne(other,0,0,25,0x77); SpeedTest_Poll();
    assert(state == RELEASING && stopUnconfirmed && !disableAcked);
    if (!strcmp(scenario, "no-ack")) {
        advance(RELEASE_MS,true); assert(state == FAULT && stopUnconfirmed);
    } else {
        sampleOne(id,0,0,25,0x77); SpeedTest_Poll();
        assert(!stopUnconfirmed && state == (fault ? FAULT : IDLE) && disableAcked == mask);
    }
    assert(!stationary->speedFrames && !stationary->currentFrames && !stationary->disableFrames && !target->currentFrames);
    assert(!commissioned && target->speedFrames == sent);
    if (!strcmp(scenario, "timed")) {
        advance(320,true); send("rpm 5\n");
        assert(driving() && stationary->speedFrames == 1 && target->speedFrames == sent + 1);
    }
}

static void testBoth(const char *scenario)
{
    if (!strcmp(scenario, "missing-feedback")) {
        advance(FEEDBACK_MAX_MS, false);
        sampleOne(2,0,0,25,0); SpeedTest_Poll();
        send("both\n"); expect("Waiting for ID 1 feedback");
        assert(state == IDLE && !drive1.speedFrames && !drive2.speedFrames);
        return;
    }
    if (!strcmp(scenario, "60rpm")) {
        send("both 60\r\n"); expect("60.000 rpm");
        assert(checkingLowSpeed && mode == BOTH_SPEED_TEST);
        advance(600,true);
        assert(checkingLowSpeed && drive1.speed == 3360 && drive2.speed == -3360);
        advance(3600,true);
        assert(state == HOLD && bothTracking() && drive1.speed == 20160 && drive2.speed == -20160);
        sampleOne(2,-20160,-120,25,0); SpeedTest_Poll();
        assert(!fault);
        advance(799,true);
        assert(driving() && !drive1.disableFrames && !drive2.disableFrames);
        advance(1,true);
        assert(runElapsed == 5000 && disableIssued == BOTH_MOTORS);
        releaseNormally();
        return;
    }
    send("both\r\n");
    assert(mode == BOTH_SPEED_TEST && drive1.speedFrames == 1 && drive2.speedFrames == 1);
    send("test 1\n"); expect("Run active");
    advance(300,true);
    assert(state == HOLD && drive1.speed == 5 * ERPM_PER_RPM && drive2.speed == -drive1.speed);
    send("status\n"); expect("mode=both-speed-test req_rpm=5.000"); expect("speed_run_limit_ms=5000");
    expect("run=timed");
    if (!strcmp(scenario, "stop")) {
        send("stop\n"); assert(runElapsed == 300);
    } else if (!strcmp(scenario, "id2-opposing")) {
        sampleOne(2,-1680,51,25,0); SpeedTest_Poll();
        assert(faultMotor == 2 && strstr(fault,"negative Iq"));
    } else if (!strcmp(scenario, "id2-reverse")) {
        sampleOne(2,1680,0,25,0); SpeedTest_Poll();
        assert(faultMotor == 2 && strstr(fault,"reverse motion"));
    } else if (!strcmp(scenario, "can-fault")) {
        injectAckError(); SpeedTest_Poll();
        assert(fault && !strcmp(fault, "CAN communication error"));
    } else {
        advance(4699,true); assert(driving() && !drive1.disableFrames && !drive2.disableFrames);
        advance(1,true); assert(runElapsed == 5000);
    }
    assert(state == RELEASING && disableIssued == BOTH_MOTORS);
    assert(drive1.disableFrames && drive2.disableFrames && drive1.speedFrames == drive2.speedFrames);
    unsigned motionFrames = drive1.speedFrames;
    sampleOne(1,0,0,25,0x77); SpeedTest_Poll();
    assert(disableAcked == 1 && stopUnconfirmed && state == RELEASING);
    sampleOne(2,0,0,25,0x77); SpeedTest_Poll();
    assert(disableAcked == BOTH_MOTORS && !stopUnconfirmed && state == (fault ? FAULT : IDLE));
    advance(320,true);
    assert(!drive1.currentFrames && !drive2.currentFrames);
    assert(drive1.speedFrames == motionFrames && drive2.speedFrames == motionFrames);
}

static void testPair(const char *name)
{
    if (!strcmp(name,"pair-reset-missing-ack")) {
        mockCounters.TxErrorCnt = 6; advance(20,true); send("reset\n");
        advance(320,true);
        assert(canResetCheck == CHECK_DISABLE_ACK && drive1.disableFrames == 1 && drive2.disableFrames == 1);
        sampleOne(1,0,0,25,0x77); sampleOne(1,0,0,25,0x77); SpeedTest_Poll();
        assert(disableAcked == 1 && canResetCheck == CHECK_DISABLE_ACK);
        advance(210,true);
        assert(state == FAULT && canResetCheck == CHECK_OFF && stopUnconfirmed);
        send("rpm 15\n"); assert(!drive1.speedFrames && !drive2.speedFrames);
        return;
    }
    if (!strcmp(name,"pair-status")) {
        sampleOne(2,3360,120,30,0); sampleOne(1,1680,45,28,0); SpeedTest_Poll();
        send("status\n");
        expect("id=1 rpm=5.00 Iq=0.45A"); expect("board=28C");
        expect("id=2 rpm=10.00 Iq=1.20A"); expect("board=30C");
        return;
    }
    if (!strcmp(name,"pair-missing-1") || !strcmp(name,"pair-missing-2")) {
        unsigned live = !strcmp(name,"pair-missing-1") ? 2 : 1;
        for (unsigned ms=0; ms<120; ms++) {
            tick++;
            if (tick % 20 == 0) sampleOne(live,0,0,25,0);
            SpeedTest_Poll();
        }
        send("rpm 15\n"); expect(live == 2 ? "ID 1 feedback" : "ID 2 feedback");
        assert(state == IDLE && !drive1.speedFrames && !drive2.speedFrames);
        return;
    }
    if (!strcmp(name,"pair-partial-tx")) {
        failQueueId = 0x302;
        send("rpm 15\n"); advance(1,true);
        assert(drive1.speedFrames == 1 && !drive2.speedFrames && state == RELEASING && fault);
        assert(drive1.disableFrames == 1 && drive2.disableFrames == 1);
        return;
    }
    if (!strcmp(name,"pair-fixture")) {
        commission();
        send("bench confirmed 20\n"); send("torque 10\n"); advance(3520,true);
        assert(state == HOLD && drive1.current == 3529 && drive2.current == 3529);
        sampleOne(1,0,352,25,0); sampleOne(2,0,355,25,0); SpeedTest_Poll();
        assert(state == RELEASING && fault && strstr(fault,"fixture"));
        assert(!benchLimitMNm);
        assert(drive1.current == 0 && drive2.current == 0);
        return;
    }
    send("rpm 60\n");
    for (unsigned step=0; step<600; step++) {
        assert(drive1.speed == -drive2.speed && drive1.speed > 0 && drive1.speed <= 20160);
        assert(drive1.speedFrames == drive2.speedFrames && !drive1.currentFrames && !drive2.currentFrames);
        advance(20,true);
    }
    assert(state == HOLD && bothTracking() && drive1.speed == 20160 && !fault);
    if (!strcmp(name,"pair-stale-1") || !strcmp(name,"pair-lag-2")) {
        bool stale = !strcmp(name,"pair-stale-1");
        for (unsigned ms=0; ms<1000 && !fault; ms++) {
            tick++;
            if (tick % 20 == 0) {
                if (!stale) sampleOne(1,20160,0,25,0);
                sampleOne(2,stale ? -20160 : 0,0,25,0);
            }
            SpeedTest_Poll();
        }
        assert(fault && faultMotor == (stale ? 1U : 2U) && state == RELEASING);
        assert(drive1.disableFrames && drive2.disableFrames);
    } else if (!strcmp(name,"pair-hot-1")) {
        sampleOne(1,20160,0,50,0); SpeedTest_Poll();
        assert(faultMotor == 1 && state == RELEASING && drive1.disableFrames && drive2.disableFrames);
    } else {
        if (!strcmp(name,"pair-partial-disable")) failQueueId = 0xf01;
        send("stop\n");
        assert(drive2.disableFrames == 1 && state == RELEASING);
        sampleOne(2,0,0,25,0x77); sampleOne(2,0,0,25,0x77); SpeedTest_Poll();
        assert(state == RELEASING && disableAcked == 2 && stopUnconfirmed);
        failQueueId = 0;
        advance(20,true); assert(drive1.disableFrames && drive2.disableFrames == 1);
        if (!strcmp(name,"pair-missing-disable")) {
            advance(200,true); assert(state == FAULT && stopUnconfirmed); return;
        }
        sampleOne(1,0,0,25,0x77); SpeedTest_Poll();
        assert(state == IDLE && disableAcked == BOTH_MOTORS && !stopUnconfirmed);
    }
}

static void testAckRetry(const char *name)
{
    stallTx = true;
    send("2\n"); injectAckError(); advance(1,true);
    assert(speedAck == ACK_PENDING && driving() && !fault && drive2.speedFrames == 1);
    if (!strcmp(name,"ack-timeout")) {
        advance(19,true);
        assert(state == RELEASING && fault && canCheckRequired && drive2.speedFrames == 1);
        send("status\n"); expect("unacknowledged by deadline"); expect("LEC=ACK"); return;
    }
    stallTx = false;
    registers.TXBRP = 0;
    registers.TXBTO = !strcmp(name,"ack-cancelled") ? 1U : 3U;
    advance(1,true);
    if (!strcmp(name,"ack-cancelled")) {
        assert(fault && state == RELEASING && !recoveredAcks); return;
    }
    assert(speedAck == ACK_RECOVERED && recoveredAcks == 1 && !fault);
    advance(18,true); assert(drive2.speedFrames == 2);
    if (!strcmp(name,"ack-repeat")) {
        injectAckError(); advance(1,true);
        assert(fault && state == RELEASING && canCheckRequired);
        sample(0,0,25,0x77); SpeedTest_Poll(); advance(320,true);
        send("rpm 15\n"); expect("Stopped: CAN communication error"); return;
    }
    advance(12000,true); assert(state == HOLD && !fault);
    send("stop\n"); releaseNormally();
    send("status\n"); expect("ack_recovered=1"); assert(!firstCanIncident.source);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const char *name = argv[1];
    if (!strcmp(name,"tick-wrap") || !strcmp(name,"can-reset-wrap")) tick = UINT32_MAX-1000;
    header = (FDCAN_RxHeaderTypeDef){.Identifier=0x2902,.IdType=FDCAN_EXTENDED_ID,.DataLength=8};
    SpeedTest_Init(); advance(320,true);
    assert(settled(tick) && !drive2.speedFrames && !drive2.currentFrames && !drive2.disableFrames);
    if (!strncmp(name,"can-reset-",10)) testCanReset(name);
    else if (!strncmp(name,"pair-",5)) testPair(name);
    else if (!strncmp(name,"both-",5)) testBoth(name+5);
    else if (!strncmp(name,"id1-",4)) testSingleMotor(1, name+4);
    else if (!strncmp(name,"id2-",4)) testSingleMotor(2, name+4);
    else if (!strncmp(name,"live-",5)) testLiveSpeed(name);
    else if (!strncmp(name,"ack-",4)) testAckRetry(name);
    else if (!strcmp(name,"parser")) testParser();
    else if (!strcmp(name,"chart")) testChart();
    else if (!strcmp(name,"gates")) testGates();
    else if (!strcmp(name,"torque")) testTorque();
    else if (!strcmp(name,"bench-torque")) testBenchTorque();
    else if (!strncmp(name,"bench-",6)) testBenchSession(name);
    else if (!strcmp(name,"terminal-torque")) {
        prepareTorque();
        send("heartbeat\n");
        releaseNormally();
        send("fixture confirmed 10\n"); send("regen confirmed\n"); send("heartbeat\n");
        send("torque 2.834\n");
        assert(mode == TORQUE_CONTROL && !monitorHeartbeat);
        for (unsigned i=0; i<19 && driving(); i++) {
            send("heartbeat\n"); advance(100,true);
        }
        assert(state == RELEASING && runElapsed == 1780);
        releaseNormally();
    }
    else if (!strcmp(name,"speed") || !strcmp(name,"tick-wrap")) testSpeed();
    else if (!strcmp(name,"cold-speed") || !strcmp(name,"repeat-speed"))
        testMonitorSpeed(!strcmp(name,"cold-speed"));
    else if (!strcmp(name,"checkpoint-fault")) testCheckpointFault();
    else if (!strcmp(name,"can-detail-first")) {
        send("2\n");
        mockProtocol.LastErrorCode = 5;
        mockCounters.TxErrorCnt = 8;
        hfdcan1.ErrorCode = HAL_FDCAN_ERROR_PROTOCOL_ARBT;
        HAL_FDCAN_ErrorCallback(&hfdcan1);
        mockProtocol.LastErrorCode = 0;
        HAL_FDCAN_RxFifo0Callback(&hfdcan1,FDCAN_IT_RX_FIFO0_MESSAGE_LOST);
        SpeedTest_Poll();
        assert(state == RELEASING && disableIssued == BOTH_MOTORS && canErrors == 2);
        mockProtocol.Warning = 1;
        HAL_FDCAN_ErrorStatusCallback(&hfdcan1,FDCAN_IT_ERROR_WARNING);
        SpeedTest_Poll();
        send("status\n"); expect("CAN detail source=nominal-protocol LEC=bit0 TEC=8");
        assert(canErrors == 3 && drive2.speedFrames == 1);
    } else if (!strcmp(name,"can-detail-polled")) {
        mockProtocol.ErrorPassive = 1;
        mockCounters.RxErrorCnt = 128;
        advance(5,true);
        send("status\n"); expect("CAN detail source=error-passive LEC=none TEC=0 REC=128");
        assert(state == FAULT && !drive2.speedFrames);
    }
    else if (!strcmp(name,"duration-speed")) {
        send("duration .350\n"); send("duration 3\n");
        expect("Speed runs until stop"); assert(holdMs == 350);
        send("decel 30\n"); send("rpm 15\n");
        assert(!regen && !monitorHeartbeat);
        verifyUntilStop(15);
    }
    else if (!strcmp(name,"console")) {
        output[0] = 0; advance(600,true); assert(!output[0]);
        send("status\n"); expect("mode=none"); expect("est_Nm=0.000"); expect("fault=none");
        send("help\n"); expect("fixture confirmed"); expect("stream on/off"); expect("torque N");
        send("stream on\n"); output[0] = 0; advance(200,true); expect("ids=1,2 idle");
        send("stream off\n"); output[0] = 0; advance(600,true); assert(!output[0]);
        assert(!drive2.currentFrames && !drive2.speedFrames && !drive2.disableFrames);
    } else if (!strcmp(name,"current-duration")) {
        commission(); send("duration 0.351\n"); send("regen confirmed\n"); send("fixture confirmed 3\n");
        send("torque 1.2\n");
        while (state == RAMP_UP) advance(1,true);
        assert(state == HOLD && drive2.current == 423);
        advance(350,true); assert(state == HOLD);
        advance(1,true); assert(state == RELEASING && lastId == 0xF02);
        releaseNormally();
    }
    else if (!strcmp(name,"profile")) {
        send("accel 10\n"); send("1\n");
        advance(3000,true);
        assert(state == RAMP_UP && -drive2.speed < targetErpm && !drive2.disableFrames);
        verifyUntilStop(65);
    } else if (!strcmp(name,"firmware-stop")) {
        send("rpm 15\n"); advance(10000,true);
        assert(state == HOLD && bothTracking() && !drive2.disableFrames);
        SpeedTest_RequestStop();
        SpeedTest_Poll();
        assert(state == RELEASING && drive2.disableFrames == 1 && lastId == 0xF02);
        releaseNormally(); unsigned before = drive2.speedFrames;
        advance(1000,true); assert(state == IDLE && drive2.speedFrames == before);
    } else if (!strcmp(name,"stop") || !strcmp(name,"release") || !strcmp(name,"torque-stop")) {
        if (!strcmp(name,"torque-stop")) prepareTorque(); else send("2\n");
        send("0\n"); assert(state == RELEASING && disableIssued == BOTH_MOTORS && lastId == 0xF02);
        if (!strcmp(name,"release")) { advance(201,true); assert(state == FAULT && stopUnconfirmed); }
        else { releaseNormally(); assert(!fixtureLimitMNm && !regen); }
    } else testFault(name);
    puts(name);
    return 0;
}
