// Teensy 4.0 CAN2 receiver for the STM32 + iC-TW39 encoder board.
// Wiring: Teensy pin 1 (CTX2) -> transceiver TXD, pin 0 (CRX2) <- transceiver RXD,
//         CANH-CANH, CANL-CANL, common GND. 500 kbit/s, classic CAN.
// Frame layout (little-endian) must match can_update() in Core/Src/main.c:
//   0x100  uint32 angle (26 bit, 360 deg = 2^26) | int32 turns
//   0x101  int32 ABZ RPM x1000                   | int32 SPI RPM x1000
//   0x102  int32 ABZ count | uint8 SPI status | uint8 flags | uint16 sequence
#include <Arduino.h>
#include <FlexCAN_T4.h>

static FlexCAN_T4<CAN2, RX_SIZE_256, TX_SIZE_16> can2;

static uint32_t angleRaw, frames, lost;
static int32_t turns, abzRpm, spiRpm, abzCount;
static uint8_t spiStatus, flags;
static uint16_t lastSeq;
static bool haveSeq;
static uint32_t lastFrameMs, lastPrintMs;

// Transceiver self-test (before CAN starts): a working transceiver copies TXD back to RXD.
static const char *echoResult = "?";
static void transceiverEchoTest() {
  pinMode(0, INPUT_PULLUP);                      // CRX2
  pinMode(1, OUTPUT);                            // CTX2
  digitalWrite(1, HIGH); delayMicroseconds(50);
  int idle = digitalRead(0);
  digitalWrite(1, LOW);  delayMicroseconds(20);  // short dominant pulse
  int dom = digitalRead(0);
  digitalWrite(1, HIGH);
  echoResult = (idle && !dom) ? "OK" : (!idle ? "RX STUCK LOW" : "NO ECHO");
}

static void handle(const CAN_message_t &m) {
  if (m.flags.extended || m.len != 8) return;
  switch (m.id) {
    case 0x100:
      memcpy(&angleRaw, &m.buf[0], 4);
      memcpy(&turns, &m.buf[4], 4);
      break;
    case 0x101:
      memcpy(&abzRpm, &m.buf[0], 4);
      memcpy(&spiRpm, &m.buf[4], 4);
      break;
    case 0x102: {
      uint16_t seq;
      memcpy(&abzCount, &m.buf[0], 4);
      spiStatus = m.buf[4];
      flags = m.buf[5];
      memcpy(&seq, &m.buf[6], 2);
      // A big jump means the STM32 was reset, not that frames were lost.
      uint16_t gap = (uint16_t)(seq - lastSeq - 1);
      if (haveSeq && gap < 1000) lost += gap;
      lastSeq = seq;
      haveSeq = true;
      break;
    }
    default:
      return;
  }
  frames++;
  lastFrameMs = millis();
}

void setup() {
  Serial.begin(115200);
  transceiverEchoTest();
  can2.begin();
  can2.setBaudRate(500000);
}

void loop() {
  CAN_message_t m;
  while (can2.read(m)) handle(m);

  uint32_t now = millis();
  if (now - lastPrintMs < 200) return;   // 5 lines per second
  lastPrintMs = now;

  if (frames == 0 || now - lastFrameMs > 500) {
    // FlexCAN2 ESR1 bit 18 (SYNCH): set once the receiver sees an idle (recessive) bus.
    bool synced = (*(volatile uint32_t *)0x401D4020 & (1u << 18)) != 0;
    Serial.printf("waiting for CAN data on CAN2 (500 kbit/s)... Teensy sees the bus %s, Teensy transceiver echo: %s\n",
                  synced ? "idle (OK)" : "STUCK LOW (check transceiver power and CANH/CANL)", echoResult);
    haveSeq = false;
    return;
  }
  Serial.printf("angle=%8.3f deg  turns=%ld  ABZ=%9.3f rpm  SPI=%9.3f rpm  count=%ld  status=0x%02X  chip=%s  frames=%lu  lost=%lu\n",
                angleRaw * (360.0 / 67108864.0), (long)turns, abzRpm / 1000.0, spiRpm / 1000.0,
                (long)abzCount, spiStatus, (flags & 1) ? "OK" : "NO", (unsigned long)frames, (unsigned long)lost);
}
