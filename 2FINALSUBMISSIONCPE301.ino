// CPE 301 Final Project - Swamp Cooler Control System
// Group 12
// NAME: Estrella Alvarez 

#include <Arduino.h>            
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>
#include <stdio.h>

#if F_CPU != 16000000UL
#error "This sketch requires a 16 MHz Arduino Mega 2560."
#endif

// Temperature limits and update times
const uint16_t WATER_LOW_ADC = 70;
const uint16_t WATER_IMPLAUSIBLE_ADC = 900;
const int16_t ACTIVE_ON_TENTHS = 250;   // fan turns on above 25 C
const int16_t ACTIVE_OFF_TENTHS = 230;  // fan turns off below 23 C
const uint32_t WATER_PERIOD_MS = 500UL;
const uint32_t DHT_PERIOD_MS = 3000UL;
const uint32_t LCD_PERIOD_MS = 3000UL;
const uint32_t MINUTE_PERIOD_MS = 60000UL;
const uint32_t DEBOUNCE_MS = 40UL;

// System states and variables
enum State { OFF_STATE, IDLE_STATE, ACTIVE_STATE, ERROR_STATE };
enum Fault { NO_FAULT, LOW_WATER, WATER_SIGNAL_FAULT, DHT_FAULT };
State currentState = OFF_STATE;
Fault currentFault = NO_FAULT;
volatile bool onInterrupt = false;

struct Button {
  bool lastRaw;
  bool stable;
  uint32_t changedAt;
};
Button offButton = { false, false, 0 };
Button resetButton = { false, false, 0 };
bool onPending = false;
uint32_t onStarted = 0;
uint32_t lastWaterRead = 0;
uint32_t lastDhtRead = 0;
uint32_t lastLCDUpdate = 0;
uint32_t lastMinuteReport = 0;
uint8_t failedDhtReads = 0;
uint16_t waterADC = 0;
int16_t temperatureTenths = 0;
uint16_t humidityTenths = 0;
bool haveDhtReading = false;
bool haveWaterReading = false;
bool motorRunning = false;
bool rtcReady = false;

// Timer1 is used for the short delays needed by the sensors and LCD.
// At 16 MHz with a prescaler of 8, Timer1 counts twice per microsecond.
// The waits are short enough that the timer does not wrap during one wait.
void timer1Begin() {
  TCCR1A = 0;
  TCCR1B = (1 << CS11);  // divide the clock by 8
  TCNT1 = 0;
}
void waitMicroseconds16(uint16_t us) {
  uint16_t start = TCNT1;
  uint16_t ticks = (uint16_t)(us * 2U);
  while ((uint16_t)(TCNT1 - start) < ticks) { }
}
bool waitDhtLevel(bool high, uint16_t timeoutUs) {
  uint16_t start = TCNT1;
  uint16_t limit = (uint16_t)(timeoutUs * 2U);
  while (((PINH & (1 << PH4)) != 0) != high) {
    if ((uint16_t)(TCNT1 - start) >= limit) return false;
  }
  return true;
}

// Send messages to the Serial Monitor using USART0 registers.
void uartBegin() {
  const uint16_t ubrr = (uint16_t)(F_CPU / (16UL * 9600UL) - 1UL);
  UCSR0A = 0;
  UBRR0H = (uint8_t)(ubrr >> 8);
  UBRR0L = (uint8_t)ubrr;
  UCSR0B = (1 << TXEN0);
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);
}
void uartPut(char c) {
  while (!(UCSR0A & (1 << UDRE0))) { }
  UDR0 = (uint8_t)c;
}
void uartText(const char *s) {
  while (*s) uartPut(*s++);
}
void uartNewline() { uartPut('\r'); uartPut('\n'); }
void uartUnsigned(uint16_t value) {
  char b[8];
  snprintf(b, sizeof(b), "%u", (unsigned int)value);
  uartText(b);
}
void uartTenths(int16_t value) {
  if (value < 0) { uartPut('-'); value = -value; }
  uartUnsigned((uint16_t)value / 10U);
  uartPut('.');
  uartPut((char)('0' + (value % 10)));
}

// Read the DS1307 clock using TWI registers.
void twiBegin() {
  DDRD &= ~((1 << PD0) | (1 << PD1));
  PORTD |= (1 << PD0) | (1 << PD1); // enable pull-ups for SDA and SCL
  TWSR = 0;                        // TWI prescaler of 1
  TWBR = 72;                       // 100 kHz clock speed
  TWCR = (1 << TWEN);
}
bool twiDone() {
  uint32_t start = millis();
  while (!(TWCR & (1 << TWINT))) {
    if ((uint32_t)(millis() - start) > 10UL) return false;
  }
  return true;
}
uint8_t twiStatus() { return TWSR & 0xF8; }
void twiStop() { TWCR = (1 << TWINT) | (1 << TWEN) | (1 << TWSTO); }
bool twiStartAddress(uint8_t address) {
  TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
  if (!twiDone()) return false;
  if (twiStatus() != 0x08 && twiStatus() != 0x10) return false;
  TWDR = address;
  TWCR = (1 << TWINT) | (1 << TWEN);
  if (!twiDone()) return false;
  return (address & 1) ? twiStatus() == 0x40 : twiStatus() == 0x18;
}
bool twiWrite(uint8_t data) {
  TWDR = data;
  TWCR = (1 << TWINT) | (1 << TWEN);
  return twiDone() && twiStatus() == 0x28;
}
bool twiRead(uint8_t &data, bool acknowledge) {
  TWCR = (1 << TWINT) | (1 << TWEN) | (acknowledge ? (1 << TWEA) : 0);
  if (!twiDone()) return false;
  if (twiStatus() != (acknowledge ? 0x50 : 0x58)) return false;
  data = TWDR;
  return true;
}
uint8_t fromBCD(uint8_t b) { return (uint8_t)(((b >> 4) * 10) + (b & 0x0F)); }
uint8_t toBCD(uint8_t x) { return (uint8_t)(((x / 10) << 4) | (x % 10)); }
bool rtcRawTime(uint8_t &ss, uint8_t &mm, uint8_t &hh) {
  bool ok = twiStartAddress(0xD0) && twiWrite(0x00) &&
            twiStartAddress(0xD1) &&
            twiRead(ss, true) && twiRead(mm, true) && twiRead(hh, false);
  twiStop();
  return ok;
}
bool rtcSetCompileTime() {
  // Only set the time if the RTC has stopped.
  const char *t = __TIME__; // time the sketch was compiled
  uint8_t h = (uint8_t)((t[0]-'0')*10 + (t[1]-'0'));
  uint8_t m = (uint8_t)((t[3]-'0')*10 + (t[4]-'0'));
  uint8_t s = (uint8_t)((t[6]-'0')*10 + (t[7]-'0'));
  bool ok = twiStartAddress(0xD0) && twiWrite(0) &&
            twiWrite(toBCD(s)) && twiWrite(toBCD(m)) && twiWrite(toBCD(h));
  twiStop();
  return ok;
}
bool rtcGetHMS(uint8_t &h, uint8_t &m, uint8_t &s) {
  uint8_t rawS, rawM, rawH;
  if (!rtcRawTime(rawS, rawM, rawH) || (rawS & 0x80)) return false;
  s = fromBCD(rawS & 0x7F);
  m = fromBCD(rawM & 0x7F);
  if (rawH & 0x40) { // handle 12-hour time if the RTC is using it
    h = fromBCD(rawH & 0x1F);
    if (h == 12) h = 0;
    if (rawH & 0x20) h += 12;
  } else {
    h = fromBCD(rawH & 0x3F);
  }
  return s <= 59 && m <= 59 && h <= 23;
}
void printTimestamp() {
  uint8_t h, m, s;
  if (!rtcReady || !rtcGetHMS(h, m, s)) {
    uartText("[RTC UNAVAILABLE] - ");
    return;
  }
  if (h < 10) uartPut('0');
  uartUnsigned(h);
  uartPut(':');
  if (m < 10) uartPut('0');
  uartUnsigned(m);
  uartPut(':');
  if (s < 10) uartPut('0');
  uartUnsigned(s);
  uartText(" - ");
}
void logEvent(const char *event) {
  printTimestamp(); uartText(event); uartNewline();
}

// Control the LCD through the Arduino pins instead of a library.
// LCD pins: RS=PC0, E=PC2, D4=PC4, D5=PC6, D6=PA7, D7=PA5
void lcdWriteNibble(uint8_t nibble) {
  uint8_t c = PORTC & ~((1 << PC4) | (1 << PC6));
  uint8_t a = PORTA & ~((1 << PA7) | (1 << PA5));
  if (nibble & 1) c |= (1 << PC4);
  if (nibble & 2) c |= (1 << PC6);
  if (nibble & 4) a |= (1 << PA7);
  if (nibble & 8) a |= (1 << PA5);
  PORTC = c;
  PORTA = a;
  PORTC |= (1 << PC2);
  waitMicroseconds16(2);
  PORTC &= ~(1 << PC2);
  waitMicroseconds16(55);
}
void lcdByte(uint8_t value, bool data) {
  if (data) PORTC |= (1 << PC0);
  else PORTC &= ~(1 << PC0);
  lcdWriteNibble(value >> 4);
  lcdWriteNibble(value & 0x0F);
}
void lcdCommand(uint8_t value) {
  lcdByte(value, false);
  if (value == 0x01 || value == 0x02) waitMicroseconds16(2000);
}
void lcdCharacter(char c) { lcdByte((uint8_t)c, true); }
void lcdBegin() {
  DDRC |= (1 << PC0) | (1 << PC2) | (1 << PC4) | (1 << PC6);
  DDRA |= (1 << PA7) | (1 << PA5);
  PORTC &= ~((1 << PC0) | (1 << PC2) | (1 << PC4) | (1 << PC6));
  PORTA &= ~((1 << PA7) | (1 << PA5));
  waitMicroseconds16(20000);
  waitMicroseconds16(20000);
  lcdWriteNibble(0x03); waitMicroseconds16(5000);
  lcdWriteNibble(0x03); waitMicroseconds16(200);
  lcdWriteNibble(0x03); waitMicroseconds16(200);
  lcdWriteNibble(0x02); // use 4-bit mode
  lcdCommand(0x28); // 4-bit display with two rows
  lcdCommand(0x0C); // turn on the display
  lcdCommand(0x06); // move forward after each character
  lcdCommand(0x01); // clear the display
}
void lcdLine(uint8_t row, const char *s) {
  lcdCommand(row ? 0xC0 : 0x80);
  uint8_t col = 0;
  while (*s && col < 16) { lcdCharacter(*s++); col++; }
  while (col++ < 16) lcdCharacter(' ');
}
void updateLCD() {
  char upper[17];
  char lower[17];
  if (currentState == OFF_STATE) {
    lcdLine(0, "System OFF");
    lcdLine(1, "Press ON");
    return;
  }
  if (currentState == ERROR_STATE) {
    if (currentFault == LOW_WATER) {
      lcdLine(0, "ERROR: LOW WATER");
      snprintf(lower, sizeof(lower), "Water ADC: %u", (unsigned)waterADC);
      lcdLine(1, lower);
    } else if (currentFault == WATER_SIGNAL_FAULT) {
      lcdLine(0, "ERROR: WATER");
      lcdLine(1, "Check sensor");
    } else {
      lcdLine(0, "ERROR: DHT11");
      lcdLine(1, "Check + RESET");
    }
    return;
  }
  const char *stateName = currentState == ACTIVE_STATE ? "ACTIVE" : "IDLE";
  if (!haveDhtReading) {
    snprintf(upper, sizeof(upper), "%s T:--C", stateName);
  } else {
    int roundedC = temperatureTenths >= 0 ?
      (temperatureTenths + 5) / 10 : (temperatureTenths - 5) / 10;
    snprintf(upper, sizeof(upper), "%s T:%dC", stateName, roundedC);
  }
  if (!haveWaterReading || !haveDhtReading) {
    if (!haveWaterReading) snprintf(lower, sizeof(lower), "W:--- H:--%%");
    else snprintf(lower, sizeof(lower), "W:%u H:--%%", (unsigned)waterADC);
  } else {
    unsigned hRound = (unsigned)((humidityTenths + 5U) / 10U);
    snprintf(lower, sizeof(lower), "W:%u H:%u%%", (unsigned)waterADC, hRound);
  }
  lcdLine(0, upper);
  lcdLine(1, lower);
}

// Read the water sensor and DHT11.
void adcBegin() {
  ADMUX = (1 << REFS0); // use A0 as the analog input
  ADCSRB &= ~(1 << MUX5);
  ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
  DIDR0 |= (1 << ADC0D);
}
uint16_t adcWater() {
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC)) { }
  return ADC;
}
void dhtReleaseLine() {
  DDRH &= ~(1 << PH4); // let the sensor control this line
  PORTH |= (1 << PH4); // enable the pull-up resistor
}
void dhtDriveLow() {
  PORTH &= ~(1 << PH4);
  DDRH |= (1 << PH4);
}
bool dhtRead(int16_t &tempTenths, uint16_t &humTenths) {
  uint8_t b[5] = {0, 0, 0, 0, 0};
  dhtDriveLow();
  waitMicroseconds16(20000); // start the DHT11 reading
  dhtReleaseLine();
  waitMicroseconds16(30);
  // The DHT11 responds first, then sends 40 bits of data.
  if (!waitDhtLevel(false, 120) ||
      !waitDhtLevel(true, 120) ||
      !waitDhtLevel(false, 120)) return false;
  for (uint8_t bit = 0; bit < 40; ++bit) {
    if (!waitDhtLevel(true, 100)) return false; // wait for the start of the bit
    uint16_t rise = TCNT1;
    if (!waitDhtLevel(false, 120)) return false;
    uint16_t highTicks = (uint16_t)(TCNT1 - rise);
    b[bit / 8] = (uint8_t)((b[bit / 8] << 1) | (highTicks > 100U ? 1U : 0U));
  }
  if ((uint8_t)(b[0] + b[1] + b[2] + b[3]) != b[4]) return false;
  uint16_t h = (uint16_t)b[0] * 10U + b[1];
  int16_t t = (int16_t)(b[2] & 0x7F) * 10 + b[3];
  if (b[2] & 0x80) t = -t;
  if (h > 1000U || t < -100 || t > 600) return false;
  humTenths = h;
  tempTenths = t;
  return true;
}

// Control the fan, LEDs, and operating state.
void setMotor(bool run) {
  PORTH &= ~(1 << PH3);  // turn the fan off before changing direction
  PORTA &= ~((1 << PA2) | (1 << PA3));
  if (run) {
    PORTA |= (1 << PA2); // set the motor direction
    PORTH |= (1 << PH3);
  }
  motorRunning = run;
}
void showStateLED() {
  PORTL &= 0x0F; // turn off all four LEDs first
  if (currentState == OFF_STATE) PORTL |= (1 << PL7);
  else if (currentState == IDLE_STATE) PORTL |= (1 << PL6);
  else if (currentState == ACTIVE_STATE) PORTL |= (1 << PL5);
  else PORTL |= (1 << PL4);
}
void changeState(State next, bool force = false) {
  if (currentState == next && !force) return;
  bool wasRunning = motorRunning;
  if (next != ACTIVE_STATE) setMotor(false); // turn off the fan before updating the display
  currentState = next;
  if (next != ERROR_STATE) currentFault = NO_FAULT;
  showStateLED();
  if (next == ACTIVE_STATE) setMotor(true);

  EIMSK &= ~(1 << INT4);
  cli(); onInterrupt = false; sei();
  onPending = false;

  uint32_t now = millis();
  lastWaterRead = now;
  lastDhtRead = now;
  lastLCDUpdate = now;
  lastMinuteReport = now;
  if (next == OFF_STATE) {
    failedDhtReads = 0;
    haveDhtReading = false;
    haveWaterReading = false;
  }

  if (next == OFF_STATE) logEvent("State: OFF");
  else if (next == IDLE_STATE) logEvent("State: IDLE");
  else if (next == ACTIVE_STATE) logEvent("State: ACTIVE");
  else logEvent("State: ERROR (RESET required)");
  if (motorRunning != wasRunning)
    logEvent(motorRunning ? "Fan ON" : "Fan OFF");
  updateLCD();
}
void enterError(Fault fault) {
  if (currentState == ERROR_STATE) return;
  currentFault = fault;
  changeState(ERROR_STATE); // entering ERROR also turns the fan off
  if (fault == LOW_WATER) logEvent("ERROR: water level below ADC 70");
  else if (fault == WATER_SIGNAL_FAULT) logEvent("ERROR: water ADC out of range");
  else logEvent("ERROR: DHT11 invalid / not responding");
}

// Read the buttons and handle the ON interrupt.
ISR(INT4_vect) {
  onInterrupt = true;
  EIMSK &= ~(1 << INT4); // turn off this interrupt until the button is ready again
}
bool justPressed(Button &b, bool rawPressed, uint32_t now) {
  if (rawPressed != b.lastRaw) {
    b.lastRaw = rawPressed;
    b.changedAt = now;
  }
  if ((uint32_t)(now - b.changedAt) >= DEBOUNCE_MS && rawPressed != b.stable) {
    b.stable = rawPressed;
    return b.stable;
  }
  return false;
}
void clearOnRequest() {
  EIMSK &= ~(1 << INT4);
  cli(); onInterrupt = false; sei();
  onPending = false;
}

void setup() {
  // Start with the fan turned off.
  PORTH &= ~(1 << PH3);
  PORTA &= ~((1 << PA2) | (1 << PA3));
  DDRH |= (1 << PH3);
  DDRA |= (1 << PA2) | (1 << PA3);
  setMotor(false);

  // Set the four LED pins as outputs.
  PORTL &= 0x0F;
  DDRL |= 0xF0;

  // ON button on D2 uses INT4 and reads LOW when pressed.
  DDRE &= ~(1 << PE4);
  PORTE |= (1 << PE4);
  // OFF is D22 and RESET is D23. Both read LOW when pressed.
  DDRA &= ~((1 << PA0) | (1 << PA1));
  PORTA |= (1 << PA0) | (1 << PA1);

  EICRB = (EICRB & ~((1 << ISC40) | (1 << ISC41))) | (1 << ISC41);
  EIMSK &= ~(1 << INT4);
  EIFR = (1 << INTF4);

  timer1Begin();
  uartBegin();
  adcBegin();
  dhtReleaseLine();
  lcdBegin();
  twiBegin();

  uint8_t s, m, h;
  rtcReady = rtcRawTime(s, m, h);
  if (rtcReady && (s & 0x80)) {
    rtcReady = rtcSetCompileTime();
    if (rtcReady) uartText("DS1307 restarted using sketch compile time\r\n");
  }
  if (!rtcReady) uartText("WARNING: DS1307 not communicating\r\n");

  offButton.lastRaw = offButton.stable = !(PINA & (1 << PA0));
  resetButton.lastRaw = resetButton.stable = !(PINA & (1 << PA1));
  uint32_t now = millis();
  offButton.changedAt = resetButton.changedAt = now;
  lastWaterRead = lastDhtRead = lastLCDUpdate = lastMinuteReport = now;

  currentState = OFF_STATE;
  currentFault = NO_FAULT;
  showStateLED();
  updateLCD();
  sei();
  logEvent("State: OFF (fan OFF)");
  if (offButton.stable || resetButton.stable)
    logEvent("WARNING: OFF or RESET button reads pressed");
}

void loop() {
  uint32_t now = millis();
  bool offPress = justPressed(offButton, !(PINA & (1 << PA0)), now);
  bool resetPress = justPressed(resetButton, !(PINA & (1 << PA1)), now);

  // The OFF button takes priority, even if it is held down.
  if (offPress || offButton.stable || !(PINA & (1 << PA0))) {
    if (currentState != OFF_STATE) changeState(OFF_STATE);
    clearOnRequest();
    return;
  }
  if (resetPress) {
    // RESET clears the error and returns the system to IDLE.
    failedDhtReads = 0;
    currentFault = NO_FAULT;
    haveDhtReading = false;
    haveWaterReading = false;
    temperatureTenths = 0;
    humidityTenths = 0;
    waterADC = 0;
    changeState(IDLE_STATE, true);
    return;
  }

  bool event;
  cli(); event = onInterrupt; onInterrupt = false; sei();
  if (event && currentState == OFF_STATE) {
    onPending = true;
    onStarted = now;
  }
  if (onPending && (uint32_t)(now - onStarted) >= DEBOUNCE_MS) {
    onPending = false;
    if (currentState == OFF_STATE && !(PINE & (1 << PE4)))
      changeState(IDLE_STATE);
  }
  if (currentState == OFF_STATE && !onPending && (PINE & (1 << PE4))) {
    if (!(EIMSK & (1 << INT4))) {
      EIFR = (1 << INTF4);
      EIMSK |= (1 << INT4);
    }
  }

  // Only check the sensors in IDLE and ACTIVE.
  if (currentState != IDLE_STATE && currentState != ACTIVE_STATE) return;

  // Check the water level every half second.
  if ((uint32_t)(now - lastWaterRead) >= WATER_PERIOD_MS) {
    lastWaterRead = now;
    waterADC = adcWater();
    haveWaterReading = true;
    printTimestamp();
    uartText("Water ADC: "); uartUnsigned(waterADC); uartNewline();
    if (waterADC < WATER_LOW_ADC) { enterError(LOW_WATER); return; }
    if (waterADC >= WATER_IMPLAUSIBLE_ADC) {
      enterError(WATER_SIGNAL_FAULT); return;
    }
  }

  if ((uint32_t)(now - lastDhtRead) >= DHT_PERIOD_MS) {
    lastDhtRead = now;
    int16_t t;
    uint16_t h;
    if (!dhtRead(t, h)) {
      if (failedDhtReads < 255) ++failedDhtReads;
      logEvent("WARNING: DHT11 read failed");
      if (failedDhtReads >= 3) enterError(DHT_FAULT);
      return;
    }
    failedDhtReads = 0;
    temperatureTenths = t;
    humidityTenths = h;
    haveDhtReading = true;
    printTimestamp();
    uartText("Temp: "); uartTenths(t);
    uartText(" C | Humidity: "); uartTenths((int16_t)h);
    uartText(" %"); uartNewline();

    if (currentState == IDLE_STATE && t > ACTIVE_ON_TENTHS) {
      if (haveWaterReading && waterADC >= WATER_LOW_ADC &&
          waterADC < WATER_IMPLAUSIBLE_ADC) {
        changeState(ACTIVE_STATE);
      }
    } else if (currentState == ACTIVE_STATE && t < ACTIVE_OFF_TENTHS) {
      changeState(IDLE_STATE);
    }
  }

  // Update the LCD regularly and record a one-minute refresh.
  // millis() lets the other parts of the code keep running.
  now = millis();
  if ((uint32_t)(now - lastLCDUpdate) >= LCD_PERIOD_MS) {
    lastLCDUpdate = now;
    updateLCD();
  }
  if ((uint32_t)(now - lastMinuteReport) >= MINUTE_PERIOD_MS) {
    lastMinuteReport = now;
    updateLCD();
    logEvent("1-minute sensor display refresh");
  }
}
