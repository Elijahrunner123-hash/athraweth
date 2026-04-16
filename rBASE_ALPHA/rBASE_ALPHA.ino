/*
  rBASE v4.0.0 - LoRa Messenger
  - Ultra-fast bit-banged I2C on D6/D7 using direct port manipulation
  - Compose and transmit messages via LoRa radio
  - Scrollable sent & received message history
  - Menu navigation with arrow keys
  - Simple transmit/receive: no ACK, alert dismissed on keypress
*/
#define DEVICE_ID 2  // change per device if multiple
#include <RadioLib.h>

// ================= GLOBAL STATE =================
String newMessage = "";            // holds the latest received message
bool showingAlert = false;         // true when new message alert is visible
uint32_t txCounter = 0;            // monotonic packet id per sender
String lastSeenPacketId = "";      // suppress repeated RX of same packet id
bool sleepMode = false;            // true while low-power receive-only mode is active
volatile bool radioIrqFired = false;
unsigned long sleepLastKeyPollMs = 0;

// ================= I2C BIT-BANG (Direct Port) =================
#define SDA_PIN 11  // D6 = P1.11
#define SCL_PIN 12  // D7 = P1.12
#define I2C_DELAY_NS 10  // Adjust if needed: 0=fastest, 10=stable. 0 did not work for me

inline void sda_low() {
  NRF_P1->OUTCLR = (1UL << SDA_PIN);
  NRF_P1->PIN_CNF[SDA_PIN] =
    (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
    (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos) |
    (GPIO_PIN_CNF_PULL_Disabled << GPIO_PIN_CNF_PULL_Pos);
}

inline void sda_high() {
  NRF_P1->PIN_CNF[SDA_PIN] =
    (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
    (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
    (GPIO_PIN_CNF_PULL_Pullup << GPIO_PIN_CNF_PULL_Pos);
}

inline void scl_low() {
  NRF_P1->OUTCLR = (1UL << SCL_PIN);
  NRF_P1->PIN_CNF[SCL_PIN] =
    (GPIO_PIN_CNF_DIR_Output << GPIO_PIN_CNF_DIR_Pos) |
    (GPIO_PIN_CNF_INPUT_Disconnect << GPIO_PIN_CNF_INPUT_Pos) |
    (GPIO_PIN_CNF_PULL_Disabled << GPIO_PIN_CNF_PULL_Pos);
}

inline void scl_high() {
  NRF_P1->PIN_CNF[SCL_PIN] =
    (GPIO_PIN_CNF_DIR_Input << GPIO_PIN_CNF_DIR_Pos) |
    (GPIO_PIN_CNF_INPUT_Connect << GPIO_PIN_CNF_INPUT_Pos) |
    (GPIO_PIN_CNF_PULL_Pullup << GPIO_PIN_CNF_PULL_Pos);
}

inline bool sda_read() {
  return (NRF_P1->IN & (1UL << SDA_PIN)) != 0;
}

inline void i2c_delay() {
  #if I2C_DELAY_NS > 0
    delayMicroseconds(I2C_DELAY_NS);
  #endif
}

void i2c_init() {
  sda_high();
  scl_high();
  delayMicroseconds(10);
}

void i2c_start() {
  sda_high();
  i2c_delay();
  scl_high();
  i2c_delay();
  sda_low();
  i2c_delay();
  scl_low();
  i2c_delay();
}

void i2c_stop() {
  sda_low();
  i2c_delay();
  scl_high();
  i2c_delay();
  sda_high();
  i2c_delay();
}

bool i2c_write_byte(uint8_t data) {
  for (uint8_t i = 0; i < 8; i++) {
    if (data & 0x80) sda_high(); else sda_low();
    data <<= 1;
    i2c_delay();
    scl_high();
    i2c_delay();
    scl_low();
  }
  
  sda_high();
  i2c_delay();
  scl_high();
  i2c_delay();
  bool ack = !sda_read();
  scl_low();
  i2c_delay();
  
  return ack;
}

uint8_t i2c_read_byte(bool ack) {
  uint8_t data = 0;
  sda_high();
  
  for (uint8_t i = 0; i < 8; i++) {
    data <<= 1;
    i2c_delay();
    scl_high();
    i2c_delay();
    if (sda_read()) data |= 1;
    scl_low();
  }
  
  if (ack) sda_low(); else sda_high();
  i2c_delay();
  scl_high();
  i2c_delay();
  scl_low();
  sda_high();
  
  return data;
}

void i2c_write(uint8_t addr, uint8_t data) {
  i2c_start();
  i2c_write_byte(addr << 1);
  i2c_write_byte(data);
  i2c_stop();
}

uint8_t i2c_read(uint8_t addr) {
  i2c_start();
  i2c_write_byte((addr << 1) | 1);
  uint8_t data = i2c_read_byte(false);
  i2c_stop();
  return data;
}

// ================= LCD CONTROL =================
#define LCD_ADDR 0x27
const int LCD_COLS = 20;
const int LCD_ROWS = 4;

#define LCD_CLEARDISPLAY 0x01
#define LCD_ENTRYMODESET 0x04
#define LCD_DISPLAYCONTROL 0x08
#define LCD_FUNCTIONSET 0x20
#define LCD_SETDDRAMADDR 0x80

#define LCD_ENTRYLEFT 0x02
#define LCD_DISPLAYON 0x04
#define LCD_CURSORON 0x02
#define LCD_CURSOROFF 0x00
#define LCD_4BITMODE 0x00
#define LCD_2LINE 0x08
#define LCD_5x8DOTS 0x00

#define En 0b00000100
#define Rs 0b00000001
#define BACKLIGHT 0b00001000

uint8_t _displaycontrol;
uint8_t _displaymode;
uint8_t _backlightval = BACKLIGHT;

void lcd_write4bits(uint8_t value) {
  uint8_t data = value | _backlightval;
  i2c_write(LCD_ADDR, data);
  i2c_write(LCD_ADDR, data | En);
  i2c_write(LCD_ADDR, data);
}

void lcd_send(uint8_t value, uint8_t mode) {
  lcd_write4bits((value & 0xF0) | mode);
  lcd_write4bits(((value << 4) & 0xF0) | mode);
}

void lcd_command(uint8_t value) {
  lcd_send(value, 0);
}

void lcd_write_char(uint8_t value) {
  lcd_send(value, Rs);
}

void lcd_init() {
  delay(50);
  i2c_write(LCD_ADDR, BACKLIGHT);
  delay(10);
  
  lcd_write4bits(0x03 << 4);
  delay(5);
  lcd_write4bits(0x03 << 4);
  delay(5);
  lcd_write4bits(0x03 << 4);
  delayMicroseconds(200);
  lcd_write4bits(0x02 << 4);
  
  lcd_command(LCD_FUNCTIONSET | LCD_4BITMODE | LCD_2LINE | LCD_5x8DOTS);
  _displaycontrol = LCD_DISPLAYON | LCD_CURSOROFF;
  lcd_command(LCD_DISPLAYCONTROL | _displaycontrol);
  lcd_command(LCD_CLEARDISPLAY);
  delay(2);
  _displaymode = LCD_ENTRYLEFT;
  lcd_command(LCD_ENTRYMODESET | _displaymode);
}

void lcd_clear() {
  lcd_command(LCD_CLEARDISPLAY);
  delay(2);
}

void lcd_setCursor(uint8_t col, uint8_t row) {
  int row_offsets[] = {0x00, 0x40, 0x14, 0x54};
  lcd_command(LCD_SETDDRAMADDR | (col + row_offsets[row]));
}

void lcd_print(const char* str) {
  while (*str) {
    lcd_write_char(*str++);
  }
}

void lcd_cursor() {
  _displaycontrol |= LCD_CURSORON;
  lcd_command(LCD_DISPLAYCONTROL | _displaycontrol);
}

void lcd_noCursor() {
  _displaycontrol &= ~LCD_CURSORON;
  lcd_command(LCD_DISPLAYCONTROL | _displaycontrol);
}

void lcd_displayOff() {
  _displaycontrol &= ~LCD_DISPLAYON;
  lcd_command(LCD_DISPLAYCONTROL | _displaycontrol);
}

void lcd_displayOn() {
  _displaycontrol |= LCD_DISPLAYON;
  lcd_command(LCD_DISPLAYCONTROL | _displaycontrol);
}

// ================= KEYBOARD =================
#define KB_ADDR 0x5F
#define KEY_LEFT 0xB4
#define KEY_UP 0xB5
#define KEY_DOWN 0xB6
#define KEY_RIGHT 0xB7
#define KEY_ENTER 0x0D
#define KEY_BACKSPACE 0x08
const unsigned long SLEEP_KEY_POLL_MS = 75;

// ================= APP STATE =================
enum Screen {
  SCREEN_MENU,
  SCREEN_COMPOSE,
  SCREEN_SENT_POPUP,
  SCREEN_SENT_HISTORY,
  SCREEN_RECV_HISTORY,
  SCREEN_NEW_MESSAGE,
  SCREEN_ABOUT
};

Screen currentScreen = SCREEN_MENU;

const char* menuItems[4] = {"Compose", "Sent Messages", "Received Messages", "About"};
int menuIndex = 0;

String currentMessage = "";
int cursorPos = 0;

String sentHistory[5];
String recvHistory[5];
int sentCount = 0, recvCount = 0;
int sentScroll = 0, recvScroll = 0;

unsigned long popupStart = 0;

// ================= RADIO =================
#define NSS_PIN D4
#define DIO1_PIN D1
#define RST_PIN D2
#define BUSY_PIN D3

Module mod(NSS_PIN, DIO1_PIN, RST_PIN, BUSY_PIN);
SX1262 radio(&mod);

// ================= DRAW FUNCTIONS =================
void drawMenu() {
  lcd_clear();
  lcd_noCursor();
  lcd_setCursor(0, 0);
  lcd_print("Select Mode");

  int menuWindowStart = 0;
  if (menuIndex > 2) menuWindowStart = menuIndex - 2;

  for (int i = 0; i < 3; i++) {
    int itemIndex = menuWindowStart + i;
    lcd_setCursor(0, i + 1);
    if (itemIndex < 4) {
      lcd_print(itemIndex == menuIndex ? "> " : "  ");
      lcd_print(menuItems[itemIndex]);
    } else {
      lcd_print("                    ");
    }
  }
}

void drawCompose() {
  lcd_clear();
  lcd_setCursor(0, 0);
  lcd_print("Compose Message");
  
  lcd_setCursor(0, 1);
  String line1 = currentMessage.substring(0, min(LCD_COLS, (int)currentMessage.length()));
  lcd_print(line1.c_str());
  
  lcd_setCursor(0, 2);
  if (currentMessage.length() > LCD_COLS) {
    String line2 = currentMessage.substring(LCD_COLS, min(2 * LCD_COLS, (int)currentMessage.length()));
    lcd_print(line2.c_str());
  }
  
  lcd_setCursor(cursorPos < LCD_COLS ? cursorPos : cursorPos - LCD_COLS,
                cursorPos < LCD_COLS ? 1 : 2);
  lcd_cursor();
}

void drawSentPopup() {
  lcd_clear();
  lcd_noCursor();
  lcd_setCursor(7, 1);
  lcd_print("Sent!");
}

void drawAboutScreen() {
  lcd_clear();
  lcd_noCursor();
  lcd_setCursor(0, 0);
  lcd_print("rBASE v4.0.1");
  lcd_setCursor(0, 1);
  lcd_print("Elijah Seed");
  lcd_setCursor(0, 2);
  lcd_print("02/12/26");
  lcd_setCursor(0, 3);
  lcd_print("ID:athraweth2");
}

String stripID(const String &msg) {
  int firstColon = msg.indexOf(':');
  if (firstColon == -1) return msg;

  // New format: device_id:counter:payload
  int secondColon = msg.indexOf(':', firstColon + 1);
  if (secondColon != -1) return msg.substring(secondColon + 1);

  // Backward-compatible format: device_id:payload
  return msg.substring(firstColon + 1);
}

String packetID(const String &msg) {
  int firstColon = msg.indexOf(':');
  if (firstColon == -1) return "";
  int secondColon = msg.indexOf(':', firstColon + 1);
  if (secondColon == -1) return "";
  return msg.substring(0, secondColon);
}

String senderPrefix(const String &msg) {
  int colonIndex = msg.indexOf(':');
  if (colonIndex == -1) return msg;
  return msg.substring(0, colonIndex);
}

bool isOwnMessage(const String &msg) {
  return senderPrefix(msg) == String(DEVICE_ID);
}

String fallbackPacketKey(const String &msg) {
  // Older packets without counter still get duplicate suppression.
  return String("legacy:") + msg;
}

String packetKey(const String &msg) {
  String id = packetID(msg);
  if (id.length() > 0) return id;
  return fallbackPacketKey(msg);
}

bool isDuplicatePacket(const String &msg) {
  String key = packetKey(msg);
  return key.length() > 0 && key == lastSeenPacketId;
}

void markPacketSeen(const String &msg) {
  lastSeenPacketId = packetKey(msg);
}

void drawNewMessageScreen() {
  lcd_clear();
  lcd_noCursor();

  lcd_setCursor((LCD_COLS - 12) / 2, 0);
  lcd_print("NEW MESSAGE:");

  String displayMsg = stripID(newMessage);

  lcd_setCursor(0, 1);
  String line1 = displayMsg.substring(0, min(LCD_COLS, (int)displayMsg.length()));
  while (line1.length() < LCD_COLS) line1 += ' ';
  lcd_print(line1.c_str());

  lcd_setCursor(0, 2);
  String line2 = "";
  if (displayMsg.length() > LCD_COLS)
    line2 = displayMsg.substring(LCD_COLS, min(2*LCD_COLS, (int)displayMsg.length()));
  while (line2.length() < LCD_COLS) line2 += ' ';
  lcd_print(line2.c_str());
}

void drawHistoryScreen(const char* title, String history[], int count, int scroll) {
  lcd_clear();
  lcd_noCursor();

  lcd_setCursor(0, 0);
  lcd_print(title);

  int lcdRow = 1;
  int msgIndex = count - 1 - scroll;

  while (lcdRow < LCD_ROWS && msgIndex >= 0) {
    String msg = history[msgIndex % 5];
    String displayMsg = stripID(msg);

    lcd_setCursor(0, lcdRow++);
    lcd_print(displayMsg.substring(0, LCD_COLS).c_str());

    if (lcdRow >= LCD_ROWS) break;
    if (displayMsg.length() > LCD_COLS) {
      lcd_setCursor(0, lcdRow++);
      lcd_print(displayMsg.substring(LCD_COLS, min(2*LCD_COLS, displayMsg.length())).c_str());
      if (lcdRow >= LCD_ROWS) break;
    }

    if (lcdRow < LCD_ROWS) lcdRow++;
    msgIndex--;
  }
}

void drawSentHistory() { drawHistoryScreen("Sent History", sentHistory, sentCount, sentScroll); }
void drawRecvHistory() { drawHistoryScreen("Recv History", recvHistory, recvCount, recvScroll); }

void onRadioDio1Rise() {
  radioIrqFired = true;
}

void enterSleepMode() {
  sleepMode = true;
  radioIrqFired = false;
  sleepLastKeyPollMs = millis();

  lcd_noCursor();
  lcd_clear();
  lcd_setCursor(3, 1);
  lcd_print("Sleep Mode");
  lcd_setCursor(0, 2);
  lcd_print("Waiting for RX...");
  delay(200);

  lcd_displayOff();
  _backlightval = 0;
  i2c_write(LCD_ADDR, 0x00);

  int16_t state = radio.startReceive();
  if (state != RADIOLIB_ERR_NONE) {
    Serial.print("RX start failed: "); Serial.println(state);
  }
}

void exitSleepMode() {
  sleepMode = false;
  _backlightval = BACKLIGHT;
  i2c_write(LCD_ADDR, _backlightval);
  lcd_displayOn();
}

bool handleIncomingRadio() {
  if (digitalRead(DIO1_PIN) != HIGH) return false;

  String msg = "";
  int16_t state = radio.readData(msg);

  if (state == RADIOLIB_ERR_NONE) {
    Serial.print("RX: "); Serial.println(msg);

    // Ignore own messages
    if (isOwnMessage(msg)) {
    }
    // Suppress repeated handling of the same packet ID.
    else if (isDuplicatePacket(msg)) {
    }
    // Handle new incoming message
    else if (msg.length() > 0) {
      markPacketSeen(msg);
      recvHistory[recvCount % 5] = msg;
      recvCount++;

      newMessage = msg;
      showingAlert = true;

      currentScreen = SCREEN_NEW_MESSAGE;
      drawNewMessageScreen();
      return true;
    }
  } else {
    Serial.print("RX error: "); Serial.println(state);
  }

  // Force mode transition before re-arming RX so the next packet is not missed.
  radio.standby();
  delay(2);
  state = radio.startReceive();
  if (state != RADIOLIB_ERR_NONE) {
    Serial.print("RX rearm failed: "); Serial.println(state);
  }

  return false;
}

// ================= KEY MAPPING =================
char mapKey(byte k) {
  return (k >= 32 && k <= 126) ? (char)k : 0;
}

// ================= INPUT HANDLER =================
void handleKey(byte k) {
  // If showing new message alert, any key dismisses it
  if (currentScreen == SCREEN_NEW_MESSAGE) {
    showingAlert = false;
    currentScreen = SCREEN_MENU;
    drawMenu();
    return;
  }
  
  if (currentScreen == SCREEN_MENU) {
    if (k == KEY_UP && menuIndex > 0) menuIndex--;
    if (k == KEY_DOWN && menuIndex < 3) menuIndex++;
    if (k == KEY_LEFT) {
      enterSleepMode();
      return;
    }
    if (k == KEY_RIGHT || k == KEY_ENTER) {
      if (menuIndex == 0) { currentScreen = SCREEN_COMPOSE; drawCompose(); return; }
      if (menuIndex == 1) { currentScreen = SCREEN_SENT_HISTORY; drawSentHistory(); return; }
      if (menuIndex == 2) { currentScreen = SCREEN_RECV_HISTORY; drawRecvHistory(); return; }
      if (menuIndex == 3) { currentScreen = SCREEN_ABOUT; drawAboutScreen(); return; }
    }
    drawMenu();
    return;
  }
  
  if (currentScreen == SCREEN_COMPOSE) {
    if (k == KEY_LEFT) { currentScreen = SCREEN_MENU; drawMenu(); return; }
    if (k == KEY_BACKSPACE && cursorPos > 0) { currentMessage.remove(cursorPos - 1, 1); cursorPos--; drawCompose(); return; }
    
    if (k == KEY_ENTER && currentMessage.length() > 0) {
      uint32_t nextCounter = txCounter + 1;
      String msgWithID = String(DEVICE_ID) + ":" + String(nextCounter) + ":" + currentMessage;

      // Transmit
      Serial.print("TX: "); Serial.println(msgWithID);
      radio.standby();
      delay(5);
      
      int16_t state = radio.transmit(msgWithID.c_str());
      
      if (state == RADIOLIB_ERR_NONE) {
        txCounter = nextCounter;
        Serial.println("TX complete");
        radio.standby();
        delay(5);
        state = radio.startReceive();
        if (state != RADIOLIB_ERR_NONE) {
          Serial.print("RX rearm failed: "); Serial.println(state);
        }

        // Store in sent history only after TX starts
        sentHistory[sentCount % 5] = msgWithID;
        sentCount++;

        currentMessage = "";
        cursorPos = 0;
        popupStart = millis();
        currentScreen = SCREEN_SENT_POPUP;
        drawSentPopup();
        return;
      } else {
        Serial.print("TX start failed: "); Serial.println(state);
        // Always return to RX after a failed send attempt.
        state = radio.startReceive();
        if (state != RADIOLIB_ERR_NONE) {
          Serial.print("RX rearm failed: "); Serial.println(state);
        }
        drawCompose();
        return;
      }
    }
    
    char c = mapKey(k);
    if (c && currentMessage.length() < 2 * LCD_COLS) {
      currentMessage = currentMessage.substring(0, cursorPos) + c + currentMessage.substring(cursorPos);
      cursorPos++;
      drawCompose();
    }
  }
  
  if (currentScreen == SCREEN_SENT_HISTORY) {
    if (k == KEY_LEFT) { currentScreen = SCREEN_MENU; drawMenu(); return; }
    if (k == KEY_UP && sentScroll > 0) sentScroll--;
    if (k == KEY_DOWN && sentScroll < sentCount - 1) sentScroll++;
    drawSentHistory();
    return;
  }
  
  if (currentScreen == SCREEN_RECV_HISTORY) {
    if (k == KEY_LEFT) { currentScreen = SCREEN_MENU; drawMenu(); return; }
    if (k == KEY_UP && recvScroll > 0) recvScroll--;
    if (k == KEY_DOWN && recvScroll < recvCount - 1) recvScroll++;
    drawRecvHistory();
    return;
  }

  if (currentScreen == SCREEN_ABOUT) {
    if (k == KEY_LEFT || k == KEY_ENTER) {
      currentScreen = SCREEN_MENU;
      drawMenu();
      return;
    }
  }
}

// ================= SETUP =================
void setup() {
  i2c_init();
  lcd_init();
  lcd_clear();
  drawMenu();
  pinMode(DIO1_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(DIO1_PIN), onRadioDio1Rise, RISING);
  
  Serial.begin(115200);
  delay(500);
  
  Serial.println("Init radio...");
  int16_t state = radio.begin(433.0);
  if (state == RADIOLIB_ERR_NONE) {
    Serial.println("Radio OK");
  } else {
    Serial.print("Radio FAIL: "); Serial.println(state);
  }

  // Start listening
  state = radio.startReceive();
  if (state != RADIOLIB_ERR_NONE) {
    Serial.print("RX start failed: "); Serial.println(state);
  }
}

// ================= LOOP =================
void loop() {
  if (sleepMode) {
    if (radioIrqFired || digitalRead(DIO1_PIN) == HIGH) {
      radioIrqFired = false;
      bool wake = handleIncomingRadio();
      if (wake) {
        exitSleepMode();
      }
    } else if (millis() - sleepLastKeyPollMs >= SLEEP_KEY_POLL_MS) {
      sleepLastKeyPollMs = millis();
      byte key = i2c_read(KB_ADDR);
      if (key != 0) {
        exitSleepMode();
        currentScreen = SCREEN_MENU;
        drawMenu();
        delay(60);
      }
    } else {
      __WFI();
    }
    return;
  }

  // Auto-dismiss sent popup after 1 second
  if (currentScreen == SCREEN_SENT_POPUP && millis() - popupStart > 1000) {
    currentScreen = SCREEN_MENU;
    drawMenu();
  }

  // Handle keyboard input
  byte key = i2c_read(KB_ADDR);
  if (key != 0) { handleKey(key); delay(60); }

  handleIncomingRadio();
}
