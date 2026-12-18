#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1
#define SCREEN_ADDRESS 0x3C  // Default I2C address (try 0x3D if blank)

// Default ESP32 I2C Pins
#define I2C_SDA 21
#define I2C_SCL 22

Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

void setup() {
  Serial.begin(115200);
  Wire.begin(I2C_SDA, I2C_SCL);

  if (!display.begin(SCREEN_ADDRESS, true)) {
    Serial.println(F("SH1106 allocation failed"));
    for (;;);
  }
}

void loop() {
  // 1. Happy Option 3: Heart Beat
  happy_HeartBeat(3000);
  blinkTransition();

  // 2. Sad Option 1: Falling Teardrop
  sad_Teardrop(3000);
  blinkTransition();

  // 3. Angry Option 3: Steam Puff
  angry_SteamPuff(3000);
  blinkTransition();

  // 4. Sleepy Option 1: Floating Zzz
  sleepy_FloatingZzz(3000);
  blinkTransition();

  // 5. Surprised Option 3: Shock Shake
  surprised_ShockShake(3000);
  blinkTransition();

  // 6. Blushed Option 3: Flutter Blush
  blushed_FlutterBlush(3000);
  blinkTransition();
}

// ==========================================
// SMOOTH BLINK TRANSITION
// ==========================================
void blinkTransition() {
  display.clearDisplay();
  display.fillRoundRect(20, 26, 36, 12, 4, SH110X_WHITE);
  display.fillRoundRect(72, 26, 36, 12, 4, SH110X_WHITE);
  display.display();
  delay(45);

  display.clearDisplay();
  display.fillRoundRect(20, 31, 36, 3, 1, SH110X_WHITE);
  display.fillRoundRect(72, 31, 36, 3, 1, SH110X_WHITE);
  display.display();
  delay(65);
}

// ==========================================
// 1. HAPPY (Option 3): Square eyes with pulsing inner hearts
// ==========================================
void happy_HeartBeat(unsigned long duration) {
  unsigned long start = millis();
  while (millis() - start < duration) {
    unsigned long el = millis() - start;
    int beat = ((el / 350) % 2 == 0) ? 1 : 0; // Heartbeat pulse

    display.clearDisplay();
    display.fillRoundRect(20, 14, 36, 36, 7, SH110X_WHITE);
    display.fillRoundRect(72, 14, 36, 36, 7, SH110X_WHITE);

    int centers[2] = {38, 90};
    for (int i = 0; i < 2; i++) {
      int cx = centers[i];
      int r = 4 + beat;
      display.fillCircle(cx - r, 29, r, SH110X_BLACK);
      display.fillCircle(cx + r, 29, r, SH110X_BLACK);
      display.fillTriangle(cx - (r * 2), 30, cx + (r * 2), 30, cx, 39 + beat, SH110X_BLACK);
    }
    display.display();
    delay(25);
  }
}

// ==========================================
// 2. SAD (Option 1): Drooping eyelids with falling teardrop
// ==========================================
void sad_Teardrop(unsigned long duration) {
  unsigned long start = millis();
  while (millis() - start < duration) {
    unsigned long el = millis() - start;
    int eyeY = 15 + ((el > 800 && el < 2400) ? 3 : 0);

    display.clearDisplay();
    display.fillRoundRect(20, eyeY, 36, 36, 6, SH110X_WHITE);
    display.fillRoundRect(72, eyeY, 36, 36, 6, SH110X_WHITE);
    display.fillTriangle(18, eyeY - 2, 58, eyeY - 2, 18, eyeY + 16, SH110X_BLACK);
    display.fillTriangle(70, eyeY - 2, 110, eyeY - 2, 110, eyeY + 16, SH110X_BLACK);

    int tearY = eyeY + 36 + ((el % 1500) / 100);
    if (tearY < 62) {
      display.fillCircle(28, tearY, 2, SH110X_WHITE);
      display.fillTriangle(26, tearY, 30, tearY, 28, tearY - 4, SH110X_WHITE);
    }
    display.display();
    delay(25);
  }
}

// ==========================================
// 3. ANGRY (Option 3): Pulsing brow with rising steam puffs
// ==========================================
void angry_SteamPuff(unsigned long duration) {
  unsigned long start = millis();
  while (millis() - start < duration) {
    unsigned long el = millis() - start;
    int browDrop = ((el / 400) % 2 == 0) ? 2 : 0;
    int steamY = 20 - ((el % 1000) / 60);

    display.clearDisplay();
    display.fillRoundRect(22, 16, 34, 34, 5, SH110X_WHITE);
    display.fillRoundRect(72, 16, 34, 34, 5, SH110X_WHITE);
    display.fillTriangle(20, 14, 58, 14, 58, 34 + browDrop, SH110X_BLACK);
    display.fillTriangle(70, 14, 108, 14, 70, 34 + browDrop, SH110X_BLACK);

    // Rising steam puffs on left and right edges
    if (steamY > 4) {
      display.fillCircle(8, steamY, 3, SH110X_WHITE);
      display.fillCircle(12, steamY - 4, 2, SH110X_WHITE);
      display.fillCircle(120, steamY, 3, SH110X_WHITE);
      display.fillCircle(116, steamY - 4, 2, SH110X_WHITE);
    }
    display.display();
    delay(25);
  }
}

// ==========================================
// 4. SLEEPY (Option 1): Slow breathing lids + floating Zzz
// ==========================================
void sleepy_FloatingZzz(unsigned long duration) {
  unsigned long start = millis();
  while (millis() - start < duration) {
    unsigned long el = millis() - start;
    int lidOff = sin((el / 1000.0) * 2.5) * 2;
    int zFloat = (el / 250) % 6;

    display.clearDisplay();
    display.fillRoundRect(20, 18, 36, 36, 6, SH110X_WHITE);
    display.fillRoundRect(72, 18, 36, 36, 6, SH110X_WHITE);
    display.fillRect(18, 16, 40, 24 + lidOff, SH110X_BLACK);
    display.fillRect(70, 16, 40, 24 + lidOff, SH110X_BLACK);

    display.setTextSize(1);
    display.setTextColor(SH110X_WHITE);
    display.setCursor(111, 10 - zFloat);
    display.print("Z");
    display.setCursor(119, 6 - zFloat);
    display.print("z");
    display.display();
    delay(35);
  }
}

// ==========================================
// 5. SURPRISED (Option 3): Pinpoint pupils with shock tremble
// ==========================================
void surprised_ShockShake(unsigned long duration) {
  unsigned long start = millis();
  int dir = 1;
  while (millis() - start < duration) {
    int shakeY = dir;
    dir = -dir;

    display.clearDisplay();
    display.fillRoundRect(19, 10 + shakeY, 38, 44, 8, SH110X_WHITE);
    display.fillRoundRect(71, 10 + shakeY, 38, 44, 8, SH110X_WHITE);
    // Tiny pinpoint pupils for maximum shock
    display.fillRoundRect(35, 29 + shakeY, 6, 6, 1, SH110X_BLACK);
    display.fillRoundRect(87, 29 + shakeY, 6, 6, 1, SH110X_BLACK);
    display.display();
    delay(30);
  }
}

// ==========================================
// 6. BLUSHED (Option 3): Bashful flutter + rising mini heart
// ==========================================
void blushed_FlutterBlush(unsigned long duration) {
  unsigned long start = millis();
  while (millis() - start < duration) {
    unsigned long el = millis() - start;
    int flutter = ((el / 120) % 2 == 0) ? 0 : 2;
    int heartY = 24 - ((el % 1500) / 90);

    display.clearDisplay();
    display.fillRoundRect(22, 12 + flutter, 34, 34 - flutter, 6, SH110X_WHITE);
    display.fillRoundRect(72, 12 + flutter, 34, 34 - flutter, 6, SH110X_WHITE);
    display.fillCircle(39, 52, 21, SH110X_BLACK);
    display.fillCircle(89, 52, 21, SH110X_BLACK);

    // Blush marks
    for (int i = 0; i < 3; i++) {
      int off = i * 6;
      display.drawLine(26 + off, 54, 30 + off, 48, SH110X_WHITE);
      display.drawLine(84 + off, 54, 88 + off, 48, SH110X_WHITE);
    }

    // Floating mini heart in the top center
    if (heartY > 4) {
      display.fillCircle(62, heartY, 2, SH110X_WHITE);
      display.fillCircle(66, heartY, 2, SH110X_WHITE);
      display.fillTriangle(60, heartY + 1, 68, heartY + 1, 64, heartY + 5, SH110X_WHITE);
    }
    display.display();
    delay(25);
  }
}
