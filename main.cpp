/**
 * @file main.cpp
 * @brief Tremor Monitor Application for T-Wristband (ESP32)
 * @details This application uses an MPU9250 accelerometer to detect Parkinson's 
 * tremors using both streak-based deviation and FFT analysis. It includes 
 * battery logging to NVS and power management features.
 */

#include <pcf8563.h>
#include <TFT_eSPI.h> 
#include <SPI.h>
#include <Wire.h>
#include <WiFi.h>
#include "sensor.h"
#include "esp_adc_cal.h"
#include "ttgo.h"
#include "charge.h"
#include <WiFiManager.h>
#include "Preferences.h"
#include "arduinoFFT.h"    
#include "nvs_flash.h"

#ifdef ARDUINO_OTA_UPDATE
#include <ESPmDNS.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#endif

/** @name Pin Definitions */
///@{
#define TP_PIN_PIN          33  ///< Touch pad / User button pin
#define I2C_SDA_PIN         21  ///< I2C Data pin
#define I2C_SCL_PIN         22  ///< I2C Clock pin
#define IMU_INT_PIN         38  ///< MPU9250 Interrupt pin
#define RTC_INT_PIN         34  ///< PCF8563 RTC Interrupt pin
#define BATT_ADC_PIN        35  ///< Battery voltage ADC pin
#define VBUS_PIN            36  ///< USB VBus detection pin
#define TP_PWR_PIN          25  ///< Touch pad power enable
#define LED_PIN             4   ///< Built-in LED pin
#define CHARGE_PIN          32  ///< Battery charge status pin
///@}

/** @name Constants */
///@{
#define TREMOR_THRESHOLD    0.15  ///< G-force deviation threshold for detection
#define CONFIRM_TIMEOUT     5000  ///< Time (ms) to wait for user confirmation
#define SAMPLES             128   ///< FFT samples (must be power of 2)
#define SAMPLING_FREQ       100   ///< FFT sampling frequency in Hz
///@}

#define NO_LCD
//#define RESET_NVS

/** @brief Real components array for FFT */
double vReal[SAMPLES];
/** @brief Imaginary components array for FFT */
double vImag[SAMPLES];
unsigned long microseconds;

/** @brief FFT Object instance */
ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, SAMPLES, SAMPLING_FREQ);

/** @name Global Objects */
///@{
TFT_eSPI tft = TFT_eSPI();  
PCF8563_Class rtc;
WiFiManager wifiManager;
extern MPU9250 IMU;
Preferences prefs;
///@}

double peakFrequency = 0.0;
double peakMagnitude = 0.0;
char buff[256];
bool rtcIrq = false;
bool initial = 1;
bool otaStart = false;
uint8_t func_select = 0;
uint8_t omm = 99;
uint8_t xcolon = 0;
uint32_t targetTime = 0;       
int vref = 1100;
bool pressed = false;
uint32_t pressedTime = 0;
bool charge_indication = false;
uint8_t hh, mm, ss;
bool tremorDetected = false;
uint32_t tremorTime = 0;
bool forceFullRedraw = false; 
uint16_t tremorStreak = 0; 
const uint16_t STREAK_REQUIRED = 10; ///< Consecutive samples required to trigger alert

#ifdef NO_LCD

/**
 * @brief Initializes the ADC and characterizes it using eFuse Vref.
 */
void setupADC()
{
    esp_adc_cal_characteristics_t adc_chars;
    esp_adc_cal_value_t val_type = esp_adc_cal_characterize((adc_unit_t)ADC_UNIT_1, (adc_atten_t)ADC1_CHANNEL_6, (adc_bits_width_t)ADC_WIDTH_BIT_12, 1100, &adc_chars);
    if (val_type == ESP_ADC_CAL_VAL_EFUSE_VREF) {
        Serial.printf("eFuse Vref:%u mV", adc_chars.vref);
        vref = adc_chars.vref;
    } else if (val_type == ESP_ADC_CAL_VAL_EFUSE_TP) {
        Serial.printf("Two Point --> coeff_a:%umV coeff_b:%umV\n", adc_chars.coeff_a, adc_chars.coeff_b);
    } else {
        Serial.println("Default Vref: 1100mV");
    }
}

/**
 * @brief Blocks execution to wait for user Tap/Hold response via Serial.
 * @details Signals via LED_PIN. High/Low logic determines if event is logged or dismissed.
 */
void showTremorPrompt() {
    Serial.println("\n[!] ALERT: Sustained Tremor Detected!");
    Serial.println("[?] Awaiting User Input (TAP to Dismiss / HOLD to Log)...");
    
    digitalWrite(LED_PIN, HIGH); 

    uint32_t promptStartTime = millis();
    bool responded = false;

    while (millis() - promptStartTime < CONFIRM_TIMEOUT) {
        if (digitalRead(TP_PIN_PIN) == HIGH) {
            uint32_t pressStart = millis();
            bool isHold = false;

            while(digitalRead(TP_PIN_PIN) == HIGH) {
                if (millis() - pressStart > 1000) { 
                    isHold = true;
                    break;
                }
            }

            digitalWrite(LED_PIN, LOW);

            if (isHold) {
                Serial.println("[+] LOGGED: User confirmed tremor event.");
                for(int i=0; i<2; i++){
                    digitalWrite(LED_PIN, HIGH); delay(150);
                    digitalWrite(LED_PIN, LOW); delay(150);
                }
            } else {
                Serial.println("[-] DISMISSED: User dismissed event.");
                digitalWrite(LED_PIN, HIGH); delay(150);
                digitalWrite(LED_PIN, LOW);
            }
            responded = true;
            break;
        }
    }

    if (!responded) {
        Serial.println("[.] TIMEOUT: No user response recorded.");
    }
    
    digitalWrite(LED_PIN, LOW);
    Serial.println("[*] Returning to monitoring...\n");
}

/**
 * @brief Simple streak-based tremor detection.
 * @details Checks deviation from 1G. If streak exceeds STREAK_REQUIRED, triggers prompt.
 */
void detectTremor() {
    readMPU9250();

    float magnitude = sqrt(sq(IMU.ax) + sq(IMU.ay) + sq(IMU.az));
    float deviation = abs(magnitude - 1.0);

    if (deviation > TREMOR_THRESHOLD) {
        tremorStreak++;
        Serial.printf("Movement Detected! Streak: %d/%d\r", tremorStreak, STREAK_REQUIRED, "/n");
    } else {
        if (tremorStreak > 0) tremorStreak--;
    }

    if (tremorStreak >= STREAK_REQUIRED) {
        tremorStreak = 0;
        showTremorPrompt();
    }
}

/**
 * @brief Frequency-domain tremor detection using FFT.
 * @details Performs windowing and magnitude calculation. 
 * Filters for typical Parkinson's frequencies (3.5Hz - 7.5Hz).
 */
void detectTremorFFT() {
    double sampling_period_us = round(1000000 * (1.0 / SAMPLING_FREQ));
    double sum = 0;

    for (int i = 0; i < SAMPLES; i++) {
        unsigned long microseconds = micros();
        readMPU9250(); 
        vReal[i] = sqrt(sq(IMU.ax) + sq(IMU.ay) + sq(IMU.az));
        sum += vReal[i];
        while (micros() < (microseconds + sampling_period_us)) {
            yield(); 
        }
    }

    double mean = sum / SAMPLES;
    for (int i = 0; i < SAMPLES; i++) {
        vReal[i] -= mean; 
        vImag[i] = 0;
    }

    FFT.windowing(vReal, SAMPLES, FFT_WIN_TYP_HAMMING, FFT_FORWARD);
    FFT.compute(vReal, vImag, SAMPLES, FFT_FORWARD);
    FFT.complexToMagnitude(vReal, vImag, SAMPLES);

    peakFrequency = FFT.majorPeak(vReal, SAMPLES, SAMPLING_FREQ);
    peakMagnitude = 0;
    int peakIndex = (int)((peakFrequency * SAMPLES) / SAMPLING_FREQ);
    if(peakIndex < SAMPLES) {
        peakMagnitude = vReal[peakIndex];
    }

    if (peakMagnitude > TREMOR_THRESHOLD) {
        Serial.printf("Peak: %.2f Hz | Mag: %.4f\n", peakFrequency, peakMagnitude);
        if (peakFrequency >= 3.5 && peakFrequency <= 7.5) {
            Serial.println(">>> TREMOR DETECTED <<<");
        }
    } else {
        Serial.println("Status: Stable (No significant movement)");
    }
}

/**
 * @brief Reads battery voltage and returns formatted String.
 * @return String battery voltage (e.g., "3.95V")
 */
String getVoltage() {       
    uint16_t v = analogRead(BATT_ADC_PIN);
    float battery_voltage = ((float)v / 4095.0) * 2.0 * 3.3 * (vref / 1000.0);
    return String(battery_voltage) + "V";
}

/**
 * @brief Saves battery voltage and frequency data to ESP32 NVS.
 * @param voltage Float value of the voltage.
 * @param frequency Float value of the frequency.
 */
void logData(float voltage, float frequency) {
    // Determine if it's in tremor range (3.5Hz - 7.5Hz) to add the 'T' suffix
    String tremorSuffix = (frequency >= 3.5 && frequency <= 7.5) ? "T" : "";
    
    // Format the string: "3.432V - 5.6HZT"
    String logEntry = String(voltage, 3) + "V - " + String(frequency, 1) + "HZ" + tremorSuffix;
    
    Serial.print("Logging to NVS: ");
    Serial.println(logEntry);

    prefs.begin("bat-log", false);
    uint32_t count = prefs.getUInt("c", 0);
    String key = String(count); 
    
    // Store as a String instead of a raw integer
    prefs.putString(key.c_str(), logEntry);
    prefs.putUInt("c", count + 1);
    prefs.end();
}

/**
 * @brief Erases all battery logs stored in NVS.
 */
void resetDataLogs() {
    prefs.begin("bat-log", false);
    prefs.clear();
    prefs.end();
    Serial.println("Namespace 'bat-log' is volledig gewist.");
}

/**
 * @brief Puts the ESP32 into light sleep mode.
 * @param duration_ms Sleep duration in milliseconds.
 */
void goToLightSleep(uint32_t duration_ms) {
    // 1. Wake up after the timer expires
    esp_sleep_enable_timer_wakeup(duration_ms * 1000); 
    
    // 2. Wake up if the Touch Pin goes HIGH
    esp_sleep_enable_ext0_wakeup((gpio_num_t)TP_PIN_PIN, 1); 
    
    esp_light_sleep_start();
}

/**
 * @brief Powers off the device and configures wakeup sources.
 * @details Provides visual feedback before entering deep sleep. 
 * Device can be woken up by pressing the touch pin.
 */
void powerOff() {
    Serial.println("[!] SHUTTING DOWN...");
    
    // Visual feedback: Fast blink before off
    for(int i=0; i<5; i++) {
        digitalWrite(LED_PIN, HIGH); delay(50);
        digitalWrite(LED_PIN, LOW); delay(50);
    }

    // Configure wakeup: Trigger when TP_PIN_PIN goes HIGH
    // Note: On T-Wristband, use ext0 or ext1 depending on the specific hardware rev
    esp_sleep_enable_ext0_wakeup((gpio_num_t)TP_PIN_PIN, 1); 

    // Go to sleep. Device stays here until button is pressed.
    esp_deep_sleep_start();
}

/**
 * @brief Main setup function for NO_LCD mode.
 */
void setup(void) {
    setCpuFrequencyMhz(80);
    WiFi.mode(WIFI_OFF);
    Serial.begin(115200);
    delay(1000);
    Serial.println("--- T-Wristband Tremor Monitor Active ---");

    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(400000);

    setupMPU9250();
    setupADC();

    pinMode(TP_PIN_PIN, INPUT);
    pinMode(TP_PWR_PIN, PULLUP);
    digitalWrite(TP_PWR_PIN, HIGH);
    pinMode(LED_PIN, OUTPUT);
    pinMode(CHARGE_PIN, INPUT_PULLUP);

    pinMode(4, OUTPUT); 
    digitalWrite(4, LOW); 
    tft.writecommand(0x10); 

    Serial.println("System Ready. Monitoring Accelerometer...");
    digitalWrite(LED_PIN, HIGH);
    delay(100);
    digitalWrite(LED_PIN, LOW);

    prefs.begin("bat-log", true);
    uint32_t count = prefs.getUInt("c", 0);
    Serial.printf("Aantal opgeslagen records: %u\n", count);

    for (uint32_t i = 0; i < count; i++) {
        String key = String(i);
        // Use getString instead of getUInt
        String logEntry = prefs.getString(key.c_str(), "No Data");
        Serial.printf("Log #%u: %s\n", i, logEntry.c_str());
    }
    prefs.end();

    #ifdef RESET_NVS 
        resetDataLogs();
        nvs_flash_erase();
        nvs_flash_init();
        while(1) { delay(1000); }
    #endif
}

/**
 * @brief Main loop for NO_LCD mode.
 * @details Runs FFT detection, logs battery every 60s, and enters light sleep.
 */
void loop() {
    // Check WHY we woke up
    esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();

    // If we woke up by the Touch Pin (ext0)
    if (wakeup_reason == ESP_SLEEP_WAKEUP_EXT0 || digitalRead(TP_PIN_PIN) == HIGH) {
        uint32_t pressStart = millis();
        bool isLongPress = false;

        // Feedback: LED on while holding
        digitalWrite(LED_PIN, HIGH); 

        while (digitalRead(TP_PIN_PIN) == HIGH) {
            if (millis() - pressStart > 3000) { 
                isLongPress = true;
                break;
            }
            yield(); // Keep watchdog happy
        }
        digitalWrite(LED_PIN, LOW);

        if (isLongPress) {
            powerOff(); // Enter Deep Sleep
        }
    }


    // --- Normal Operations ---
    detectTremorFFT();

    static uint32_t lastLogTime = 0;
    if (millis() - lastLogTime >= 60000) {
        lastLogTime = millis();
        uint16_t vRaw = analogRead(BATT_ADC_PIN);
        float vFloat = ((float)vRaw / 4095.0) * 2.0 * 3.3 * (vref / 1000.0);
        logData(vFloat, (float)peakFrequency); 
    }

    Serial.println("Entering Sleep (Hold 3s to Power Off)...");
    Serial.flush(); 
    
    // Crucial: Small delay to ensure the pin is released before sleeping again
    delay(100); 
    goToLightSleep(20000); 
    digitalWrite(LED_PIN, HIGH);
    delay(100);
    digitalWrite(LED_PIN, LOW);
}

#endif

#ifdef LCD

/**
 * @brief Renders a tremor confirmation prompt on the LCD.
 * @details Handles UI reset and long-press detection for confirmation.
 */
void showTremorPrompt() {
    tft.fillScreen(TFT_RED);
    tft.setTextColor(TFT_WHITE);
    tft.setTextDatum(MC_DATUM);
    tft.drawString("Tremor Detected?", tft.width() / 2, 20);
    tft.drawString("HOLD: Confirm", tft.width() / 2, 45);
    tft.drawString("TAP: Dismiss", tft.width() / 2, 65);

    uint32_t promptStartTime = millis();
    bool responded = false;

    while (millis() - promptStartTime < CONFIRM_TIMEOUT) {
        if (digitalRead(TP_PIN_PIN) == HIGH) {
            uint32_t pressStart = millis();
            bool isHold = false;

            while(digitalRead(TP_PIN_PIN) == HIGH) {
                if (millis() - pressStart > 1500) { 
                    isHold = true;
                    break;
                }
            }

            tft.fillScreen(TFT_BLACK);
            tft.setTextColor(TFT_GREEN);
            if (isHold) {
                tft.drawString("Logged: Yes", tft.width() / 2, tft.height() / 2);
            } else {
                tft.drawString("Dismissed", tft.width() / 2, tft.height() / 2);
            }
            delay(1500);
            responded = true;
            break;
        }
    }

    tft.fillScreen(TFT_BLACK); 
    tft.setTextDatum(TL_DATUM); 
    initial = 1;                
    omm = 99;                   
    targetTime = 0;             
    forceFullRedraw = true;     
}

/**
 * @brief Streak detection for LCD mode.
 */
void detectTremor() {
    readMPU9250();
    float magnitude = sqrt(sq(IMU.ax) + sq(IMU.ay) + sq(IMU.az));
    float deviation = abs(magnitude - 1.0);

    if (deviation > TREMOR_THRESHOLD) {
        tremorStreak++;
    } else {
        if (tremorStreak > 0) tremorStreak--; 
    }

    if (tremorStreak >= STREAK_REQUIRED) {
        tremorStreak = 0;
        tremorDetected = true;
        tremorTime = millis();
        showTremorPrompt();
    }
}

/**
 * @brief Callback for WiFiManager configuration mode.
 */
void configModeCallback (WiFiManager *myWiFiManager) {
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_WHITE);
    tft.drawString("Connect hotspot name ",  20, tft.height() / 2 - 20);
    tft.setTextColor(TFT_GREEN);
    tft.drawString("\"T-Wristband\"",  40, tft.height() / 2 );
}

/**
 * @brief Characterizes ADC for LCD mode.
 */
void setupADC() {
    esp_adc_cal_characteristics_t adc_chars;
    esp_adc_cal_value_t val_type = esp_adc_cal_characterize((adc_unit_t)ADC_UNIT_1, (adc_atten_t)ADC1_CHANNEL_6, (adc_bits_width_t)ADC_WIDTH_BIT_12, 1100, &adc_chars);
    vref = (val_type == ESP_ADC_CAL_VAL_EFUSE_VREF) ? adc_chars.vref : 1100;
}

/**
 * @brief Initializes the Real Time Clock.
 */
void setupRTC() {
    rtc.begin(Wire);
    rtc.check();
    RTC_Date datetime = rtc.getDateTime();
    hh = datetime.hour; mm = datetime.minute; ss = datetime.second;
}

/**
 * @brief Returns battery voltage for LCD mode.
 */
String getVoltage() {
    uint16_t v = analogRead(BATT_ADC_PIN);
    float battery_voltage = ((float)v / 4095.0) * 2.0 * 3.3 * (vref / 1000.0);
    return String(battery_voltage) + "V";
}

/**
 * @brief Renders the Clock and Battery voltage on the LCD.
 */
void RTC_Show() {
    if (targetTime < millis()) {
        RTC_Date datetime = rtc.getDateTime();
        hh = datetime.hour; mm = datetime.minute; ss = datetime.second;
        targetTime = millis() + 1000;
        tft.setTextDatum(TL_DATUM);

        if (ss == 0 || initial) {
            initial = 0;
            tft.setTextColor(TFT_GREEN, TFT_BLACK);
            tft.setCursor (8, 60);
            tft.print(__DATE__);
        }

        tft.setTextColor(TFT_BLUE, TFT_BLACK);
        tft.drawCentreString(getVoltage(), 120, 60, 1);

        uint8_t xpos = 6;
        uint8_t ypos = 0;
        
        if (omm != mm) {
            tft.setTextColor(0x39C4, TFT_BLACK);
            tft.drawString("88:88", xpos, ypos, 7);
            tft.setTextColor(0xFBE0, TFT_BLACK); 
            omm = mm;
            if (hh < 10) xpos += tft.drawChar('0', xpos, ypos, 7);
            xpos += tft.drawNumber(hh, xpos, ypos, 7);
            xcolon = xpos;
            xpos += tft.drawChar(':', xpos, ypos, 7);
            if (mm < 10) xpos += tft.drawChar('0', xpos, ypos, 7);
            tft.drawNumber(mm, xpos, ypos, 7);
        }

        if (ss % 2) {
            tft.setTextColor(0x39C4, TFT_BLACK);
            tft.drawChar(':', xcolon, ypos, 7);
        } else {
            tft.setTextColor(0xFBE0, TFT_BLACK);
            tft.drawChar(':', xcolon, ypos, 7);
        }
    }
}

/**
 * @brief Renders IMU (Accel/Gyro/Mag) data on the LCD.
 */
void IMU_Show() {
    tft.setTextColor(TFT_GREEN, TFT_BLACK);
    tft.setTextDatum(TL_DATUM);
    readMPU9250();
    tft.drawString("--  ACC  GYR   MAG", 0, 0);
    sprintf(buff, "x %.2f  %.2f  %.2f", (int)1000 * IMU.ax, IMU.gx, IMU.mx);
    tft.drawString(buff, 0, 16);
    sprintf(buff, "y %.2f  %.2f  %.2f", (int)1000 * IMU.ay, IMU.gy, IMU.my);
    tft.drawString(buff, 0, 32);
    sprintf(buff, "z %.2f  %.2f  %.2f", (int)1000 * IMU.az, IMU.gz, IMU.mz);
    tft.drawString(buff, 0, 48);
    delay(200);
}

/**
 * @brief Setup for LCD mode.
 */
void setup(void) {
    Serial.begin(115200);
    tft.init();
    tft.setRotation(1);
    tft.setSwapBytes(true);
    tft.pushImage(0, 0, 160, 80, ttgo);
    tft.invertDisplay(false);
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
    Wire.setClock(400000);
    setupRTC();
    setupMPU9250();
    setupADC();
    tft.fillScreen(TFT_BLACK);
    targetTime = millis() + 1000;
    pinMode(TP_PIN_PIN, INPUT);
    pinMode(TP_PWR_PIN, PULLUP);
    digitalWrite(TP_PWR_PIN, HIGH);
    pinMode(LED_PIN, OUTPUT);
    pinMode(CHARGE_PIN, INPUT_PULLUP);
    attachInterrupt(CHARGE_PIN, [] { charge_indication = true; }, CHANGE);
    if (digitalRead(CHARGE_PIN) == LOW) charge_indication = true;
}

/**
 * @brief Main loop for LCD mode.
 * @details Manages menu navigation, tremor detection, and deep sleep transitions.
 */
void loop() {
    if (func_select == 0) {
        detectTremor();
    }

    bool currentChargeState = (digitalRead(CHARGE_PIN) == LOW);
    if (charge_indication || forceFullRedraw) {
        charge_indication = false;
        forceFullRedraw = false; 
        if (currentChargeState) {
            tft.pushImage(140, 55, 16, 16, charge);
        } else {
            tft.fillRect(140, 55, 16, 16, TFT_BLACK);
        }
    }

    if (digitalRead(TP_PIN_PIN) == HIGH) {
        if (!pressed) {
            pressed = true;
            pressedTime = millis();
            func_select = (func_select + 1) % 3;
            digitalWrite(LED_PIN, HIGH);
            delay(100);
            digitalWrite(LED_PIN, LOW);
            tft.fillScreen(TFT_BLACK);
            initial = 1; omm = 99; targetTime = 0; forceFullRedraw = true;
        } else {
            if (millis() - pressedTime > 3000) {
                tft.fillScreen(TFT_BLACK);
                tft.drawString("Reset WiFi...", 20, tft.height() / 2);
                delay(2000);
                wifiManager.resetSettings();
                esp_restart();
            }
        }
    } else {
        pressed = false;
    }

    switch (func_select) {
        case 0: RTC_Show(); break;
        case 1: IMU_Show(); break;
        case 2:
            tft.drawString("Going to Sleep...", 20, 40);
            delay(2000);
            IMU.setSleepEnabled(true);
            tft.writecommand(0x10); 
            tft.writecommand(0x28); 
            esp_sleep_enable_ext1_wakeup(GPIO_SEL_33, ESP_EXT1_WAKEUP_ANY_HIGH);
            esp_deep_sleep_start();
            break;
    }
}
#endif