#include <Arduino.h>
#include <ThermistorNTC.h>
#include <pidautotuner.h>
#include <QuickPID.h>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <ESPmDNS.h>
#include <U8g2lib.h>
#include <Preferences.h>

#include "wifi_credentials.h"

// there is no 72x40 constructor in u8g2 hence the 72x40 screen is
// mapped in the middle of the 132x64 pixel buffer of the SSD1306 controller
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, 6, 5);
int width = 72;
int height = 40;
int xOffset = 30; // = (132-w)/2
int yOffset = 12; // = (64-h)/2

int pin_heater_mosfet = 2;
int pin_button = 9;
int pin_led = 8;
int pin_thermistor = A0;

float current_temperature = 0;
float target_temp = 35;
float target_temp_calibration = 35;
int pid_interval_us = 50000;
int screen_update_interval_ms = 100;
int serial_update_interval_ms = 5000;
int button_debounce_interval_ms = 20;
int button_long_short_press_threshold_ms = 500;

enum ButtonEvent {
    NoPress,
    ShortPress,
    LongPress,
};

enum HeaterState {
    HeaterIdle,
    HeaterActive,
    PreCalibration,
    Calibration,
    FailsafeTriggered,
};

HeaterState heater_state = HeaterIdle;

unsigned long screen_last_updated = 0;
unsigned long serial_last_updated = 0;
unsigned long button_unchanged_since = 0;
bool button_pressed = false;

Preferences preferences;

//Define Variables we'll be connecting to
float Input, Output;
float Kp, Ki, Kd;
QuickPID myPID(&Input, &Output, &target_temp);

ThermistorNTC::Thermistor thermistor(
    /* PIN */ pin_thermistor,
              /* RESISTOR */ 151000L,
              /* RESISTOR */ 100000L,
              3950,
              3.30,
              2.5
);

// --- Configuration ---

volatile bool wifiConnected = false;
int currentNetworkIndex = 0;

// ---------------------------------
// WiFi Event Handler (Async)
// ---------------------------------
void WiFiEvent(const WiFiEvent_t event) {
    switch (event) {
        case SYSTEM_EVENT_STA_START: {
            Serial.println("[WiFi] Station started");
            WiFi.begin(ssidList[currentNetworkIndex],
                       passList[currentNetworkIndex]);
            break;
        }
        case SYSTEM_EVENT_STA_GOT_IP: {
            wifiConnected = true;
            Serial.print("[WiFi] Connected. IP: ");
            Serial.println(WiFi.localIP());
            MDNS.addService("http", "tcp", 80); // Web server
            break;
        }
        case SYSTEM_EVENT_STA_DISCONNECTED: {
            wifiConnected = false;
            Serial.println("[WiFi] Disconnected");

            // Try next AP (non-blocking)
            currentNetworkIndex =
                    (currentNetworkIndex + 1) % networkCount;

            WiFi.begin(ssidList[currentNetworkIndex],
                       passList[currentNetworkIndex]);
            break;
        }
        default: {
            break;
        }
    }
}
const char *mdns_name = "resin-heater";

IPAddress apIP(192, 168, 4, 1);
const byte DNS_PORT = 53;

// --- Web server and DNS ---
AsyncWebServer server(80);

// // Stub for current temperature (replace with your actual sensor code)
// float get_current_temperature() {
//   static float t = 22.5;
//   // Simulate increasing temperature if heater is on
//   if (heater_enabled) t += 1;
//   if (t > 70) t = 22.5; // reset after test
//   return t;
// }

// --- HTML page ---
const char MAIN_page[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <title>ESP8266 Heater Control</title>
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <style>
    body { font-family: Arial; text-align: center; margin-top: 50px; }
    .container { display: inline-block; text-align: left; padding: 20px; border-radius: 15px; box-shadow: 0 0 10px #aaa; }
    label { display: block; margin-top: 15px; }
    input[type="number"] { width: 100px; text-align: right; }
    .switch { position: relative; display: inline-block; width: 60px; height: 34px; }
    .switch input { display:none; }
    .slider { position: absolute; cursor: pointer; top: 0; left: 0; right: 0; bottom: 0;
              background-color: #ccc; transition: .4s; border-radius: 34px; }
    .slider:before { position: absolute; content: ""; height: 26px; width: 26px; left: 4px; bottom: 4px;
                     background-color: white; transition: .4s; border-radius: 50%; }
    input:checked + .slider { background-color: #2196F3; }
    input:checked + .slider:before { transform: translateX(26px); }

    /* --- Failsafe warning box --- */
    #warningBox {
      display: none;
      margin-top: 25px;
      padding: 15px;
      border: 3px solid red;
      border-radius: 10px;
      background-color: #ffcccc;
      color: #900;
      font-weight: bold;
      white-space: pre-line;
      text-align: center;
    }
  </style>
</head>
<body>
  <div class="container">
    <h2>Heater Control</h2>
    <p><b>Aktuelle Temperatur:</b> <span id="temp">--.-</span> &deg;C</p>

    <label>Zieltemperatur (&deg;C):
      <input type="number" id="setpoint" step="0.1" value="25.0" />
    </label>

    <label>Heizung Aktiv:
      <label class="switch">
        <input type="checkbox" id="heaterSwitch">
        <span class="slider"></span>
      </label>
    </label>

    <div id="warningBox">
      WARNUNG: Maximaltemperatur &uuml;berschritten (>50&deg;C).
      Heizung wurde abgeschaltet.
      Zum reaktivieren Stecker ziehen und neu einstecken.
      (Falls Temperatur <-20&deg;C: elektrischer Fehler, nicht weiter benutzen.)
    </div>
  </div>

  <script>
    async function updateStatus() {
      try {
        const r = await fetch("/status");
        const data = await r.json();
        document.getElementById("temp").textContent = data.temp.toFixed(1);
        document.getElementById("heaterSwitch").checked = data.heater;

        const box = document.getElementById("warningBox");
        if (data.failsafe) box.style.display = "block";
        else box.style.display = "none";
      } catch(e) { console.log("Status update error:", e); }
    }

    function sendSetpoint(value) {
      fetch("/setpoint?value=" + value);
    }

    function sendHeaterState(state) {
      fetch("/heater?state=" + (state ? "1" : "0"));
    }

    document.getElementById("setpoint").addEventListener("change", (e) => {
      sendSetpoint(e.target.value);
    });

    document.getElementById("heaterSwitch").addEventListener("change", (e) => {
      sendHeaterState(e.target.checked);
    });

    setInterval(updateStatus, 2000);
    updateStatus();
  </script>
</body>
</html>
)rawliteral";

ButtonEvent button_update_loop(const unsigned long now) {
    const bool button_pressed_now = digitalRead(pin_button) == LOW;
    const bool button_changed_state = button_pressed_now != button_pressed;
    ButtonEvent button_event_needs_handling = NoPress;
    if (button_changed_state) {
        if (now - button_unchanged_since > button_debounce_interval_ms) {
            // act on release of button
            if (!button_pressed_now) {
                // distinguish long and short press
                if (now - button_unchanged_since > button_long_short_press_threshold_ms) {
                    button_event_needs_handling = LongPress;
                } else {
                    button_event_needs_handling = ShortPress;
                }
            }
            // track change
            button_pressed = button_pressed_now;
        }
        // track last change time for debouncing and distinguishing long and short press.
        button_unchanged_since = now;
    }
    return button_event_needs_handling;
}

void heater_control_loop() {
    if (heater_state == HeaterActive) {
        Input = current_temperature;
        bool pid_updated = myPID.Compute();
        if (pid_updated) {
            Serial.printf("Pid value: %f", Output);
            analogWrite(pin_heater_mosfet, static_cast<int>(Output));
        }
    } else if (heater_state == HeaterIdle || heater_state == FailsafeTriggered) {
        analogWrite(pin_heater_mosfet, 0);
    }
    // do nothing in PID calibration mode.
}

void screen_update_loop(const unsigned long now) {
    if (now - screen_last_updated > screen_update_interval_ms) {
        u8g2.clearBuffer(); // clear the internal memory
        switch (heater_state) {
            case HeaterIdle: {
                u8g2.setCursor(xOffset + 5, yOffset + 27);
                u8g2.printf("set: %.1f", target_temp);
                u8g2.setCursor(xOffset + 5, yOffset + 50);
                u8g2.printf("idle.");
                break;
            }
            case HeaterActive: {
                u8g2.setCursor(xOffset + 5, yOffset + 27);
                u8g2.printf("set: \t%.1f", target_temp);
                u8g2.setCursor(xOffset + 5, yOffset + 50);
                u8g2.printf("t: %.1f", current_temperature);
                break;
            }
            case PreCalibration: {
                u8g2.setCursor(xOffset + 5, yOffset + 27);
                u8g2.printf("Calibrate:");
                u8g2.setCursor(xOffset + 5, yOffset + 50);
                u8g2.printf("set: %.1f", target_temp_calibration);
                break;
            }
            case Calibration: {
                u8g2.setCursor(xOffset + 5, yOffset + 27);
                u8g2.printf("set: \t%.1f", target_temp_calibration);
                u8g2.setCursor(xOffset + 5, yOffset + 50);
                u8g2.printf("[C] t: %.1f", current_temperature);
                break;
            }
            case FailsafeTriggered: {
                u8g2.setCursor(xOffset + 5, yOffset + 27);
                u8g2.printf("FAILSAFE!");
                u8g2.setCursor(xOffset + 5, yOffset + 50);
                u8g2.printf("t: %.1f", current_temperature);
                break;
            }
        }
        u8g2.sendBuffer();
        screen_last_updated = now;
    }
}

void serial_update_loop(const unsigned long now) {
    if (now - serial_last_updated > serial_update_interval_ms) {
        serial_last_updated = now;
        Serial.printf("Temp=%.1f, Target=%.1f, Heater=%d, Failsafe=%d\n",
                      current_temperature, target_temp, heater_state == HeaterActive,
                      heater_state == FailsafeTriggered);
    }
}

void calibrate_pid() {
    Serial.println("initializing autotune.");
    PIDAutotuner tuner = PIDAutotuner();

    // Set the target value to tune to
    // This will depend on what you are tuning. This should be set to a value within
    // the usual range of the setpoint. For low-inertia systems, values at the lower
    // end of this range usually give better results. For anything else, start with a
    // value at the middle of the range.
    tuner.setTargetInputValue(target_temp_calibration);

    // Set the loop interval in microseconds
    // This must be the same as the interval the PID control loop will run at
    tuner.setLoopInterval(pid_interval_us);

    // Set the output range
    // These are the minimum and maximum possible output values of whatever you are
    // using to control the system (Arduino analogWrite, for example, is 0-255)
    tuner.setOutputRange(0, 255);

    // Set the Ziegler-Nichols tuning mode
    // Set it to either PIDAutotuner::ZNModeBasicPID, PIDAutotuner::ZNModeLessOvershoot,
    // or PIDAutotuner::ZNModeNoOvershoot. Defaults to ZNModeNoOvershoot as it is the
    // safest option.
    tuner.setZNMode(PIDAutotuner::ZNModeBasicPID);

    // This must be called immediately before the tuning loop
    // Must be called with the current time in microseconds
    tuner.startTuningLoop(micros());
    Serial.println("starting autotune.");

    // Run a loop until tuner.isFinished() returns true
    unsigned long microseconds;
    while (!tuner.isFinished()) {
        Serial.println("autotune iteration start.");
        // This loop must run at the same speed as the PID control loop being tuned
        microseconds = micros();

        // Get input value here (temperature, encoder position, velocity, etc)
        double input = thermistor.getTempCelsius(ThermistorNTC::GND);

        // Call tunePID() with the input value and current time in microseconds
        double output = tuner.tunePID(input, microseconds);

        // Set the output - tunePid() will return values within the range configured
        // by setOutputRange(). Don't change the value or the tuning results will be
        // incorrect.
        analogWrite(pin_heater_mosfet, output);

        current_temperature = input;
        screen_update_loop(millis());
        serial_update_loop(millis());
        Serial.println("autotune iteration end.");
        // This loop must run at the same speed as the PID control loop being tuned
        while (micros() - microseconds < pid_interval_us) delayMicroseconds(1);
    }

    // Turn the output off here.
    analogWrite(pin_heater_mosfet, 0);
    Serial.println("autotune finished.");

    // Get PID gains - set your PID controller's gains to these
    Kp = tuner.getKp();
    Ki = tuner.getKi();
    Kd = tuner.getKd();

    Serial.printf("kp:%f\n", Kp);
    Serial.printf("ki:%f\n", Ki);
    Serial.printf("kd:%f\n", Kd);
    Serial.println("autotune exiting.");
}

void change_to_state(HeaterState new_state) {
    if (heater_state == FailsafeTriggered) {
        Serial.println("WARNING: Heater is in failsafe mode. State update rejected. Hard reset required.");
    }
    switch (new_state) {
        case HeaterIdle: {
            analogWrite(pin_heater_mosfet, 0);
            myPID.Reset();
            Serial.println("Heater disabled.");
            break;
        }
        case HeaterActive: {
            Serial.println("Heater enabled, control handed to PID controller.");
            break;
        }
        case PreCalibration: {
            analogWrite(pin_heater_mosfet, 0);
            myPID.Reset();
            Serial.println("Heater disabled.");
            Serial.println("Entering calibration mode, waiting for set point.");
            break;
        }
        case Calibration: {
            Serial.println("Calibration starting. This might take a while.");
            heater_state = Calibration;
            calibrate_pid(); // blocking function.
            Serial.println("PID calibration succeeded. Saving parameters to eeprom.");
            preferences.putFloat("Kp", Kp);
            preferences.putFloat("Ki", Ki);
            preferences.putFloat("Kd", Kd);
            myPID.SetTunings(Kp, Ki, Kd);
            new_state = HeaterIdle;
            break;
        }
        case FailsafeTriggered: {
            analogWrite(pin_heater_mosfet, 0);
            Serial.println("WARNING: Failsafe triggered.");
            break;
        }
    }
    heater_state = new_state;
}

void trigger_failsafe() {
    change_to_state(FailsafeTriggered);
}

void ui_control_loop(ButtonEvent event_to_be_handled) {
    switch (heater_state) {
        case HeaterIdle: {
            switch (event_to_be_handled) {
                case ShortPress:
                    target_temp += 1;
                    Serial.printf("Temperature Setpoint increased via Button Press. New Value: %.1f\n", target_temp);
                    break;
                case LongPress:
                    change_to_state(HeaterActive);
                    Serial.printf("Heater Activated via Button Press with Target Temperature: %.1f\n", target_temp);
                    break;
                case NoPress:
                    break;
            }
            break;
        }
        case HeaterActive: {
            switch (event_to_be_handled) {
                case ShortPress:
                    change_to_state(HeaterIdle);
                    Serial.printf("Temperature Deactivated via Button Press.\n");
                    break;
                case LongPress:
                    change_to_state(PreCalibration);
                    Serial.printf("Entering Calibration Mode via Button Press. Disabling Heater.\n");
                    break;
                case NoPress:
                    break;
            }
            break;
        }
        case PreCalibration: {
            switch (event_to_be_handled) {
                case ShortPress:
                    target_temp_calibration += 1;
                    Serial.printf("Calibration Setpoint Increased via Button Press. New Value: %.1f\n",
                                  target_temp_calibration);
                    break;
                case LongPress:
                    Serial.printf("Commencing PID Calibration. This might take a while...\n");
                    change_to_state(Calibration);
                    break;
                case NoPress:
                    break;
            }
        }
        default:
            break;
    }
}

void setup() {
    Serial.begin(115200);
    Serial.println();
    Serial.println("Starting Heater Control...");
    pinMode(pin_heater_mosfet, OUTPUT);
    analogWrite(pin_heater_mosfet, 0);

    u8g2.begin();
    u8g2.setContrast(255); // set contrast to maximum
    u8g2.setBusClock(400000); //400kHz I2C
    u8g2.setFont(u8g2_font_ncenB10_tr);

    preferences.begin("heater_control", false);

    float Kp = 494.629761, Ki = 269.490753, Kd = 482.435181;
    Kp = preferences.getFloat("Kp", 494.629761);
    Ki = preferences.getFloat("Ki", 269.490753);
    Kd = preferences.getFloat("Kd", 482.435181);
    myPID.SetTunings(Kp, Ki, Kd);
    myPID.SetMode(myPID.Control::automatic);
    myPID.SetOutputLimits(0, 255);
    myPID.SetSampleTimeUs(pid_interval_us);

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);   // we handle cycling
    WiFi.persistent(false);
    WiFi.onEvent(WiFiEvent);
    WiFi.begin();   // triggers SYSTEM_EVENT_STA_START

    if (!MDNS.begin(mdns_name))
        Serial.println("Error setting up MDNS responder!");
    else
        Serial.printf("mDNS responder started: %s\n", mdns_name);
    MDNS.addService("http", "tcp", 80); // Web server

    // Serve control page
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
        request->send(200, "text/html", MAIN_page);
    });

    server.onNotFound([](AsyncWebServerRequest *request) {
        request->redirect("/");
    });

    // Combined status endpoint for all values
    server.on("/status", HTTP_GET, [](AsyncWebServerRequest *request) {
        String json = "{";
        json += "\"temp\":" + String(current_temperature, 1) + ",";
        json += "\"target\":" + String(target_temp, 1) + ",";
        json += "\"heater\":" + String(heater_state == HeaterActive ? "true" : "false") + ",";
        json += "\"failsafe\":" + String(heater_state == FailsafeTriggered ? "true" : "false");
        json += "}";
        request->send(200, "application/json", json);
    });

    // Setpoint update
    server.on("/setpoint", HTTP_GET, [](AsyncWebServerRequest *request) {
        if (request->hasParam("value")) {
            target_temp = request->getParam("value")->value().toFloat();
            Serial.printf("New setpoint: %.1f°C\n", target_temp);
        }
        request->send(200, "text/plain", "OK");
    });

    // Heater enable/disable
    server.on("/heater", HTTP_GET, [](AsyncWebServerRequest *request) {
        if (request->hasParam("state")) {
            bool heater_enabled = request->getParam("state")->value() == "1";
            if (heater_enabled) {
                change_to_state(HeaterActive);
            } else {
                change_to_state(HeaterIdle);
            }
            Serial.printf("Heater %s from Web UI\n", heater_enabled ? "ENABLED" : "DISABLED");
        }
        request->send(200, "text/plain", "OK");
    });

    server.begin();
    Serial.println("Async Web Server started.");
}

void loop() {
    auto now = millis();
    // temperature sensing and failsafe loop
    current_temperature = static_cast<float>(thermistor.getTempCelsius(ThermistorNTC::GND));
    if ((current_temperature > 70.0 || current_temperature < -20.0) && heater_state != FailsafeTriggered) {
        trigger_failsafe();
    }
    ButtonEvent button_event_needs_handling = button_update_loop(now);
    ui_control_loop(button_event_needs_handling);
    heater_control_loop();
    screen_update_loop(now);
    serial_update_loop(now);
}
