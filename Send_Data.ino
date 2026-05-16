#include <HardwareSerial.h>
#include <WiFi.h>
#include <HTTPClient.h>

HardwareSerial mySerial(2);

// ================= WIFI =================
const char* ssid     = "HLNP";
const char* password = "21102005";

const char* server = "http://10.229.49.165:3000/data";

// ================= UART =================
String rxData = "";

// ================= COUNTER =================
int rawCount = 0;

// ================= RAW VALUES =================
float tvoc_raw, eco2_raw, etoh_raw;

// ================= AI VALUES =================
float tvoc_ai_norm, eco2_ai_norm, etoh_ai_norm;

// ================= SCALER =================
// THAY BẰNG scaler.mean_ và scaler.scale_ thật từ Python

#define TVOC_MEAN   0.01585f
#define TVOC_SCALE  0.01000f

#define ECO2_MEAN   404.5f
#define ECO2_SCALE  10.0f

#define ETOH_MEAN   0.00843f
#define ETOH_SCALE  0.00500f
void setup()
{
    Serial.begin(115200);

    mySerial.begin(115200, SERIAL_8N1, 16, 17);

    WiFi.begin(ssid, password);

    Serial.println("Connecting WiFi...");

    while (WiFi.status() != WL_CONNECTED)
    {
        delay(500);
        Serial.print(".");
    }

    Serial.println();
    Serial.println("WiFi Connected");
}

void loop()
{
    while (mySerial.available())
    {
        char c = mySerial.read();

        if (c == '\n')
        {
            Serial.print("Received: ");
            Serial.println(rxData);

            // ====================================================
            // RAW IAQ DATA
            // ====================================================
            if (rxData.startsWith("IAQ ->"))
            {
                int matched = sscanf(rxData.c_str(),
                                     "IAQ -> TVOC:%f eCO2:%f ETOH:%f",
                                     &tvoc_raw,
                                     &eco2_raw,
                                     &etoh_raw);

                if (matched == 3)
                {
                    rawCount++;

                    Serial.println("RAW DATA");

                    // Chỉ gửi 4 lần đầu
                    if (rawCount <= 5)
                    {
                        sendRawData();
                    }
                }
            }

            // ====================================================
            // AI DATA
            // ====================================================
            else if (rxData.indexOf("TVOC") != -1 &&
         rxData.indexOf("eCO2") != -1 &&
         rxData.indexOf("ETOH") != -1)
{
    int matched = sscanf(rxData.c_str(),
                         "%*[^0-9]%f %*[^0-9]%f %*[^0-9]%f",
                         &tvoc_ai_norm,
                         &eco2_ai_norm,
                         &etoh_ai_norm);

    Serial.print("AI matched = ");
    Serial.println(matched);

    if (matched == 3)
    {
        Serial.println("AI DATA OK");

        float tvoc_ai = (tvoc_ai_norm * TVOC_SCALE) + TVOC_MEAN;
        float eco2_ai = (eco2_ai_norm * ECO2_SCALE) + ECO2_MEAN;
        float etoh_ai = (etoh_ai_norm * ETOH_SCALE) + ETOH_MEAN;

        Serial.print("TVOC AI = "); Serial.println(tvoc_ai);
        Serial.print("eCO2 AI = "); Serial.println(eco2_ai);
        Serial.print("ETOH AI = "); Serial.println(etoh_ai);

        sendAIData(tvoc_ai, eco2_ai, etoh_ai);
        rawCount = 0;
    }
}

            rxData = "";
        }
        else if (c != '\r')
        {
            rxData += c;
        }
    }
}

// ====================================================
// SEND RAW
// ====================================================
void sendRawData()
{
    if (WiFi.status() == WL_CONNECTED)
    {
        HTTPClient http;

        http.begin(server);

        http.addHeader("Content-Type",
                       "application/json");

        String json =
            "{"
            "\"type\":\"raw\","
            "\"tvoc\":" + String(tvoc_raw, 2) + ","
            "\"eco2\":" + String(eco2_raw, 2) + ","
            "\"etoh\":" + String(etoh_raw, 2) +
            "}";

        int httpCode = http.POST(json);

        Serial.print("RAW SENT: ");
        Serial.println(httpCode);

        http.end();
    }
}

// ====================================================
// SEND AI
// ====================================================
void sendAIData(float tvoc,
                float eco2,
                float etoh)
{
    if (WiFi.status() == WL_CONNECTED)
    {
        HTTPClient http;

        http.begin(server);

        http.addHeader("Content-Type",
                       "application/json");

        String json =
            "{"
            "\"type\":\"ai\","
            "\"tvoc\":" + String(tvoc, 2) + ","
            "\"eco2\":" + String(eco2, 2) + ","
            "\"etoh\":" + String(etoh, 2) +
            "}";

        int httpCode = http.POST(json);

        Serial.print("AI SENT: ");
        Serial.println(httpCode);

        http.end();
    }
}