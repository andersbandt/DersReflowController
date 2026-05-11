#pragma once
#include <ESPAsyncWebServer.h>
#include <ArduinoJson.h>
#include "reflow.h"
#include "thermocouple.h"

class WebUI {
public:
    WebUI(ReflowController& ctrl, ThermocoupleManager& tc);
    void begin();
    void pushUpdate(); // call on a regular interval to broadcast telemetry
    void cleanup();    // call periodically to evict dead WS clients

private:
    AsyncWebServer _server{80};
    AsyncWebSocket _ws{"/ws"};
    ReflowController&    _ctrl;
    ThermocoupleManager& _tc;

    void onWsEvent(AsyncWebSocket* server, AsyncWebSocketClient* client,
                   AwsEventType type, void* arg, uint8_t* data, size_t len);
    void handleCommand(const char* json, size_t len);
    // Serializes the current telemetry into `buf` (must be >= 256 bytes for
    // current schema). Returns bytes written (excluding NUL). Stack-buffer
    // form avoids the String alloc/free churn that fragments ESP8266 heap
    // under sustained 2 Hz WS pushes.
    size_t buildTelemetryJson(char* buf, size_t bufLen);
};
