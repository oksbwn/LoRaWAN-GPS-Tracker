#define DEBUG true
//TTN Keys

static const u1_t PROGMEM APPEUI[8] = {  };
static const u1_t PROGMEM DEVEUI[8] = { };
static const u1_t PROGMEM APPKEY[16] = { };

void os_getArtEui(u1_t * buf) { memcpy_P(buf, APPEUI, 8);}

void os_getDevEui(u1_t * buf) { memcpy_P(buf, DEVEUI, 8);}

void os_getDevKey(u1_t * buf) { memcpy_P(buf, APPKEY, 16);}

//Timing Intervals
int displayUpdateInterval = 60; // In seconds
int loraDataPublishInterval = 300; //In Seconds

// SoftwareSerial Pins, used to connect the GPS Module
// GPS Serial Pins (UART2)
int gpsRxPin = 12;   // RX from GPS TX
int gpsTxPin = 13;   // TX to GPS RX
