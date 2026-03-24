#include <mbed.h>
//using namespace mbed;
#include <Adafruit_GPS.h>
#include <SPI.h>
#include <Ethernet.h>
#include <EthernetUdp.h>

// Update this to whatever pin you wire to 'CS' on the W5500
const int W5500_CS = 10;
#include <ArduinoHttpClient.h>
#include "arduinoFFT.h"
#include <Adafruit_ADS1X15.h>

#define SAMPLES 128            // Increased for better resolution
#define SAMPLING_FREQ 200      
double vReal[SAMPLES];
double vImag[SAMPLES];
ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, SAMPLES, SAMPLING_FREQ);
Adafruit_ADS1115 ads; // Create the 16-bit ADC object
EthernetClient ethernet;
float peakFrequency = 0;
unsigned int localPort = 8888;       // local port to listen for UDP packets

const char timeServer[] = "time.nist.gov"; // time.nist.gov NTP server

const int NTP_PACKET_SIZE = 48; // NTP time stamp is in the first 48 bytes of the message

byte packetBuffer[NTP_PACKET_SIZE]; //buffer to hold incoming and outgoing packets

// A UDP instance to let us send and receive packets over UDP
EthernetUDP Udp;
char serverAddress[] = "192.168.1.103"; 
int port = 8086;

HttpClient client = HttpClient(ethernet, serverAddress, port);


// Global variables with unique prefixes to avoid Bessel function collisions
float fx1 = 0, fx2 = 0; // Previous inputs
float fy1 = 0, fy2 = 0; // Previous outputs

// Filter Coefficients (Keep these as-is or prefix them too)
const float fb0 = 0.0675;
const float fb1 = 0.1349;
const float fb2 = 0.0675;
const float fa1 = -1.1429;
const float fa2 = 0.4128;

float applyFilter(int16_t input) {
  // Use the new prefixed names in the calculation
  float output = (fb0 * input) + (fb1 * fx1) + (fb2 * fx2) - (fa1 * fy1) - (fa2 * fy2);

  // Update history
  fx2 = fx1;
  fx1 = input;
  fy2 = fy1;
  fy1 = output;

  return output;
}


// Add a global flag at the top of your code
bool rebootTriggered = false;
float filteredVibration = 0;
int16_t sensorOffset = 0; // This stores our "resting" voltage
int16_t finalValue = 0;
const int sensorPin = A0;
int systemState = 0; // 0 = Booting
char lineBuffer[128]; // Buffer for the string
unsigned long long nanoSeconds;

volatile unsigned long ppsMicros = 0;
volatile bool newSecond = false;


void petTheDog() {
  mbed::Watchdog::get_instance().kick();
}

void setup() {
  Ethernet.init(W5500_CS); 

  byte mac[] = { 0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xED };

  

  // Wake up the "dog"
  // 10000ms (10 seconds) timeout
  mbed::Watchdog &watchdog = mbed::Watchdog::get_instance();
  watchdog.start(20000);

  if (!ads.begin(0x48)) {
    Serial.println("Failed to initialize ADS1115!");
    while (1);
  }
  
  ads.setGain(GAIN_SIXTEEN);
  petTheDog();

  Serial.begin(115200); // Debug
  client.setTimeout(500); // 500ms timeout instead of 10 seconds

  if (Ethernet.begin(mac) == 0) {
    if (Ethernet.hardwareStatus() == EthernetNoHardware) {
      Serial.println("Ethernet shield was not found.  Sorry, can't run without hardware. :(");
      while (true) {
        delay(1); // do nothing, no point running without Ethernet hardware
      }
    }
    if (Ethernet.linkStatus() == LinkOFF) {
      Serial.println("Ethernet cable is not connected.");
    }
  }
  petTheDog();
  Serial.println("Ethernet Connected!");

  // after a power-on surge, pause to let hardware components settle
  // so the calibration will be clean...
  delay(5000);
  
  Serial.println("M7: Deep Calibration starting...");
  long runningSum = 0;
  const int calibrationSamples = 1000; // Increased for better 16-bit accuracy

  for (int i = 0; i < calibrationSamples; i++) {
      petTheDog();
      runningSum += ads.readADC_Differential_0_1();
      delay(2); // Faster sampling for calibration
  }
  sensorOffset = runningSum / calibrationSamples;
  Serial.print("M7: Calibration complete. Offset: ");
  Serial.println(sensorOffset);
  Udp.begin(localPort);
}
static unsigned long lastSample = 0;
static int sampleCounter = 0;
static unsigned long lastUpload = 0;
uint64_t millisAtRead;
uint64_t currentEpochMs;
uint64_t elapsed;
uint64_t epochMilliseconds;

void loop() {
  //sendNTPpacket(timeServer); // send an NTP packet to a time server
  // 1. High-speed Sampling & Filtering (Every 5ms = 200Hz)
  
  if (micros() - lastSample >= 5000) {
    lastSample = micros(); // Update lastSample!
  
    int raw = ads.readADC_Differential_0_1();
    // Subtract the sensorOffset to force "rest" to 0.00
    long input = raw - sensorOffset;

    finalValue = (int16_t)applyFilter(input);


    if (sampleCounter < SAMPLES) {
      vReal[sampleCounter] = (double)finalValue; // Use the filtered signal for FFT
      vImag[sampleCounter] = 0;
      sampleCounter++;
    }
  }
  // 2. When buffer is full, calculate frequency
  if (sampleCounter >= SAMPLES) {
    FFT.windowing(FFT_WIN_TYP_HAMMING, FFT_FORWARD);
    FFT.compute(FFT_FORWARD);
    FFT.complexToMagnitude();
    peakFrequency = FFT.majorPeak();
    sampleCounter = 0; // Reset for next batch
  }

  // 2. InfluxDB Upload (Every 1 seconds)
  
  if (millis() - lastUpload >= 1000) {
    lastUpload = millis();

    if (isnan(peakFrequency)) {
      peakFrequency = 0.00;
    }
    elapsed = (uint64_t)millis() - millisAtRead;
    currentEpochMs = epochMilliseconds + elapsed;

    // Replace your sprintf line with this:
    String payload = "seismic_data,location=shop,sensor=gs20dx ";
    payload += "amplitude=" + String(finalValue) + "i,"; // 'i' denotes integer for Influx
    payload += "frequency=" + String(peakFrequency, 2);
    //if (currentEpochMs > 0) payload += " " + String(currentEpochMs);

    // Use the String payload in the post
    int err = client.post("/write?db=seismic&precision=ms", "text/plain", payload);

    if (err == 0) {
      int status = client.responseStatusCode();
      // Only read the body if there is actually an error to report
      if (status != 204) {
        String response = client.responseBody();
        Serial.println("Error: " + response);
      }
    }
    //sendFiberState(systemState);
    // THE FIX: Close the connection so the next loop starts fresh
    client.flush();
    client.stop();
    petTheDog();
    if (Udp.parsePacket()) {
      // We've received a packet, read the data from it
      Udp.read(packetBuffer, NTP_PACKET_SIZE); // read the packet into the buffer
      millisAtRead = (uint64_t)millis();
      // the timestamp starts at byte 40 of the received packet and is four bytes,
      // or two words, long. First, extract the two words:

      unsigned long highWord = word(packetBuffer[40], packetBuffer[41]);
      unsigned long lowWord = word(packetBuffer[42], packetBuffer[43]);
      // combine the four bytes (two words) into a long integer
      // this is NTP time (seconds since Jan 1 1900):
      unsigned long secsSince1900 = highWord << 16 | lowWord;
      // Unix time starts on Jan 1 1970. In seconds, that's 2208988800:
      const unsigned long seventyYears = 2208988800UL;
      // subtract seventy years:
      unsigned long epoch = secsSince1900 - seventyYears;
      epochMilliseconds = (uint64_t)epoch * 1000L;
      
    }
  }
  //Serial.println(millis() - lastUpload);

}