// CF8993 GPSDO NTP SERVER
// CasaFrog "Ribbit" Timepiece
// Copyright © 2025 Ted Hyde, CasaFrog Pro Resources LLC  www.casafrog.com
// 30 December 2025 v2_0_8
//
//
//
//
// Buid environment: Microsoft VSCODE 1.106 Copyright (c) 2015 - present Microsoft Corporation
//                   Platform IO Copyright (c) 2014-present PlatformIO <contact@platformio.org>
//
//  Libraries:       Arduino / Espressif-IDF Kernel: SPDX-FileCopyrightText: 2015-2025 Espressif Systems (Shanghai) CO LTD
//                   WT32_ETH01: Copyright © KH. This library is licensed under the GNU General Public License v3.0.
//                   ArduinoJSON: Copyright © 2014-2023, Benoit BLANCHON
//                   LEDController: Copyright © Noa Sakurajin
//                   PubSubClient: Copyright (c) 2008-2020 Nicholas O'Leary
//                   u-Blox-M8: Copyright (c) 2019 Rick MacDonald



/*
NOTES ON WINDOWS SERVERS: The Win10/11 GUI Does NOT always reflect what the w32tm service does.... it is merely a suggestion and actually references different registry values for data.
It does not influence the actual time service or the clock at all. Which is understandably weird and frustrating.

Sometimes it will work, sometimes it won't lt you enter a new DNS name or ip address. If it does, you should be fine.
If not, but you still wnt to try graphical instead of console, go to Control Panel-> clock and region -> Date and Time -> Internet Time (tab) and update it there.

It is unlikely that entering a local domain or ip address in the Time/Date Adjust gui will succeed, so just go right to the console and do it that way.

First, 
      w32tm /config /manualpeerlist:"172.19.4.178" /syncfromflags:manual /update
will set the time server to the above noted ip (change for your system, dns names permitted).

      w32tm /query /peers 
will list and show you the "Reality" of the time service. Again, DO NOT EXPECT THE GUI TO REFLECT REALITY. IT DOES NOT. It will also most likely show time.microsoft.com forever.

Clicking "Resync Now" or using the /resync command in Windows doesn’t necessarily send a standard NTP request immediately. Instead, it:
Checks its own service state and the “last sync time.” If the clock is within acceptable drift limits, it may just report success without sending packets.
The /resync command only triggers a Windows Time Service sync, which can be satisfied internally if the time drift is below threshold.

To force reset the time service and check that traffic is real:
      w32tm /config /manualpeerlist:"172.19.4.178" /syncfromflags:manual /update && net stop w32time && net start w32time && w32tm /stripchart /computer:172.19.4.178 /samples:1 /dataonly

      w32tm /resync /rediscover
      w32tm /query /peers


LINUX (Debian 12)

    apt-get install systemd-timesyncd
    sudo nano /etc/systemd/timesyncd.conf 
        --uncomment the NTP= and add your servers here, space separated. Fallbacks are optional.
    sudo systemctl --now enable systemd-timesyncd.service
    sudo systemctl restart systemd-timesyncd
    sudo timedatectl set-ntp true
    timedatectl status


Checking time, helpful sites: nist.gov or time.is or time.gov
    
*/

/*
  Notes on Data Flow
  1. Our initial data source is the NAV-PVT packet from the UBX. It gets read and parsed into the "nav" struct via the "gps" object.
  2. nav gets pulled apart and assigned to elements of the gpsTime object verbatim. epochSeconds and epochFracSeconds are calculated against the unix epoch and assigned.
  3. gpsTime (epochSeconds and epochfracSeconds) are used to allow an offset to be applied (offsetSeconds) and is then assigned to a mirrored struct of ntpTime.
  4. ntpTime is recalculated so that ntpTime.epochSeconds and epochFracSeconds are in NTP format (in parcicular the fractional) and will include the offset.
  5. ntpTime elements (y/m/d/h/m/s) are recalculated from epochSeconds and re-assigned. fracseconds and nano are reassigned from the internal nanosecond timer.
  6. The internal nanoseconds timer is cleared on every rising edge of 1PPS.
  7. The internal nanosecond timer is used because the uBlox cannot send a calculated 'nav' packet at the risging edge of 1PPS, so when it is queried, it can have some jitter.
      The nano value is accurate for wien it was caluclated, but not at the time of the 1PPS rising edge, so the actual packet availability can be "early or late" for data read.

  8. 10kHz TimePulse2 is used to discipline a 10MHz VCXO, and each of 1PPS, 10kHz (cleaned) and 10MHz (Disciplined, cleaned) are presented for output.
  9. MQTT can be completely disabled via a jumper.
  10. Preferences may be reverted back to default by a jumper/pbutton on powerup.
*/


/*
  Notes on WT32-ETH and hostname - this wrapper manually overrides any hostname attempt, so be sure to edit around line 67 in WebServer_WT32_ETH01_Impl.h
  (can be found in .pio/libdeps/wt32-eth01/WebServer_WT32_EHT01/src)
*/
#define DEBUG_ETHERNET_WEBSERVER_PORT       Serial
#define _ETHERNET_WEBSERVER_LOGLEVEL_       3

#include <Arduino.h>
#include <esp_task_wdt.h>
#include <WebServer_WT32_ETH01.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <PubSubClient.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include "LedController.hpp"
#include <AsyncUDP.h>
#include "u-blox-m8.h"



// ====================SYSTEM GLOBALS======================
//
#define GPS_PORT  Serial1
#define PPS_PIN 15   // GPIO receiving the 1PPS signal for ISRns reset
#define CONFIG_INPUT 2  // manual config clearing request, IO2
#define MQTT_ENABLE_INPUT 36 // enable-disable of MQTT functions. Needs pullup resistor (no internal)
#define FUTURE_INPUT 39 // reserved for a future function. Needs pullup resistor (no internal)
#define MQTT_MAX_PACKET_SIZE 2048

#define LED_DATA 4
#define LED_CLK 12
#define LED_CS 14

bool enableMQTT = true;
String mqttServer = "mqtt-s1.casafrog.com"; // default mqtt server, may be overwritten by preferences during startup.
String mqttPrefix = "time/machines/"; // Topic prefix for MQTT
String ID = "CF-NTP-001";  // Name of our MQTT device, must be unique

#define NTP_UNIX_OFFSET 2208988800
double offsetSeconds = 0; // global resultant time correction value - may be positive or negative!
uint32_t offsetIntSeconds = 0;
uint32_t offsetintFracSeconds = 0;

struct timeData_t
{
  uint8_t numSV;
  double lat;
  double lon;
  double height;
  double pDOP;
  double hAcc;
  double vAcc;
  uint32_t nano;
  uint32_t tacc;
  uint8_t flags;
  uint16_t year;
  uint8_t month, day;
  uint8_t hour, min, sec;
  uint32_t ntpfracsec;  //calculated ntp timestamp fractional seconds (2^-32 units)
  uint8_t valid;
  bool secflag; //flag to flash the colons on led simply on alternate seconds
  uint32_t epochSeconds; // for either gps or ntp use, based upon unix or ntp epochs
  uint32_t epochFracSeconds; // for either gps or ntp use, based upon unix or ntp epochs - decimal fractional seconds
};
timeData_t ntpTime, gpsTime;

struct ntpSeconds_t
{
    uint32_t seconds;
    uint32_t fraction;
};

ublox gps;                      // message parser
navpvt8 nav( gps );             // this defines the UBX-NAV-PVT message

// =================FUNCTION PROTOTYPES (ONLY WHERE REQUIRED)==================================
//
void updateTimeLED(String major);   // prototype
uint64_t getTimerNanoseconds();

// =========================TIME CONVERSION HELPERS=====================
//

bool isLeap(int y)
{
  // Leap year helper
  return (y % 4 == 0 && (y % 100 != 0 || y % 400 == 0));
}


uint32_t daysSinceEpoch(int y, int m, int d)
{
  // Unix Epoch converter
  static const uint16_t daysBeforeMonth[] = {0,31,59,90,120,151,181,212,243,273,304,334};
  uint32_t days = 0;

  for (int year = 1970; year < y; year++)
    days += isLeap(year) ? 366 : 365;

  days += daysBeforeMonth[m - 1];
  if (m > 2 && isLeap(y))
    days++;

  days += d - 1;
  return days;
}

int daysInMonth(int y, int m) 
{
  // helper for days in month
  static const int dim[12] = 
  {
      31,28,31,30,31,30,31,31,30,31,30,31
  };
  if (m == 2 && isLeap(y)) return 29;
  return dim[m - 1];
}

void calendarToUnix(timeData_t* t) 
{
    int64_t days = 0;
    ntpSeconds_t internal;

    for (int y = 1970; y < t->year; y++)
        days += isLeap(y) ? 366 : 365;

    for (int m = 1; m < t->month; m++)
        days += daysInMonth(t->year, m);

    days += (t->day - 1);

    internal.seconds =  days * 86400.0 +
        t->hour * 3600.0 +
        t->min * 60.0 +
        t->sec;

    internal.fraction = getTimerNanoseconds() *100; // transpose in the local nanoseconds, not the original gpsTime nano, but leave gpsTime.nano alone.

    t->epochSeconds = internal.seconds;
    t->epochFracSeconds = internal.fraction;
}

void unixToCalendar(timeData_t* source, timeData_t* dest) 
{
  // source integer and fractional seconds from unix epoch
  int64_t sec = (int64_t)source->epochSeconds;
  uint32_t frac = source->epochFracSeconds;

  dest->nano = frac;

  // Split days / time-of-day
  int64_t days = sec / 86400;
  int64_t rem  = sec % 86400;

  if (rem < 0) 
  {
    rem += 86400;
    days -= 1;
  }

  dest->hour = rem / 3600;
  rem %= 3600;
  dest->min = rem / 60;
  dest->sec = rem % 60;

  // Days → calendar date
  int y = 1970;
  while (true) 
  {
    int dy = isLeap(y) ? 366 : 365;
    if (days >= dy) 
    {
      days -= dy;
      y++;
    } 
    else 
    {
      break;
    }
  }
  dest->year = y;

  int m = 1;
  while (true) 
  {
    int dm = daysInMonth(dest->year, m);
    if (days >= dm) {
        days -= dm;
        m++;
    } 
    else 
    {
      break;
    }
  }

  dest->month = m;
  dest->day = days + 1;

}



void unixToNTP(timeData_t* source, timeData_t* dest) 
{
  //ref: ntp_seconds is: uint32 seconds_since_1900
  //     ntp_fractional is: uint32 fraction_of_second (2^-32 units) - expect 10 digits if sourcing from 9 digit nanoseconds....

  dest->epochSeconds = source->epochSeconds + NTP_UNIX_OFFSET;
  dest->epochFracSeconds = ((uint64_t)source->epochFracSeconds << 32) / 1000000000ULL;
    
} 

double ntpToUnix(const ntpSeconds_t &ntp)
{
  double unixSeconds =
    (double)ntp.seconds - 2208988800.0 +
    (double)ntp.fraction / 4294967296.0;

  return unixSeconds;
}

void applyOffset(int64_t &seconds, int32_t &nanoseconds, double offsetSeconds) 
{
  // Split offset into integer seconds and fractional part
  int64_t offSec = (int64_t)offsetSeconds;
  double offFrac = offsetSeconds - offSec;

  // Handle negative fractional offsets correctly
  if (offFrac < 0) 
  {
    offFrac += 1.0;
    offSec -= 1;
  }

  int64_t offNano = (int64_t)(offFrac * 1e9 + 0.5);

  // Apply
  seconds     += offSec;
  nanoseconds += offNano;

  // Normalize nanoseconds
  if (nanoseconds >= 1000000000) 
  {
    seconds     += nanoseconds / 1000000000;
    nanoseconds %= 1000000000;
  } 
  else if (nanoseconds < 0) 
  {
    int64_t borrow = (-nanoseconds + 999999999) / 1000000000;
    seconds     -= borrow;
    nanoseconds += borrow * 1000000000;
  }
}

// ====================UBLOX COMMUNICATION======================
//


// sendByte and sendPacket are here for abstracting the hardware
void sendByte(byte b)
{
  GPS_PORT.write( b );
}

void sendPacket(byte *packet, byte len)
{
  for (byte i = 0; i < len; i++)
  {
      sendByte(packet[i]);
  }
}

void updateTimeGPS()
{
  // read the (most recent) NAV-PVT packet and parse it. This will happen more frequently than 1PPS (or at least past the rising trigger edge) so that there is
  // an accommodation for the processing time.
  // the result is stored in the timeData struct "gpsTime".
  while(GPS_PORT.available())
  {
    uint8_t c = GPS_PORT.read();
    char *r = (char *)gps.parse( c );

    if( strlen( r ) > 0 )  // the parser will return the name of the message when one is received
    {
      if( strcmp( r, "navpvt8" ) == 0 )
      {    
        gpsTime.month = nav.getmonth();
        gpsTime.day = nav.getday();
        gpsTime.year = nav.getyear();
        gpsTime.hour = nav.gethour();
        gpsTime.min = nav.getminute();
        gpsTime.sec = nav.getsecond();
        gpsTime.nano = nav.getnano();

        // misc data assignments from NAV-PFT frame
        gpsTime.numSV = nav.getnumSV();
        gpsTime.lat = nav.getlat();
        gpsTime.lon = nav.getlon();
        gpsTime.height = nav.getheight();
        gpsTime.pDOP = nav.getpDOP();
        gpsTime.hAcc = nav.gethAcc();
        gpsTime.vAcc = nav.getvAcc();
        gpsTime.tacc = nav.gettacc();
        gpsTime.flags = nav.getflags();
      }
    }
  }
}

void updateTimeNTP()
{
  ntpTime.numSV = gpsTime.numSV;
  ntpTime.lat = gpsTime.lat;
  ntpTime.lon = gpsTime.lon;
  ntpTime.height = gpsTime.height;
  ntpTime.pDOP = gpsTime.pDOP;
  ntpTime.hAcc = gpsTime.hAcc;
  ntpTime.vAcc = gpsTime.vAcc;
  ntpTime.tacc = gpsTime.tacc;
  ntpTime.flags = gpsTime.flags;

  ntpTime.nano = getTimerNanoseconds();
  
  calendarToUnix(&gpsTime); // converts out fixed y/m/d/h/m/s/n and creates epochSeconds/epochFracSeconds in (gpsTime) for later reference.
  
  int64_t tempSec = gpsTime.epochSeconds;         // no offsets here, just sourcing
  int32_t tempNano  = gpsTime.epochFracSeconds;

  applyOffset(tempSec, tempNano, offsetSeconds); // applies timing offset

  gpsTime.epochSeconds = tempSec;       // stash it back now that all work has been done. Although this could have been done with pointers in this version,
  gpsTime.epochFracSeconds = tempNano;  //    this is done to permit additional conversion steps in here if needed.

  unixToNTP(&gpsTime, &ntpTime);

  unixToCalendar(&gpsTime, &ntpTime); // build the ntpTime casual date (y/m/d/h/m/s/f) from the eposh timing
}

void setupGPS()
{
  GPS_PORT.begin(9600, SERIAL_8N1, RXD2, TXD2); 
  while (!GPS_PORT);
  Serial.println("\nStarted Comms for GPS Rx...");

  changeBaudrate( 115200 );  // upgrade UBX baud rate to 115200
  delay( 100 );

  GPS_PORT.begin(115200, SERIAL_8N1, RXD2, TXD2);  // change our hardware serial port to 115200 baud
  delay( 100 );

  disableNmea();      // disable default NMEA GPS message frames
  delay( 100 );

  enableNavPvt();    // enable UBX-NAV-PVT message frames, 1Hz period.
                     // Note - the UBX will send frames at 1Hz, but due to processing, they are slightly delayed from the 1PPS edge, so the reading will happen more often than 1PPS.
  delay( 100 );
  
  Serial.println("Waiting For GPS Lock....");
  while(!digitalRead(PPS_PIN)); // 1PPS was disabled until Survey-In completes, then autostarts, giving us a lock indicator.
  Serial.println("Received GPS Timechain.");
}

void setupGPSFixedModeFromNav()
{
  // Fixed mode gives us more precise timing (receiver is no longer roaming around)
  Serial.println("Changing GPS mode from Nav to Fixed....");

  static uint8_t packet[48];

  int32_t lat = nav.getlat();        // deg * 1e-7
  int32_t lon = nav.getlon();        // deg * 1e-7
  int32_t height = nav.getheight();  // mm (ellipsoid)
  uint32_t fixedAcc = 2000;  // 2 m accuracy (mm) – conservative & safe

  // --- UBX Header ---
  packet[0] = 0xB5;
  packet[1] = 0x62;
  packet[2] = 0x06;   // CFG
  packet[3] = 0x3D;   // TMODE2
  packet[4] = 0x28;   // payload length = 40
  packet[5] = 0x00;

  uint8_t *p = &packet[6];

  // --- Payload ---
  p[0] = 2;    // mode = FIXED
  p[1] = 0;    // reserved
  p[2] = 0;    // flags
  p[3] = 0;    // flags

  memcpy(&p[4],  &lat,    4);  // fixedPosLat
  memcpy(&p[8],  &lon,    4);  // fixedPosLon
  memcpy(&p[12], &height, 4);  // fixedPosHeight (mm)
  memcpy(&p[16], &fixedAcc, 4);// fixedPosAcc (mm)

  memset(&p[20], 0, 20);       // reserved

  // --- Checksum ---
  uint8_t ckA = 0, ckB = 0;
  for (int i = 2; i < 46; i++) 
  {
    ckA += packet[i];
    ckB += ckA;
  }

  packet[46] = ckA;
  packet[47] = ckB;

  sendPacket(packet, sizeof(packet));

  Serial.println("Mode Change Sent....");
}

void setupGPS10kHz()
{
  Serial.println("Configuring 10kHz on TimePulse2");

  uint8_t cfg_timepulse2_10khz[] = 
  {
    0xB5, 0x62, 0x06, 0x31, 0x20, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 
    0x10, 0x27, 0x00, 0x00, 0x10, 0x27, 0x00, 0x00, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 0x80, 0x00, 0x00, 0x00, 
    0x00,0x6F, 0x08, 0x00, 0x00, 0x3E, 0x04,0xB5, 0x62, 0x06, 0x31, 0x01, 0x00, 0x01, 0x39, 0xE6
  };

  sendPacket(cfg_timepulse2_10khz, sizeof(cfg_timepulse2_10khz));
  Serial.println("10kHz config sent.");
}



// =========================HARDWARE TIMERS - 1PPS RESET AND WATCHDOG=====================
#define WDT_TIMEOUT 10  // seconds
hw_timer_t *timer = NULL;

void setupWatchdog()
{
  esp_task_wdt_init(WDT_TIMEOUT, true);
  esp_task_wdt_add(NULL);
}

void IRAM_ATTR ppsISR()
{
  // Reset timer to zero on each 1 PPS edge
  esp_task_wdt_reset();  // feed the watchdog
  ntpTime.secflag = !ntpTime.secflag; // flip the flag for flashing the colons on led display
  timerWrite(timer, 0);
  updateTimeLED("major");
}

void setupISRns()
{
  // "nanosecond" tick counter ISR for the local (100) ns counter
  timer = timerBegin(0, 8, true); // Hardware Timer 0, Prescaler = 8 yields: 80 MHz / 8 = 10 MHz thus 100 ns per tick
  
  timerAlarmDisable(timer); // Free-running timer (no alarm)
  timerStart(timer);

  pinMode(PPS_PIN, INPUT_PULLUP);
  attachInterrupt(PPS_PIN, ppsISR, RISING);
}

uint64_t getTimerNanoseconds()
{
  uint64_t frac_timer =(uint64_t)timerRead(timer);
  return frac_timer;
}

void updateTimeAll()
{
  // substitute the local ns counter since it is 1PPS edge-aware for the gps fractional second counter. We can time-travel using this technique.
  updateTimeGPS();  // this is the raw time from the gps receiver and has no correction
  updateTimeNTP();  // this is a modified time for NTP purposes and may have an offset correction, and updates the fractional seconds to match the internal counter.
  
}



// =========================MAX7219 7 SEGMENT x 8 DIGIT DISPLAY=====================
//
LedController lc;

void updateLEDMessage(String msg)
{
  lc.clearMatrix();

  for (int i = 0; i < msg.length(); i++) 
  {
    char c = msg[i];
    if(i<8)
    {
      lc.setChar(0, 7-i ,c, false);
    }
  }
}

void updateTimeLED(String mode)
{
  // utc_time:  uint8_t hour, min, sec, double fracsec

  if(mode == "frac") // just the fractional part - expected for high-speed update
  {
    uint64_t ntpFraction =getTimerNanoseconds(); // pick up the local nanoseconds for highest accuracy
    uint8_t ntpFracDuplex = ntpFraction/100000; 

    lc.setDigit(0,7-6,ntpFracDuplex / 10,false);
    lc.setDigit(0,7-7,ntpFracDuplex % 10,false);
  }
  else if(mode == "major") // just the hours, minutes, seconds - expected for 1 pps (+/-) updates
  {
    lc.setDigit(0,7-0,(byte)ntpTime.hour / 10,false);
    lc.setDigit(0,7-1,(byte)ntpTime.hour % 10,true);
    lc.setDigit(0,7-2,(byte)ntpTime.min / 10,false);
    lc.setDigit(0,7-3,(byte)ntpTime.min % 10,true);
    lc.setDigit(0,7-4,(byte)ntpTime.sec / 10,false);

    if(ntpTime.secflag)
    {
      lc.setDigit(0,7-5,(byte)ntpTime.sec % 10,true); // flash the seconds colon (or the seconds to frac seconds decimal point)
    }
    else
    {
      lc.setDigit(0,7-5,(byte)ntpTime.sec % 10,false);
    }
  }
  else // including "all" - updates the entire display
  {
    uint16_t ntpFraction =getTimerNanoseconds();
    uint8_t ntpFracDuplex = ntpFraction/100000; 


    lc.setDigit(0,7-0,(byte)ntpTime.hour / 10,false);
    lc.setDigit(0,7-1,(byte)ntpTime.hour % 10,true);
    lc.setDigit(0,7-2,(byte)ntpTime.min / 10,false);
    lc.setDigit(0,7-3,(byte)ntpTime.min % 10,true);
    lc.setDigit(0,7-4,(byte)ntpTime.sec / 10,false);

    if(ntpTime.secflag)
    {
      lc.setDigit(0,7-5,(byte)ntpTime.sec % 10,true); // flash the seconds colon (or the seconds to frac seconds decimal point)
    }
    else
    {
      lc.setDigit(0,7-5,(byte)ntpTime.sec % 10,false);
    }

    lc.setDigit(0,7-6,ntpFracDuplex / 10,false);
    lc.setDigit(0,7-7,ntpFracDuplex % 10,false);
  }
}

void setupLEDDisplay()
{
  lc=LedController(LED_DATA, LED_CLK, LED_CS, 1); //Data , CLK, CS, module count
  lc.activateAllSegments();
  lc.setIntensity(8);
  lc.clearMatrix();
}


//=================PREFERENCES CONFIG=========================
// 

unsigned long mqttPublishInterval = 6000;
long updateInterval = 6000; // this is the actual counter and will get updated/overwritten as needed

// Set defaults so they aren't null.
String cmdTopic, configTopic, dataRawTopic, dataGpsTopic, dataNtpTopic, dataDateTopic, dataTimeTopic, dataLatTopic, dataLonTopic, dataHeightTopic, dataHourTopic, dataMinTopic, \
  dataSecTopic, dataFracTopic, dataNumSVTopic, dataPDOPTopic, dataTaccTopic, dataFlagsTopic, stateIDTopic, stateIPAddrTopic, statestatusTopic, stateconfigTopic, staterestartTopic;

unsigned long lastMsg = 0;

Preferences preferences;

void rebuildTopicStrings()
{
  cmdTopic = mqttPrefix + ID + "/CMD";
  configTopic = mqttPrefix + ID + "/CONFIG";
  dataRawTopic = mqttPrefix + ID + "/DATA/raw";
  dataGpsTopic = mqttPrefix + ID + "/DATA/gpsTime";
  dataNtpTopic = mqttPrefix + ID + "/DATA/ntpTime";
  dataDateTopic = mqttPrefix + ID + "/DATA/date";
  dataTimeTopic = mqttPrefix + ID + "/DATA/time";
  dataLatTopic = mqttPrefix + ID + "/DATA/lat";
  dataLonTopic = mqttPrefix + ID + "/DATA/lon";
  dataHeightTopic = mqttPrefix + ID + "/DATA/height";
  dataHourTopic = mqttPrefix + ID + "/DATA/hour";
  dataMinTopic = mqttPrefix + ID + "/DATA/min";
  dataSecTopic = mqttPrefix + ID + "/DATA/sec";
  dataFracTopic = mqttPrefix + ID + "/DATA/frac";
  dataNumSVTopic = mqttPrefix + ID + "/DATA/numSV";
  dataPDOPTopic = mqttPrefix + ID + "/DATA/pDOP"; 
  dataTaccTopic = mqttPrefix + ID + "/DATA/tAcc"; 
  dataFlagsTopic = mqttPrefix + ID + "/DATA/flags"; 
  stateIDTopic = mqttPrefix + ID + "/STATE/id";
  stateIPAddrTopic = mqttPrefix + ID + "/STATE/IPAddr";
  statestatusTopic = mqttPrefix + ID + "/STATE/status";
  stateconfigTopic = mqttPrefix + ID + "/STATE/config";
  staterestartTopic = mqttPrefix + ID + "/STATE/restart";
}

void setupPreferences()
{
  rebuildTopicStrings(); // initialize strings so they are not null.

  preferences.begin("mqtt-app", false);
  //preferences.clear();    //uncomment to manually nuke the pref file for debug on every startup

  pinMode(CONFIG_INPUT, INPUT_PULLUP);
  if(!digitalRead(CONFIG_INPUT))
  {
    // external config reset request (IO2 by default) - clear preferences.
    preferences.clear();
    Serial.println("Preferences Cleared.");
  }

  String prefDefault = preferences.getString("default", "default");  
  if(prefDefault == "default")
  {
    // there are no preferences set yet as either the nvram is corrupted or this is the first run, so let's set them and recall back
    preferences.clear();
    preferences.putString("default", "no");
    preferences.putString("server", "mqtt-s1.casafrog.com");
    preferences.putString("id", "orphan");
    preferences.putString("mqttPrefix", "time/machines/");
    preferences.putULong("autosend", 5000);
    preferences.putDouble("offsetSeconds", 0);
  } 
    
  // Load (or reload, if first run) the basic preferences
  prefDefault = preferences.getString("default", "null");  
  mqttServer = preferences.getString("server", "null");  
  ID = preferences.getString("id", "null");  
  mqttPrefix = preferences.getString("mqttPrefix", "/time/machines/");  
  mqttPublishInterval = preferences.getULong("autosend", 0); 
  updateInterval = mqttPublishInterval;

  offsetSeconds = preferences.getDouble("offsetSeconds", 0); 
  offsetIntSeconds = (int)offsetSeconds;
  offsetintFracSeconds = int((offsetSeconds-offsetIntSeconds) * 1000000000LL);

  Serial.print("Prefs: Server:");
  Serial.println(mqttServer);
  Serial.print("Prefs: ID:");
  Serial.println(ID);
  Serial.print("Prefs: MQTT Prefix:");
  Serial.println(mqttPrefix);
  Serial.print("Prefs: MQTT Publish Interval:");
  Serial.println(mqttPublishInterval);
  Serial.print("Prefs: Default Config Status:");
  Serial.println(prefDefault);
  Serial.print("Prefs: Offset Seconds:");
  Serial.println(offsetSeconds);

  preferences.end();

  // Rebuild topic strings with the (recently loaded) device ID
  rebuildTopicStrings();
}

//=================TCP, UDP, MQTT Network Setup=========================
// 
WebServer server(80);
WiFiClient ethClient;
PubSubClient client(ethClient);


// NTP port and packet buffer
#define NTP_PORT 123
#define NTP_PACKET_SIZE 48
byte packetBuffer[NTP_PACKET_SIZE];

AsyncUDP udp;

bool cmdReceived = false;
String cmdIncoming = "";

bool configReceived = false;
String configIncoming = "";

JsonDocument configJson;

uint8_t macAddress[6];
  
void testDNSResolution() 
{
  const char* host = mqttServer.c_str(); // The domain to resolve
  IPAddress resolvedIP;

  Serial.print("Attempting to resolve hostname: ");
  Serial.println(host);

  // The WiFi.hostByName function is part of the ESP32 core and works for Ethernet connections too.
  if (WiFi.hostByName(host, resolvedIP)) 
  {
    Serial.print("Resolved IP address for ");
    Serial.print(host);
    Serial.print(": ");
    Serial.println(resolvedIP);
    updateLEDMessage("dns PASS");
    delay(1000);
  } 
  else
  {
    Serial.println("DNS resolution failed!");
    updateLEDMessage("dns FAIL");
    delay(3000);
   
  }
}

//=================UDP - NTP Server=========================
//
void ntpResponse(AsyncUDPPacket packet)
{
    uint8_t packetBuffer[48] = {0};

    // LI=0, VN=4, Mode=4
    packetBuffer[0] = 0b00100100; 
    packetBuffer[1] = 1;       // Stratum 1
    packetBuffer[2] = 4;       // Poll
    packetBuffer[3] = 0xE9;    // Precision

    // Root Delay = 1 ms, Root Dispersion = 1 ms (Windows likes non-zero)
    uint32_t root_val = 0x00010000; // 1 ms in NTP fixed-point
    packetBuffer[4]  = (root_val >> 24) & 0xFF;
    packetBuffer[5]  = (root_val >> 16) & 0xFF;
    packetBuffer[6]  = (root_val >> 8) & 0xFF;
    packetBuffer[7]  = root_val & 0xFF;

    packetBuffer[8]  = (root_val >> 24) & 0xFF;
    packetBuffer[9]  = (root_val >> 16) & 0xFF;
    packetBuffer[10] = (root_val >> 8) & 0xFF;
    packetBuffer[11] = root_val & 0xFF;

    // Reference ID = "GPS\0"
    packetBuffer[12] = 'G';
    packetBuffer[13] = 'P';
    packetBuffer[14] = 'S';
    packetBuffer[15] = 0;

    auto writeNTPTime = [](uint8_t* buf, int off, uint32_t s, uint32_t f) {
        buf[off + 0] = (s >> 24) & 0xFF;
        buf[off + 1] = (s >> 16) & 0xFF;
        buf[off + 2] = (s >> 8) & 0xFF;
        buf[off + 3] = s & 0xFF;
        buf[off + 4] = (f >> 24) & 0xFF;
        buf[off + 5] = (f >> 16) & 0xFF;
        buf[off + 6] = (f >> 8) & 0xFF;
        buf[off + 7] = f & 0xFF;
    };

    // Update GPS time
    updateTimeAll();
    uint32_t recv_sec  = ntpTime.epochSeconds;
    uint32_t recv_frac = ntpTime.epochFracSeconds;

    // Reference Timestamp = strictly before Receive
    writeNTPTime(packetBuffer, 16, recv_sec - 1, 0);

    // Originate Timestamp = copy from client
    memcpy(&packetBuffer[24], &packet.data()[40], 8);

    // Receive Timestamp
    writeNTPTime(packetBuffer, 32, recv_sec, recv_frac);

    // Transmit Timestamp = current time (must be ≥ Receive)
    updateTimeAll();
    uint32_t tx_sec  = ntpTime.epochSeconds;
    uint32_t tx_frac = ntpTime.epochFracSeconds;
    if (tx_sec < recv_sec || (tx_sec == recv_sec && tx_frac < recv_frac)) 
    {
        tx_sec  = recv_sec;
        tx_frac = recv_frac;
    }
    writeNTPTime(packetBuffer, 40, tx_sec, tx_frac);

    // Send the packet
    packet.write(packetBuffer, 48);
}


void setupNTPServer()
{
  if (udp.listen(NTP_PORT)) 
  {
    Serial.print("UDP Server listening on IP: ");
    Serial.println(ETH.localIP());

    // Define the asynchronous callback for receiving packets
    udp.onPacket([](AsyncUDPPacket packet) 
    {
      updateTimeAll();
      ntpResponse(packet); // send the reply
    });
  }
}


//=================MQTT=========================
//
String createTimeDataJson(timeData_t* t)
{ 
  JsonDocument dataJson;
  dataJson["numSV"] = t->numSV;
  dataJson["lat"] = t->lat;
  dataJson["lon"] = t->lon;
  dataJson["height"] = t->height;
  dataJson["pDOP"] = t->pDOP;
  dataJson["hAcc"] = t->hAcc;
  dataJson["vAcc"] = t->vAcc;
  dataJson["nano"] = t->nano;
  dataJson["tacc"] = t->tacc;
  dataJson["flags"] = t->flags;
  dataJson["year"] = t->year;
  dataJson["month"] = t->month;
  dataJson["day"] = t->day;
  dataJson["hour"] = t->hour;
  dataJson["min"] = t->min;
  dataJson["sec"] = t->sec;
  dataJson["ntpfracsec"] = t->ntpfracsec;
  dataJson["valid"] = t->valid;
  dataJson["secflag"] = t->secflag;
  dataJson["epochSeconds"] = t->epochSeconds;
  dataJson["epochFracSeconds"] = t->epochFracSeconds;

  String dataJsonString;
  serializeJson(dataJson, dataJsonString);
  //Serial.println(dataJsonString);
  return dataJsonString;
}

void updateMQTTData()
{
  String hour = (ntpTime.hour   < 10 ? "0" : "") + String(ntpTime.hour);
  String min = (ntpTime.min   < 10 ? "0" : "") + String(ntpTime.min);
  String sec = (ntpTime.sec   < 10 ? "0" : "") + String(ntpTime.sec);
  String time = hour +":"+ min +":"+ sec;
  String date = String(ntpTime.year) +"-"+ (ntpTime.month < 10 ? "0" : "") + String(ntpTime.month) +"-"+ (ntpTime.day   < 10 ? "0" : "") + String(ntpTime.day);
  String raw = date +"  "+ time;
 
  client.publish(dataRawTopic.c_str(), raw.c_str());
  client.publish(dataDateTopic.c_str(), date.c_str());
  client.publish(dataTimeTopic.c_str(), time.c_str());
  client.publish(dataLatTopic.c_str(), String(ntpTime.lat).c_str());
  client.publish(dataLonTopic.c_str(), String(ntpTime.lon).c_str());
  client.publish(dataHeightTopic.c_str(), String(ntpTime.height).c_str());
  client.publish(dataHourTopic.c_str(), hour.c_str());
  client.publish(dataMinTopic.c_str(), min.c_str());
  client.publish(dataSecTopic.c_str(), sec.c_str());
  client.publish(dataFracTopic.c_str(), String(ntpTime.nano).c_str());
  client.publish(dataNumSVTopic.c_str(), String(ntpTime.numSV).c_str());
  client.publish(dataPDOPTopic.c_str(), String(ntpTime.pDOP).c_str());
  client.publish(dataTaccTopic.c_str(), String(ntpTime.tacc).c_str());
  client.publish(dataFlagsTopic.c_str(), String(ntpTime.flags).c_str());

  //Create json from gpsTime and ntpTime and send it as DATA subtopics
  String gpsJson = createTimeDataJson(&gpsTime);
  String ntpJson = createTimeDataJson(&ntpTime);
  Serial.println(dataGpsTopic);

  if (client.setBufferSize(2048)) 
  {
    //Serial.println("Buffer size set successfully.");
  } 
  else 
  {
    Serial.println("Failed to set buffer size.");
  }
  client.publish(dataGpsTopic.c_str(), gpsJson.c_str()); 
  client.publish(dataNtpTopic.c_str(), ntpJson.c_str()); 
}

void updateMQTTConfig()
{
  rebuildTopicStrings();  // Rebuild topic strings with the (updated) device ID

  client.publish(stateIDTopic.c_str(), ID.c_str());
  client.publish(stateIPAddrTopic.c_str(), ETH.localIP().toString().c_str());
  client.publish(statestatusTopic.c_str(), String(ntpTime.valid).c_str());

  // Prepare the Json string for config topic
  configJson["server"] = mqttServer;
  configJson["ID"] = ID;
  configJson["mqttPrefix"] = mqttPrefix;
  configJson["mqttPublishInterval"] = mqttPublishInterval;
  configJson["offsetSeconds"] = offsetSeconds;
  String configJsonString;
  serializeJson(configJson, configJsonString);
  Serial.println(configJsonString);
  client.publish(stateconfigTopic.c_str(), configJsonString.c_str()); 
}


void callbackMQTT(char* topic, byte* payload, unsigned int length) 
{
  rebuildTopicStrings();
  // Command received
  Serial.print("Message received [");
  Serial.print(topic);
  Serial.println("] ");
  
  String incomingPayload = "";
  for (int i = 0; i < length; i++) 
  {
    incomingPayload += (char)payload[i];
  }

  if (strcmp(topic, cmdTopic.c_str()) == 0)
  {
    Serial.println("COMMAND - SENDING DATA UPDATE");
    updateMQTTData();
  }

  if (strcmp(topic, configTopic.c_str()) == 0)
  {
    Serial.println("CONFIG");
    configReceived = true;
    configIncoming = incomingPayload;
    Serial.println(configIncoming);
  }
}

void reconnectMQTT()
{
  // Loop until we're reconnected
  while (!client.connected())
  {
    Serial.print("Attempting MQTT connection to ");
    Serial.print(mqttServer);
    client.setServer(mqttServer.c_str(), 1883);

    // Attempt to connect
    if (client.connect(ID.c_str(), "", ""))
    {
      Serial.println("...connected");

      // Subscribe to the command topic
      rebuildTopicStrings();
      Serial.print("Subscribing: ");
      Serial.print(configTopic);
      Serial.print("   ");
      Serial.println(cmdTopic);
      client.subscribe(configTopic.c_str());
      client.subscribe(cmdTopic.c_str());

    }
    else
    {
      Serial.print("...failed, rc=");
      Serial.print(client.state());
      Serial.println(" try again in 5 seconds");

      // Wait 5 seconds before retrying
      delay(5000);
    }
  }

  // Prepare the Json string for config topic
  configJson["server"] = mqttServer;
  configJson["ID"] = ID;
  configJson["mqttPrefix"] = mqttPrefix;
  configJson["mqttPublishInterval"] = mqttPublishInterval;
  configJson["offsetSeconds"] = offsetSeconds;
  String configJsonString;
  serializeJson(configJson, configJsonString);
  //Serial.println(configJsonString);
  //Serial.println(stateconfigTopic);
  client.publish(stateconfigTopic.c_str(), configJsonString.c_str()); 
}

void processMQTTConfig()
{
  // An inbound MQTT config change (CONFIG) has been received, and needs to be processed.

  Serial.println("Processing New Config");
  configReceived = false; // set the loop-polling (status) to false

  Serial.println(configIncoming);
  DeserializationError error = deserializeJson(configJson, configIncoming);
 
  if (configJson["server"].is<JsonVariant>() && configJson["ID"].is<JsonVariant>() && configJson["mqttPublishInterval"].is<JsonVariant>() && configJson["mqttPrefix"].is<JsonVariant>() && configJson["offsetSeconds"].is<JsonVariant>())
  {
    String temp_mqttServer = configJson["server"];
    String temp_ID = configJson["ID"];
    String temp_mqttPrefix = configJson["mqttPrefix"];
    unsigned long temp_mqttPublishInterval = configJson["mqttPublishInterval"];
    double temp_offsetSeconds = configJson["offsetSeconds"];

    // Store the updated config parameters to nvram using Preferences functions.
    preferences.begin("mqtt-app", false);
    preferences.clear();
    preferences.putString("default", "no");
    preferences.putString("server", temp_mqttServer);
    preferences.putString("id", temp_ID);
    preferences.putString("mqttPrefix", temp_mqttPrefix);
    preferences.putULong("autosend", temp_mqttPublishInterval);
    preferences.putDouble("offsetSeconds", temp_offsetSeconds);

        
    mqttServer = preferences.getString("server", "mqtt-s1.casafrog.com");  
    ID = preferences.getString("id", "orphan");  
    mqttPrefix = preferences.getString("mqttPrefix", "time/machines/");  
    mqttPublishInterval = preferences.getULong("autosend", 0);
    updateInterval = mqttPublishInterval;

    offsetSeconds = preferences.getDouble("offsetSeconds", 0);
    offsetIntSeconds = (int)offsetSeconds;
    offsetintFracSeconds = int((offsetSeconds-offsetIntSeconds) * 1000000000LL);

    Serial.print("Prefs: Server:");
    Serial.println(mqttServer);
    Serial.print("Prefs: ID:");
    Serial.println(ID);
    Serial.print("Prefs: MQTT Prefix:");
    Serial.println(mqttPrefix);
    Serial.print("Prefs: MQTT Publish Interval:");
    Serial.println(mqttPublishInterval);
    Serial.print("Prefs: Offset Seconds:");
    Serial.println(offsetSeconds);

    preferences.end();
    
    rebuildTopicStrings();  // Rebuild topic strings with the (updated) device ID

    configIncoming = "";
    // Force a disconnect and reconnect using (updated) config info
    client.disconnect();
    reconnectMQTT();
  }
  else
  {
    Serial.println("New Config Invalid - No Changes Made.");
  }
}

void setupMQTT()
{
  rebuildTopicStrings();  // Rebuild topic strings with the (updated) device ID

  client.setServer(mqttServer.c_str(), 1883); // expect a lot of c_str now; the default variable storage is String, this library wants char*...
  client.setCallback(callbackMQTT);

  if (!client.connected()) 
  {
    reconnectMQTT();
  }

  // Publish a minimal config/status update
  client.publish(stateIDTopic.c_str(), ID.c_str());
  client.publish(stateIPAddrTopic.c_str(), ETH.localIP().toString().c_str());
  client.publish(staterestartTopic.c_str(), "1", true); // a loggable flag for checking system restarts
  client.loop();

  Serial.print("Restart MQTT Sent:");
  Serial.println(staterestartTopic);

  // Allow the hardware to sort itself out
  delay(3500);

  // Prepare the Json string for config topic
  configJson["server"] = mqttServer;
  configJson["ID"] = ID;
  configJson["mqttPrefix"] = mqttPrefix;
  configJson["mqttPublishInterval"] = mqttPublishInterval;
  configJson["offsetSeconds"] = offsetSeconds;

  String configJsonString;
  serializeJson(configJson, configJsonString);
  //Serial.println(configJsonString);
  //Serial.println(stateconfigTopic);
  client.publish(stateconfigTopic.c_str(), configJsonString.c_str()); 
  client.publish(staterestartTopic.c_str(), "0", true); // a loggable flag for checking system restarts
  // Return the current config back to MQTT as a json blob as STATE/CONFIG
}


// =========================DEBUGGING HELPERS=====================
//
void debugDisplayTime()
{
  // serial monitor debugging for tracking time update stages
  Serial.print( ntpTime.hour );
  Serial.print( ":" );
  Serial.print( ntpTime.min );
  Serial.print( ":" );
  Serial.print( ntpTime.sec );
  Serial.print( "." );
  Serial.println( ntpTime.ntpfracsec, 9 );
  Serial.println("");

  Serial.printf("NTP seconds: %lu  ", ntpTime.sec);
  Serial.printf("NTP fraction: %lu\n", ntpTime.ntpfracsec);

  Serial.printf("GPS seconds: %lu  ", gpsTime.sec);
  Serial.printf("GPS fraction: %lu\n", gpsTime.ntpfracsec);
  
  updateTimeLED("all");
}


// =========================SYSTEM SETUP=====================
//
void setup()
{
  Serial.begin(115200);
  while (!Serial);
  Serial.println("\nStartup...");

  setupLEDDisplay();
  updateLEDMessage("Startup");
  delay(2000);

  updateLEDMessage("CasaFrog");
  delay(1000);
  updateLEDMessage("Ribbit");
  delay(1000);
  updateLEDMessage("version");
  delay(1000);
  updateLEDMessage("02_00_08");
  delay(2000);
  
  updateLEDMessage("Load Prf");
  setupPreferences();
  delay(1000);

  updateLEDMessage("Cfg GPS");
  setupGPS();

  updateLEDMessage("GPS LK1");
  delay(1000);

  updateLEDMessage("GPS Fix");
  setupGPSFixedModeFromNav();
  delay(1000);

  updateLEDMessage("GPS OSC");
  setupGPS10kHz();
  delay(1000);

  updateLEDMessage("Cfg Eth");
  Serial.println("\nStarting Ethernet Interface...");

  WT32_ETH01_onEvent();
  //bool begin(uint8_t phy_addr=ETH_PHY_ADDR, int power=ETH_PHY_POWER, int mdc=ETH_PHY_MDC, int mdio=ETH_PHY_MDIO, 
  //           eth_phy_type_t type=ETH_PHY_TYPE, eth_clock_mode_t clk_mode=ETH_CLK_MODE);

  ETH.begin(ETH_PHY_ADDR, ETH_PHY_POWER, ETH_PHY_MDC, ETH_PHY_MDIO, ETH_PHY_TYPE, ETH_CLK_MODE);
  delay(1000);

  WT32_ETH01_waitForConnect(); //we expect a DHCP server attached here providing either a dynamic IP or a reservation.
  ETH.macAddress(macAddress);
  Serial.print("MAC Address: ");
  Serial.println(ETH.macAddress());

  updateLEDMessage("Eth OK");
  String ip = ETH.localIP().toString();
  Serial.print("IP Address: ");
  Serial.println(ip);
  Serial.println("");
  
  for (int t=0; t<ip.length()-7; t++)
  {
    String msg = ip.substring(t,t+8);
    updateLEDMessage(msg);
    delay(1000);
  }
  
  delay(1000);

  pinMode(MQTT_ENABLE_INPUT, INPUT_PULLUP);
  if(digitalRead(MQTT_ENABLE_INPUT))
  {
    Serial.println("MQTT Enabled");
    enableMQTT = true;

  }
  else
  {
    Serial.println("MQTT Disabled");
    enableMQTT = false;
  }

  if(enableMQTT)
  {
    
    testDNSResolution();

    updateLEDMessage("Cfg mqtt");
    setupMQTT();
    updateMQTTConfig();
    delay(1000);

  }
  else
  {
    updateLEDMessage("mqtt off");
    delay(1000);
  }

  updateLEDMessage("Cfg nTP");
  setupNTPServer();
  delay(1000);

  updateLEDMessage("Ready.");
  delay(2000);

  setupISRns();
 
  setupWatchdog();

}


// =========================SYSTEM EXECUTION LOOP=====================
//
void loop()
{
  esp_task_wdt_reset();
  updateTimeAll();

  updateTimeLED("frac");
  delay(10);

  if(enableMQTT)
  {
    if (!client.connected()) 
    {
      reconnectMQTT();
    }

    if(configReceived)
    {
      processMQTTConfig();
    }

    if(mqttPublishInterval > 0)
    {
      if(updateInterval <=0)
      {
        updateMQTTData();
        delay(100);
        updateMQTTConfig();
        updateInterval = mqttPublishInterval;
        Serial.println("*");
      }
      else
      {
        updateInterval --;
      }
    }
    client.loop();
  }
}







