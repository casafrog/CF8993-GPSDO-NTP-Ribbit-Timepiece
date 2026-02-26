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
