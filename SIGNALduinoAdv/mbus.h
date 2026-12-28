/*** copyright ***
*
* Originally initiated by D.Tostmann
* Inspired by code from TI.com AN
* License: GPL v2
*
* kaihs 2018: add support for WMBUS type C reception
* Ralf9 2022: rf_mbus.c (culfw) in mbus.h umbenannt und fuer den SIGNALDuino angepasst und erweitert
* Ralf9 11.1.2025 update
*/

#ifndef _MBUS_H
#define _MBUS_H

#include <Arduino.h>
#include "cc1101.h"
#include "tools.h"
#include "output.h"

#include "mbus_defs.h"
#include "mbus_packet.h"
#include "mbus_manchester.h"
#include "mbus_3outof6.h"

#define MSG_START char(0x2)
#define MSG_END char(0x3)
#define maxSendEcho 100

extern String cmdstring;
extern uint8_t radionr;
extern volatile bool blinkLED;
extern bool LEDenabled;
extern bool FSKdebug;

void mbus_init(uint8_t ccN);
void mbus_task(uint16_t Boffs_ccN);
void mbus_send(int8_t startdata);

// Buffers
uint8 MBpacket[291];
uint8 MBbytes[584];

#define WMBUS_NONE 0

#define RX_FIFO_THRESHOLD         0x07
#define RX_FIFO_START_THRESHOLD   0x00
#define RX_FIFO_SIZE              64
#define RX_OCCUPIED_FIFO          32    // Occupied space
#define RX_AVAILABLE_FIFO         32    // Free space

#define FIXED_PACKET_LENGTH       0x00
#define INFINITE_PACKET_LENGTH    0x02
#define INFINITE                  0
#define FIXED                     1
#define MAX_FIXED_LENGTH          256

#define RX_STATE_ERROR            3

typedef struct RXinfoDescr {
    uint8  lengthField;         // The L-field in the WMBUS packet
    uint16 length;              // Total number of bytes to to be read from the RX FIFO
    uint16 bytesLeft;           // Bytes left to to be read from the RX FIFO
    uint8 *pByteIndex;          // Pointer to current position in the byte array
    uint32_t startMillis;       // millis() bei Sync-Erkennung (Fix Paketende-Wettrennen)
    uint8 format;               // Infinite or fixed packet mode
    uint8 complete;             // Packet received complete
    uint8 mode;                 // S-mode or T-mode
    uint8 framemode;            // C-mode or T-mode frame
    uint8 frametype;            // Frame type A or B when in C-mode
    uint8 state;
    uint8 freqest;              // FREQEST (Frequenzablage) beim Paketbeginn, fuer Diagnose
} RXinfoDescr;



#define TX_FIFO_THRESHOLD       0x07
#define TX_OCCUPIED_FIF0        32    // Occupied space
#define TX_AVAILABLE_FIFO       32    // Free space
#define TX_FIFO_SIZE            64

#define FIXED_PACKET_LENGTH     0x00
#define INFINITE_PACKET_LENGTH  0x02
#define INFINITE                0
#define FIXED                   1
#define MAX_FIXED_LENGTH        256

#define TX_OK                   0
#define TX_LENGTH_ERROR         1
#define TX_TO_IDLE1_ERROR       2
//#define TX_FLUSH_ERROR          4
#define TX_UNDERFLOW_ERROR      8
#define TX_TO_IDLE2_ERROR      16

#define TX_TOO_SHORT_OR_NOEND_ERROR 250
#define TX_NO_HEX_ERROR             251
#define TX_UNKNOWN_MODE_ERROR       252

// Struct. used to hold information used for TX
typedef struct TXinfoDescr {
    uint16 bytesLeft;           // Bytes left that are to be written to the TX FIFO
    uint8 *pByteIndex;          // Pointer to current position in the byte array
    uint8  format;              // Infinite or fixed length packet mode
    uint8  complete;            // Packet Send
} TXinfoDescr;

// Various test settings
#define CC1100_TEST2            0x2C
#define CC1100_TEST1            0x2D
#define CC1100_TEST0            0x2E

uint8_t mbus_mode = WMBUS_NONE;
RXinfoDescr RXinfo;
TXinfoDescr TXinfo;

// Diagnose (Reinhard-M): Frequenzablage je Telegramm und Meldung verworfener Pakete
// - gueltige Telegramme: zusaetzliches Feld ";F=xx;" (FREQEST, Zweierkomplement, 1 LSB = 26 MHz/2^14 = 1,587 kHz)
// - verworfene Pakete:   eigene Zeile "MNE;E=<Grund>;L=<erwartete Laenge>;F=xx;R=xx;Q=xx;"
//   Grund: 1 = 3-aus-6-Fehler im Laengenbyte, 2 = C-Mode-Rahmen ungueltig (1 und 2 nur bei Pegel > -85 dBm),
//          3 = Paket zu lang fuer Puffer,
//          4 = Dekodier-/CRC-Fehler im Paket (dann zusaetzlich S=<rxStatus>), 5 = Zeitueberschreitung (>100 ms)
//          6 = Paket verpasst: der CC1101 hat RX verlassen, ohne dass der Sync bemerkt wurde (Schleife zu langsam?).
//              Gemeldet nur, wenn die ersten Bytes im FIFO ein gueltiges Laengenbyte ergeben; dazu M=<MARCSTATE>
//              und X=<Anzahl solcher Faelle ohne gueltiges Laengenbyte seit der letzten Meldung>.
//          7 = Paket in Zustand 3 abgebrochen (bisher ohne Meldung verworfen), dazu B=<restliche Bytes>
//              (seit dem Fix fuer L = 33, 64, 95, ... nicht mehr erreichbar; bleibt als Absicherung)
// Zusaetzlich in MN- und MNE-Zeilen: G=<laengste Pause zwischen zwei mbus_task-Aufrufen in us seit der letzten Zeile>
//          8 = Traeger ohne Sync: Der CC1101 hat einen Traeger erkannt (PKTSTATUS.CS, Pegel ueber der Carrier-Sense-
//              Schwelle), aber kein Sync-Wort, bevor der Traeger wieder verschwand. Gemeldet nur, wenn der hoechste Pegel
//              waehrend des Traegers ueber -85 dBm lag. Dazu D=<Dauer in us zwischen der ersten und der ersten Abfrage
//              ohne Traeger>, P=<Anzahl Abfragen mit Traeger>, R=<hoechster Pegel>, X=<Anzahl schwaecherer Faelle seit
//              der letzten Meldung>. Abgefragt wird nur bei jedem mbus_task-Aufruf; Aufloesung daher etwa G.
// In MN-Zeilen zusaetzlich C=<us vom ersten Bemerken des Traegers bis zum Sync>; C=0: Traeger erst mit dem Sync bemerkt.
#define CC1101_FREQEST_REG 0x32
#define CC1101_LQI_REG     0x33
#define CC1101_RXBYTES_REG 0x3B

static uint32_t mbLastCallUs = 0;   // Zeitpunkt des letzten mbus_task-Aufrufs (STM32: CPU-Takte, sonst us)
static uint32_t mbMaxGapUs = 0;     // laengste Pause zwischen zwei Aufrufen seit der letzten Meldung
static uint16_t mbMissNoise = 0;    // Grund-6-Faelle ohne gueltiges Laengenbyte (Rauschen) seit der letzten Meldung
#define CC1101_PKTSTATUS_REG 0x38
#define PKTSTATUS_CS 0x40
static bool     trAktiv = false;    // Traeger (CS) bei der letzten Abfrage gesehen, noch kein Sync
static uint32_t trStart = 0;        // Zeitpunkt der ersten Abfrage mit Traeger (wie mbLastCallUs: STM32 Takte, sonst us)
static int8_t   trMaxRssi = -128;   // hoechster Rohwert RSSI (vorzeichenbehaftet) waehrend des Traegers
static uint16_t trAbfragen = 0;     // Anzahl Abfragen mit Traeger
static uint32_t trSyncUs = 0;       // fuer die MN-Zeile: us vom ersten Bemerken des Traegers bis zum Sync
static uint16_t trSchwach = 0;      // Grund-8-Faelle mit Pegel <= -85 dBm seit der letzten Meldung

// Diagnose Ringpuffer (Reinhard-M, 24.12.2026): fortlaufende Aufzeichnung dessen, was mbus_task bei jedem Aufruf sieht.
// Aufeinanderfolgende Aufrufe mit gleichem Bild werden zu einem Eintrag zusammengefasst. Neuer Eintrag, sobald sich
// RXinfo.state, MARCSTATE, PKTSTATUS Bit3 (Sync gefunden) / Bit2 (GDO2) oder die Pegelstufe aendert
// (Stufe 0 bis -92 dBm, darueber je 4 dB eine Stufe; Stufenwechsel erst 2 dB jenseits der Grenze, damit Pendeln um
// eine Grenze keine neuen Eintraege erzeugt, 27.12.; ab 28.12. Wechsel auf die hoechste Stufe, deren Grenze um 2 dB
// ueberschritten ist - vorher blieb ein starkes Signal knapp ueber einer Grenze ganz ohne Stufenwechsel),
// sonst als Lebenszeichen alle 250 ms.
// (PKTSTATUS CS ist schon bei Rauschen von etwa -100 dBm fast immer gesetzt, gemessen 24.12.: taugt nicht als Merkmal.)
// Je Eintrag: T Zeit in us beim ersten Aufruf (laufend aufsummiert, laeuft nach ~71 min ueber), G laengste Pause
// zwischen zwei Aufrufen in us (max. 65535), S PKTSTATUS, M MARCSTATE, R hoechster RSSI-Rohwert, Z RXinfo.state,
// N Anzahl Aufrufe (max. 65535), F FREQEST beim letzten Aufruf des Eintrags (Zweierkomplement, 1 LSB = 1,587 kHz, 27.12.).
// Befehl "Y": Puffer einfrieren und ausgeben. Antwort "MY;T=<jetzt us>;N=<Eintraege>;", danach je mbus_task-Aufruf
// eine Zeile "MY;I=<Index>;D=<4 Eintraege hex: TTTTTTTT GGGG SS MM RR ZZ NNNN FF>;" und zum Schluss "MY;E;".
// Waehrend der Ausgabe wird nicht aufgezeichnet; der Empfang laeuft normal weiter.
// Ab 28.12.: hoechstens eine Zeile alle RING_ZEILE_US (Dauerausgabe mit 115200 Baud verlor in der ESP8266-Bridge
// einzelne Bytes, gemessen 27./28.12.). Nicht-USB-Varianten haengen an MN-Zeilen und an "MY;E;" eine Zeile mit
// Leerzeichen an (mbus_fuell), weil die ESP8266-Bridge die letzten Bytes sonst bis zur naechsten Ausgabe zurueckhaelt
// (gemessen 27.12.: bis 10,7 s; Telegramme bis 4,6 s verspaetet).
#define RING_N 400
#define RING_HB_US 250000UL
#define RING_ZEILE 4
#define RING_ZEILE_US 30000UL
struct __attribute__((packed)) RingEintrag { uint32_t t; uint16_t g; uint8_t s; uint8_t m; uint8_t r; uint8_t z; uint16_t n; uint8_t f; };
static RingEintrag ring[RING_N];
static uint16_t ringPos = 0;        // naechster Schreibplatz
static uint16_t ringAnz = 0;        // gueltige Eintraege
static uint32_t ringT = 0;          // laufende Zeit in us
static uint16_t ringSchl = 0xFFFF;  // Merkmale des laufenden Eintrags (0xFFFF = keiner)
static uint8_t  ringStufe = 0;      // aktuelle Pegelstufe (mit Hysterese)
static bool     ringAus = false;    // true: eingefroren (Ausgabe laeuft)
static int16_t  ringAusIdx = -1;    // naechster auszugebender Eintrag (relativ zum aeltesten)
static uint32_t ringAusLetzt = 0;   // Zeit der letzten ausgegebenen Zeile (Drosselung)

static void mbus_fuell() {          // Fuellzeile, damit die ESP8266-Bridge die vorige Zeile sofort weitergibt
#ifndef USBCON
    MSG_PRINT(F("                                                                "));
    MSG_PRINT("\n");
#endif
}

void mbus_ring_ausgabe_start() {    // Befehl "Y"
    ringAus = true;
    ringAusIdx = 0;
    ringAusLetzt = ringT;
    MSG_PRINT(F("MY;T="));
    MSG_PRINT(ringT);
    MSG_PRINT(F(";N="));
    MSG_PRINT(ringAnz);
    MSG_PRINTLN(F(";"));
}

static void mbus_ring_hex(uint32_t v, uint8_t bytes) {
    while (bytes--) cc1101::printHex2((uint8_t)(v >> (8 * bytes)));
}

static void mbus_ring_schritt(uint32_t gapUs) {
    if (ringAus) {   // eine Zeile je Aufruf ausgeben, hoechstens alle RING_ZEILE_US
        if ((uint32_t)(ringT - ringAusLetzt) < RING_ZEILE_US) return;
        ringAusLetzt = ringT;
        if (ringAusIdx >= (int16_t)ringAnz) {
            MSG_PRINTLN(F("MY;E;"));
            mbus_fuell();
            ringAus = false;
            ringAusIdx = -1;
            ringSchl = 0xFFFF;   // nach der Ausgabe neuen Eintrag beginnen
            return;
        }
        uint16_t erster = (ringPos + RING_N - ringAnz) % RING_N;
        MSG_PRINT(F("MY;I="));
        MSG_PRINT(ringAusIdx);
        MSG_PRINT(F(";D="));
        for (uint8_t k = 0; k < RING_ZEILE && ringAusIdx < (int16_t)ringAnz; k++, ringAusIdx++) {
            const RingEintrag &e = ring[(erster + ringAusIdx) % RING_N];
            mbus_ring_hex(e.t, 4); mbus_ring_hex(e.g, 2);
            cc1101::printHex2(e.s); cc1101::printHex2(e.m); cc1101::printHex2(e.r); cc1101::printHex2(e.z);
            mbus_ring_hex(e.n, 2); cc1101::printHex2(e.f);
            if (k < RING_ZEILE - 1) MSG_PRINT(F(" "));
        }
        MSG_PRINTLN(F(";"));
        return;
    }
    uint8_t s = cc1101::readReg(CC1101_PKTSTATUS_REG, CC1101_STATUS);
    uint8_t r = cc1101::getRSSI();
    uint8_t m = cc1101::getMARCSTATE();
    uint8_t f = cc1101::readReg(CC1101_FREQEST_REG, CC1101_STATUS);
    int8_t ri = (int8_t)r;
    uint8_t roh = ri > -36 ? (uint8_t)((ri + 36) / 8 + 1) : 0;   // -36 roh = -92 dBm, 8 roh = 4 dB
    // Hysterese 2 dB (4 roh): Stufe k >= 1 beginnt bei roh > -36 + 8 * (k - 1)
    if (roh > ringStufe) {   // hoechste Stufe nehmen, deren Untergrenze um 2 dB ueberschritten ist
        uint8_t k = roh;
        while (k > ringStufe && (int16_t)ri < -35 + 8 * ((int16_t)k - 1) + 4) k--;
        ringStufe = k;
    } else if (roh < ringStufe) {
        if ((int16_t)ri <= -36 + 8 * ((int16_t)ringStufe - 1) - 4) ringStufe = roh;
    }
    uint8_t stufe = ringStufe;
    uint16_t schl = ((uint16_t)(RXinfo.state & 3) << 14) | ((uint16_t)(m & 0x1F) << 9) | ((uint16_t)(s & 0x0C) << 5) | (stufe & 0x1F);
    if (ringSchl != 0xFFFF && ringAnz) {
        RingEintrag &a = ring[(ringPos + RING_N - 1) % RING_N];
        if (schl == ringSchl && (uint32_t)(ringT - a.t) < RING_HB_US) {   // gleiches Bild: laufenden Eintrag fortschreiben
            if (gapUs > a.g) a.g = gapUs > 0xFFFF ? 0xFFFF : (uint16_t)gapUs;
            if (ri > (int8_t)a.r) a.r = r;
            if (a.n < 0xFFFF) a.n++;
            a.f = f;
            return;
        }
    }
    RingEintrag &e = ring[ringPos];
    e.t = ringT;
    e.g = gapUs > 0xFFFF ? 0xFFFF : (uint16_t)gapUs;
    e.s = s; e.m = m; e.r = r; e.z = RXinfo.state; e.n = 1; e.f = f;
    ringPos = (ringPos + 1) % RING_N;
    if (ringAnz < RING_N) ringAnz++;
    ringSchl = schl;
}

static uint32_t mbus_jetzt() {
   #if defined(ARDUINO_ARCH_STM32)
    return DWT->CYCCNT;
   #else
    return micros();
   #endif
}
static uint32_t mbus_us(uint32_t von, uint32_t bis) {
   #if defined(ARDUINO_ARCH_STM32)
    return (uint32_t)(bis - von) / (SystemCoreClock / 1000000);
   #else
    return (uint32_t)(bis - von);
   #endif
}

static void mbus_print_gap() {
    MSG_PRINT(F(";G="));
    MSG_PRINT(mbMaxGapUs);
    mbMaxGapUs = 0;
}

static void mbus_report_error(uint8_t grund, uint16_t status) {
    uint8_t rssi = cc1101::getRSSI();
    // Fehler im Laengenbyte bzw. ungueltige Rahmen (Grund 1/2) entstehen meist durch Rauschen, das zufaellig
    // das Sync-Wort trifft (rund einmal pro Sekunde). Nur melden, wenn ein echtes Signal anliegt (> -85 dBm).
    if (grund <= 2 && (int8_t)rssi <= -22) {
        return;
    }
    MSG_PRINT(MSG_START);
    MSG_PRINT(F("MNE;E="));
    MSG_PRINT(grund);
    if (grund == 4) {
        MSG_PRINT(F(";S="));
        MSG_PRINT(status);
    } else if (grund == 6) {
        MSG_PRINT(F(";M="));
        cc1101::printHex2((uint8_t)status);
        MSG_PRINT(F(";X="));
        MSG_PRINT(mbMissNoise);
        mbMissNoise = 0;
    } else if (grund == 7) {
        MSG_PRINT(F(";B="));
        MSG_PRINT(status);
    }
    if (grund == 8) {
        MSG_PRINT(F(";D="));
        MSG_PRINT(mbus_us(trStart, mbus_jetzt()));
        MSG_PRINT(F(";P="));
        MSG_PRINT(trAbfragen);
        MSG_PRINT(F(";X="));
        MSG_PRINT(trSchwach);
        trSchwach = 0;
        rssi = (uint8_t)trMaxRssi;   // hoechster Pegel waehrend des Traegers statt des aktuellen
    }
    MSG_PRINT(F(";L="));
    MSG_PRINT(RXinfo.length);
    MSG_PRINT(F(";F="));
    cc1101::printHex2(RXinfo.freqest);
    MSG_PRINT(F(";R="));
    cc1101::printHex2(rssi);
    MSG_PRINT(F(";Q="));
    cc1101::printHex2(cc1101::readReg(CC1101_LQI_REG, CC1101_STATUS));
    mbus_print_gap();
    MSG_PRINT(F(";"));
    MSG_PRINT(MSG_END);
    MSG_PRINT("\n");
}


void mbus_init(uint8_t ccN) {
    if (ccN == 11) {
        mbus_mode = WMBUS_SMODE;
    }
    else if (ccN == 12) {
        mbus_mode = WMBUS_TMODE;
    }
    cc1101::writeReg(CC1100_TEST2, 0x81);
    cc1101::writeReg(CC1100_TEST1, 0x35);
    cc1101::writeReg(CC1100_TEST0, 0x09);
    memset( &RXinfo, 0, sizeof( RXinfo ));
    MSG_PRINT(F("mbus_init"));
}

void mbus_init_tx(void) {

    cc1101::ccStrobe_SIDLE();  // Idle mode

    cc1101::writeReg(CC1101_FIFOTHR, TX_FIFO_THRESHOLD);

    if (mbus_mode == WMBUS_SMODE) {
      // SYNC ist bei TX und RX (7696) verschieden
      // The TX FIFO must apply the last byte of the Synchronization word
      cc1101::writeReg(CC1101_SYNC1, 0x54);
      cc1101::writeReg(CC1101_SYNC0, 0x76);
    } else { // TMODE
      // SYNC ist bei TX und RX gleich

      // Set Deviation to 50 kHz (bei RX 0x44, 38 kHz)
      cc1101::writeReg(CC1101_DEVIATN, 0x50);

      // Set data rate to 100 kbaud (bei RX 103 kbaud)
      cc1101::writeReg(CC1101_MDMCFG4, 0x5B);
      cc1101::writeReg(CC1101_MDMCFG3, 0xF8);
    }

    // Set GDO0 to be TX FIFO threshold signal
    cc1101::writeReg(CC1101_IOCFG0, 0x02);
    // Set GDO2 to be high impedance
    cc1101::writeReg(CC1101_IOCFG2, 0x2e);

    memset( &TXinfo, 0, sizeof( TXinfo ));
}

void mbus_init_tx_end(void) {

    if (mbus_mode == WMBUS_SMODE) {
      // SYNC ist bei TX und RX (7696) verschieden
      // SYNC RX
      cc1101::writeReg(CC1101_SYNC1, 0x76);
      cc1101::writeReg(CC1101_SYNC0, 0x96);
    } else { // TMODE
      // SYNC ist bei TX und RX gleich

      // Set Deviation to RX 0x44, 38 kHz)
      cc1101::writeReg(CC1101_DEVIATN, 0x44);

      // Set data rate to RX 103 kbaud
      cc1101::writeReg(CC1101_MDMCFG4, 0x5C);
      cc1101::writeReg(CC1101_MDMCFG3, 0x04);
    }
    cc1101::writeReg(CC1101_PKTLEN, 0xFF);

    // Set GDO0
    cc1101::writeReg(CC1101_IOCFG0, 0x00);
    // Set GDO2
    cc1101::writeReg(CC1101_IOCFG2, 0x06);

    memset( &RXinfo, 0, sizeof( RXinfo ));
}

static uint8_t mbus_on(uint8_t force) {
    // already in RX?
    if (!force && cc1101::getMARCSTATE() == MARCSTATE_RX)
        return 0;

    // init RX here, each time we're idle
    RXinfo.state = 0;
    trAktiv = false;   // Diagnose Grund 8: laufende Traegerbeobachtung verwerfen

   #ifdef ESP32
    cc1101::ccStrobe_SIDLE();
    uint8_t maxloop = 0xff;
    while (maxloop-- && cc1101::getMARCSTATE() != MARCSTATE_IDLE)
        delayMicroseconds(10);
    cc1101::cmdStrobe(CC1101_SFTX);   // Flush the TX FIFO buffer
    cc1101::ccStrobe_SFRX();          // Flush the RX FIFO buffer
   #else
    cc1101::flushrx();                // SIDLE and Flush the RX FIFO buffer
    cc1101::cmdStrobe(CC1101_SFTX);   // Flush the TX FIFO buffer
   #endif

    // Initialize RX info variable
    RXinfo.lengthField = 0;           // Length Field in the wireless MBUS packet
    RXinfo.length      = 0;           // Total length of bytes to receive packet
    RXinfo.bytesLeft   = 0;           // Bytes left to to be read from the RX FIFO
    RXinfo.pByteIndex  = MBbytes;     // Pointer to current position in the byte array
    RXinfo.format      = INFINITE;    // Infinite or fixed packet mode
    RXinfo.complete    = FALSE;       // Packet Received
    RXinfo.mode        = mbus_mode;   // Wireless MBUS radio mode
    RXinfo.framemode   = WMBUS_NONE;  // Received frame mode (Distinguish between C- and T-mode)
    RXinfo.frametype   = 0;           // Frame A or B in C-mode

    // Set RX FIFO threshold to 4 bytes
    cc1101::writeReg(CC1101_FIFOTHR, RX_FIFO_START_THRESHOLD);
    // Set infinite length
    cc1101::writeReg(CC1101_PKTCTRL0, INFINITE_PACKET_LENGTH);

    cc1101::setReceiveMode();
    RXinfo.state = 1;

    //MSG_PRINTLN(F("mb_on"));

    return 1; // this will indicate we just have re-started RX
}


void mbus_task(uint16_t Boffs_ccN) {
    uint8_t bytesDecoded[2];
    uint8_t fixedLength;

    if (mbus_mode == WMBUS_NONE)
        return;

    {   // Diagnose: Pausen zwischen den Aufrufen messen
        // STM32: Taktzaehler DWT->CYCCNT, weil micros() im STM32-Core gelegentlich um ~1 ms zurueckspringt
        // (gemessen 20.12.2026: G=4294966343). Differenz in Takten ist ueberlaufsicher bis ~59 s.
       #if defined(ARDUINO_ARCH_STM32)
        static bool dwtAn = false;
        if (!dwtAn) {
            CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
            DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
            dwtAn = true;
        }
        uint32_t jetzt = DWT->CYCCNT;
        uint32_t gapUs = (uint32_t)(jetzt - mbLastCallUs) / (SystemCoreClock / 1000000);
       #else
        uint32_t jetzt = micros();
        uint32_t gapUs = (uint32_t)(jetzt - mbLastCallUs);
       #endif
        if (mbLastCallUs != 0 && gapUs < 10000000UL && gapUs > mbMaxGapUs) {   // > 10 s: Messfehler/Stillstand, ignorieren
            mbMaxGapUs = gapUs;
        }
        mbLastCallUs = jetzt;
        if (gapUs < 10000000UL) ringT += gapUs;
        mbus_ring_schritt(gapUs);
    }

    switch (RXinfo.state) {
        case 0:
            mbus_on(TRUE);
            return;
        case 1:       // RX active, awaiting SYNC
            if (isHigh(pinReceive[radionr])) {
                // Diagnose: Zeit vom ersten Bemerken des Traegers bis zum Sync (0 = Traeger erst jetzt bemerkt)
                trSyncUs = trAktiv ? mbus_us(trStart, mbus_jetzt()) : 0;
                trAktiv = false;
                RXinfo.state = 2;
                RXinfo.startMillis = millis();
                // Frequenzablage dieses Pakets merken (FOC hat sich waehrend Praeambel/Sync eingestellt)
                RXinfo.freqest = cc1101::readReg(CC1101_FREQEST_REG, CC1101_STATUS);
                if (FSKdebug) {
                    MSG_PRINTLN(F("mbSyn"));
                }
            }
            else {
                // Diagnose Grund 8: Traeger (CS) ohne Sync beobachten. Nur Statusregister lesen, keine Aenderung am Ablauf.
                uint8_t pst = cc1101::readReg(CC1101_PKTSTATUS_REG, CC1101_STATUS);
                if (pst & PKTSTATUS_CS) {
                    int8_t r = (int8_t)cc1101::getRSSI();
                    if (!trAktiv) {
                        trAktiv = true;
                        trStart = mbus_jetzt();
                        trMaxRssi = r;
                        trAbfragen = 0;
                    }
                    if (r > trMaxRssi) trMaxRssi = r;
                    if (trAbfragen < 0xFFFF) trAbfragen++;
                } else if (trAktiv) {
                    trAktiv = false;
                    if (trMaxRssi > -22) {          // Rohwert > -22 entspricht > -85 dBm
                        RXinfo.length = 0;
                        RXinfo.freqest = cc1101::readReg(CC1101_FREQEST_REG, CC1101_STATUS);
                        mbus_report_error(8, 0);
                    } else if (trSchwach < 0xFFFF) {
                        trSchwach++;
                    }
                }
            }
            break;
        // awaiting pkt len to read
        case 2:
            if (isHigh(pinSend[radionr])) {
                // Read the 3 first bytes
                cc1101::readRXFIFO(RXinfo.pByteIndex, 3, NULL, NULL);

                // - Calculate the total number of bytes to receive -
                if (RXinfo.mode == WMBUS_SMODE) {
                    // S-Mode
                    // Possible improvment: Check the return value from the deocding function,
                    // and abort RX if coding error.
                    if (manchDecode(RXinfo.pByteIndex, bytesDecoded) != MAN_DECODING_OK) {
                        RXinfo.state = 0;
                        return;
                    }
                    RXinfo.lengthField = bytesDecoded[0];
                    RXinfo.length = byteSize(1, 0, (packetSize(RXinfo.lengthField)));
                } else {
                    // In C-mode we allow receiving T-mode because they are similar. To not break any applications using T-mode,
                    // we do not include results from C-mode in T-mode.

                    // If T-mode preamble and sync is used, then the first data byte is either a valid 3outof6 byte or C-mode
                    // signaling byte. (http://www.ti.com/lit/an/swra522d/swra522d.pdf#page=6)
                    if (RXinfo.pByteIndex[0] == 0x54) {
                        RXinfo.framemode = WMBUS_CMODE;
                        // If we have determined that it is a C-mode frame, we have to determine if it is Type A or B.
                        if (RXinfo.pByteIndex[1] == 0xCD) {
                            RXinfo.frametype = WMBUS_FRAMEA;
                            // Frame format A
                            RXinfo.lengthField = RXinfo.pByteIndex[2];

                            if (RXinfo.lengthField < 9) {
                                mbus_report_error(2, 0);
                                RXinfo.state = 0;
                                return;
                            }

                            // Number of CRC bytes = 2 * ceil((L-9)/16) + 2
                            // Preamble + L-field + payload + CRC bytes
                            RXinfo.length = 2 + 1 + RXinfo.lengthField + 2 * (2 + (RXinfo.lengthField - 10)/16);
                        } else if (RXinfo.pByteIndex[1] == 0x3D) {
                            RXinfo.frametype = WMBUS_FRAMEB;
                            // Frame format B
                            RXinfo.lengthField = RXinfo.pByteIndex[2];

                            if (RXinfo.lengthField < 12 || RXinfo.lengthField == 128) {
                                mbus_report_error(2, 0);
                                RXinfo.state = 0;
                                return;
                            }

                            // preamble + L-field + payload
                            RXinfo.length = 2 + 1 + RXinfo.lengthField;
                        } else {
                            // Unknown type, reset.
                            mbus_report_error(2, 0);
                            RXinfo.state = 0;
                            return;
                        }
                    // T-Mode
                    // Possible improvment: Check the return value from the deocding function,
                    // and abort RX if coding error.
                    } else if (decode3outof6(RXinfo.pByteIndex, bytesDecoded, 0) != DECODING_3OUTOF6_OK) {
                        mbus_report_error(1, 0);
                        RXinfo.state = 0;
                        return;
                    } else {
                        RXinfo.framemode = WMBUS_TMODE;
                        RXinfo.frametype = WMBUS_FRAMEA;
                        RXinfo.lengthField = bytesDecoded[0];
                        RXinfo.length = byteSize(0, 0, (packetSize(RXinfo.lengthField)));
                    }
                }

                // check if incoming data will fit into buffer
                if (RXinfo.length > sizeof(MBbytes)) {
                    mbus_report_error(3, 0);
                    RXinfo.state = 0;
                    return;
                }

                // we got the length: now start setup chip to receive this much data
                // - Length mode -
                // Set fixed packet length mode is less than 256 bytes
                if (RXinfo.length < (MAX_FIXED_LENGTH)) {
                    cc1101::writeReg(CC1101_PKTLEN, (uint8_t)(RXinfo.length));
                    cc1101::writeReg(CC1101_PKTCTRL0, FIXED_PACKET_LENGTH);
                    RXinfo.format = FIXED;

                // Infinite packet length mode is more than 255 bytes
                // Calculate the PKTLEN value
                } else {
                    fixedLength = RXinfo.length  % (MAX_FIXED_LENGTH);
                    cc1101::writeReg(CC1101_PKTLEN, (uint8_t)(fixedLength));
                }

                RXinfo.pByteIndex += 3;
                RXinfo.bytesLeft   = RXinfo.length - 3;

                // Set RX FIFO threshold to 32 bytes
                RXinfo.state = 3;
                cc1101::writeReg(CC1101_FIFOTHR, RX_FIFO_THRESHOLD);

                //MSG_PRINT(F("mbus2 L="));
                //MSG_PRINTLN(RXinfo.bytesLeft);

                /*cc1101::printHex2(RXinfo.pByteIndex[1]);
                MSG_PRINT(" mode=");
                cc1101::printHex2(RXinfo.framemode);
                MSG_PRINT(" type=");
                cc1101::printHex2(RXinfo.frametype);
                MSG_PRINT(" L=");
                MSG_PRINTLN(RXinfo.bytesLeft);
                //MSG_PRINTLN("");
                RXinfo.state = 0;*/
            }
            break;
        // awaiting more data to be read
        case 3:
            if (isHigh(pinSend[radionr])) {
                // - Length mode -
                // Set fixed packet length mode is less than MAX_FIXED_LENGTH bytes
                if (((RXinfo.bytesLeft) < (MAX_FIXED_LENGTH )) && (RXinfo.format == INFINITE)) {
                    cc1101::writeReg(CC1101_PKTCTRL0, FIXED_PACKET_LENGTH);
                    RXinfo.format = FIXED;
                }

                // Fix (Reinhard-M): Sind nur noch weniger als 32 Datenbytes offen, kann die FIFO-Schwelle (32) nur
                // erreicht werden, weil am Paketende die 2 Statusbytes (RSSI, LQI) dazugekommen sind. Dann NICHT
                // 31 Bytes lesen (das wuerde Statusbytes als Daten lesen und das Paket verwerfen), sondern den Rest
                // samt Statusbytes vom Paketende-Zweig unten lesen lassen. Betraf bisher immer alle Pakete mit
                // L = 33, 64, 95, 126, ... (L - 3 = 31*k + 30): sie gingen ohne Meldung verloren.
                if (RXinfo.bytesLeft < RX_AVAILABLE_FIFO) {
                    break;
                }

                // Read out the RX FIFO
                // Do not empty the FIFO (See the CC110x or 2500 Errata Note)
                cc1101::readRXFIFO(RXinfo.pByteIndex, RX_AVAILABLE_FIFO - 1, NULL, NULL);

                if (FSKdebug) {
                    MSG_PRINT(F("L="));
                    MSG_PRINTLN(RXinfo.bytesLeft);
                }
                /*MSG_PRINT(" mode=");
                MSG_PRINT(RXinfo.framemode);
                MSG_PRINT(" type=");
                MSG_PRINTLN(RXinfo.frametype)*/
                if (RXinfo.bytesLeft < (RX_AVAILABLE_FIFO - 1)) {
                    mbus_report_error(7, RXinfo.bytesLeft);   // bisher ohne Meldung verworfen
                    RXinfo.state = 0;
                    return;
                }
                RXinfo.bytesLeft  -= (RX_AVAILABLE_FIFO - 1);
                RXinfo.pByteIndex += (RX_AVAILABLE_FIFO - 1);
            }
            break;
    }

    // END OF PAKET
    if (isLow(pinReceive[radionr]) && RXinfo.state>1) {
        uint8_t rssi = 0;
        uint8_t lqi = 0;
        cc1101::readRXFIFO(RXinfo.pByteIndex, (uint8_t)RXinfo.bytesLeft, &rssi, &lqi);
        RXinfo.complete = TRUE;

        // decode!
        uint16_t rxStatus = PACKET_CODING_ERROR;
        uint16_t rxLength;

        if (RXinfo.mode == WMBUS_SMODE) {
            rxStatus = decodeRXBytesSmode(MBbytes, MBpacket, packetSize(RXinfo.lengthField));
            rxLength = packetSize(MBpacket[0]);
        } else if (RXinfo.framemode == WMBUS_TMODE) {
            //for (uint16_t ii = 0; ii<RXinfo.length; ii++) {
            //    cc1101::printHex2(MBbytes[ii]);
            //}
            //MSG_PRINTLN("");
            rxStatus = decodeRXBytesTmode(MBbytes, MBpacket, packetSize(RXinfo.lengthField));
            rxLength = packetSize(MBpacket[0]);
        } else if (RXinfo.framemode == WMBUS_CMODE) {
            if (RXinfo.frametype == WMBUS_FRAMEA) {
                rxLength = RXinfo.lengthField + 2 * (2 + (RXinfo.lengthField - 10)/16) + 1;
                rxStatus = verifyCrcBytesCmodeA(MBbytes + 2, MBpacket, rxLength);
            } else if (RXinfo.frametype == WMBUS_FRAMEB) {
                rxLength = RXinfo.lengthField + 1;
                rxStatus = verifyCrcBytesCmodeB(MBbytes + 2, MBpacket, rxLength);
            }
        }
        if (FSKdebug) {
            MSG_PRINT(F("mb L="));
            MSG_PRINT(rxLength);
            MSG_PRINT(F(" S="));
            MSG_PRINTLN(rxStatus);
        }

        if (rxStatus == PACKET_OK) {
            if (LEDenabled) {
                blinkLED=true;
            }
            MSG_PRINT(MSG_START);
            MSG_PRINT(F("MN;D="));
            if (RXinfo.framemode == WMBUS_CMODE) {
                if (RXinfo.frametype == WMBUS_FRAMEA) {
                    MSG_PRINT(F("X")); // special marker for frame type A
                } else {
                    MSG_PRINT(F("Y")); // special marker for frame type B
                }
            }
            for (uint8_t i=0; i < rxLength; i++) {
                cc1101::printHex2(MBpacket[i] );
            }
            cc1101::printHex2(lqi);
            cc1101::printHex2(rssi);
            MSG_PRINT(F(";N="));
            MSG_PRINT(tools::EEread(Boffs_ccN));
            MSG_PRINT(F(";F="));
            cc1101::printHex2(RXinfo.freqest);
            MSG_PRINT(F(";C="));
            MSG_PRINT(trSyncUs);
            mbus_print_gap();
            MSG_PRINT(F(";"));
            MSG_PRINT(MSG_END);
            MSG_PRINT("\n");
            mbus_fuell();
        } else {
            mbus_report_error(4, rxStatus);
        }
        RXinfo.state = 0;
        return;
    }

    // Fix: waehrend ein Paket empfangen wird (state > 1), den Empfaenger NICHT neu starten.
    // Sonst gibt es ein Wettrennen: Endet das Paket genau zwischen der GDO2-Abfrage oben und dem
    // MARCSTATE-Lesen in mbus_on(), ist der Chip schon IDLE -> mbus_on() leert den FIFO und das
    // vollstaendig empfangene Telegramm geht ohne Meldung verloren. Das Paketende erkennt die
    // GDO2-Abfrage oben im naechsten Durchlauf. Absicherung: haengt ein Empfang laenger als 100 ms
    // (laengstes Paket ca. 47 ms), wird trotzdem neu gestartet.
    if (RXinfo.state > 1) {
        if ((uint32_t)(millis() - RXinfo.startMillis) < 100) {
            return;
        }
        if (FSKdebug) {
            MSG_PRINTLN(F("mbTimeout"));
        }
        mbus_report_error(5, 0);
        mbus_on( TRUE );   // haengender Empfang: Neustart erzwingen
        return;
    }
    // Zustand 1 (warten auf Sync): Hat der CC1101 RX verlassen, obwohl kein Sync bemerkt wurde, ist ein Paket
    // unbemerkt durchgelaufen (z. B. Schleife zu langsam, FIFO-Ueberlauf). Bisher wurde dann ohne Meldung neu
    // gestartet. Jetzt: ergeben die ersten Bytes im FIFO ein gueltiges Laengenbyte, als Grund 6 melden.
    uint8_t marc = cc1101::getMARCSTATE();
    if (marc == MARCSTATE_RX)
        return;
    if (marc == MARCSTATE_IDLE || marc == MARCSTATE_RX_END || marc == MARCSTATE_RXFIFO_OVERFLOW) {
        uint8_t anz = cc1101::readReg(CC1101_RXBYTES_REG, CC1101_STATUS) & 0x7F;
        bool gemeldet = false;
        if (anz >= 3 && RXinfo.mode != WMBUS_SMODE) {
            uint8_t roh[3];
            uint8_t dek[2];
            cc1101::readRXFIFO(roh, 3, NULL, NULL);
            if (decode3outof6(roh, dek, 0) == DECODING_3OUTOF6_OK) {
                RXinfo.length = byteSize(0, 0, (packetSize(dek[0])));
                RXinfo.freqest = cc1101::readReg(CC1101_FREQEST_REG, CC1101_STATUS);
                mbus_report_error(6, marc);
                gemeldet = true;
            }
        }
        if (!gemeldet && mbMissNoise < 0xFFFF) {
            mbMissNoise++;
        }
    }
    mbus_on( TRUE );
}


uint8_t txSendPacket(uint8_t* pPacket, uint8_t* pBytes, uint16_t rawlen, uint8_t cmode, bool debug) {
    uint16_t  bytesToWrite;
    uint16_t  fixedLength;
    uint8_t   txStatus;
    int8_t    retstate = 0;
    //uint8_t   lastMode = WMBUS_NONE;
    uint16_t  packetLength;
    uint16_t  TXn;

    // Calculate total number of bytes in the wireless MBUS packet
    packetLength = packetSize(pPacket[0]);

    if (debug == true) {
        MSG_PRINT(F("packetlen="));
        MSG_PRINT(packetLength);
        MSG_PRINT(F(" rawlen="));
        MSG_PRINTLN(rawlen);
    }
    // Check for valid length
    if ((packetLength == 0) || (packetLength > rawlen) || (packetLength > 290))
        return TX_LENGTH_ERROR;

    mbus_init_tx();

    // Data encode packet and calculate number of bytes to transmit
    // S-mode
    if (mbus_mode == WMBUS_SMODE) {
        encodeTXBytesSmode(pBytes, pPacket, packetLength);
        TXinfo.bytesLeft = byteSize(1, 1, packetLength);
    // T-mode
    } else {
        encodeTXBytesTmode(pBytes, pPacket, packetLength);
        TXinfo.bytesLeft = byteSize(0, 1, packetLength);
    }

    if (debug == true) {
        MSG_PRINT(F("TXn="));
        MSG_PRINTLN(TXinfo.bytesLeft);
        for (uint16_t ii = 0; ii<TXinfo.bytesLeft; ii++) {
            cc1101::printHex2(pBytes[ii]);
        }
        MSG_PRINTLN("");
    }
    
    // Check TX Status
    txStatus = cc1101::ccStrobe_SNOP();
    if ( (txStatus & CC1101_STATUS_STATE_BM) != CC1101_STATE_IDLE ) {
        cc1101::ccStrobe_SIDLE();   // Idle mode
        return TX_TO_IDLE1_ERROR;
    }

    // Flush TX FIFO
    // Ensure that FIFO is empty before transmit is started
    cc1101::cmdStrobe(CC1101_SFTX);  // flush TX

    TXn = TXinfo.bytesLeft;
    // Initialize the TXinfo struct.
    TXinfo.pByteIndex   = pBytes;
    TXinfo.complete     = FALSE;

    // Set fixed packet length mode if less than 256 bytes to transmit
    if (TXinfo.bytesLeft < (MAX_FIXED_LENGTH) ) {
        fixedLength = TXinfo.bytesLeft;
        cc1101::writeReg(CC1101_PKTLEN, (uint8_t)(TXinfo.bytesLeft));
        cc1101::writeReg(CC1101_PKTCTRL0, FIXED_PACKET_LENGTH);
        TXinfo.format = FIXED;
    }
    // Else set infinite length mode
    else {
        fixedLength = TXinfo.bytesLeft % (MAX_FIXED_LENGTH);
        cc1101::writeReg(CC1101_PKTLEN, (uint8)fixedLength);
        cc1101::writeReg(CC1101_PKTCTRL0, INFINITE_PACKET_LENGTH);
        TXinfo.format = INFINITE;
    }

    // Fill TX FIFO
    bytesToWrite = MIN(TX_FIFO_SIZE, TXinfo.bytesLeft);
    cc1101::WriteFifo(TXinfo.pByteIndex, bytesToWrite);
    TXinfo.pByteIndex += bytesToWrite;
    TXinfo.bytesLeft  -= bytesToWrite;

    //MSG_PRINT(F("bytesLeft2="));
    //MSG_PRINTLN(TXinfo.bytesLeft);
    // Check for completion
    if (!TXinfo.bytesLeft)
        TXinfo.complete = TRUE;

    // Strobe TX
    cc1101::cmdStrobe(CC1101_STX);

    // Wait for available space in FIFO
    //uint8_t iw = 0;
    while (!TXinfo.complete) {
        if (isLow(pinSend[radionr])) {
            //txStatus = cc1101::readReg(CC1101_TXBYTES,CC1101_STATUS);
            // Write data fragment to TX FIFO
            bytesToWrite = MIN(TX_AVAILABLE_FIFO, TXinfo.bytesLeft);
            txStatus = bytesToWrite;
            cc1101::WriteFifo(TXinfo.pByteIndex, bytesToWrite);
            //iw++;
            TXinfo.pByteIndex   += bytesToWrite;
            TXinfo.bytesLeft    -= bytesToWrite;

            if (debug == true) {
                MSG_PRINTLN(txStatus);
            }
            // Indicate complete when all bytes are written to TX FIFO
            if (!TXinfo.bytesLeft)
                TXinfo.complete = TRUE;

            // Set Fixed length mode if less than 256 left to transmit
            if ((TXinfo.bytesLeft < (MAX_FIXED_LENGTH - TX_FIFO_SIZE)) && (TXinfo.format == INFINITE)) {
                cc1101::writeReg(CC1101_PKTCTRL0, FIXED_PACKET_LENGTH);
                TXinfo.format = FIXED;
            }
        } else {
            // Check TX Status
            txStatus = cc1101::ccStrobe_SNOP();
            if ( (txStatus & CC1101_STATUS_STATE_BM) == CC1101_STATE_TX_UNDERFLOW ) {
                cc1101::cmdStrobe(CC1101_SFTX);
                retstate &= TX_UNDERFLOW_ERROR;
                break;
            }
        }
    }

    /*if (debug == true) {
        MSG_PRINT(F("wrfifoanz="));
        MSG_PRINTLN(iw);
    }*/

    uint8_t maxloop = 0xff;
    while (maxloop-- && (cc1101::getMARCSTATE() != MARCSTATE_IDLE))
        delay(1);
    if (maxloop == 0)
        retstate &= TX_TO_IDLE2_ERROR;

    if (retstate == 0) {
        if (cmdstring.length() <= maxSendEcho) {
            MSG_PRINT(cmdstring); // echo
        } else {
            MSG_PRINT(cmdstring.substring(0, maxSendEcho)); // echo
            MSG_PRINT(F(".. "));
        }
        MSG_PRINT(F("TXn="));
        MSG_PRINTLN(TXn);
    }
    return (retstate);
}


void mbus_send(int8_t startdata) {
    int16_t enddata;
    uint8_t val;
    uint16_t pos;
    uint8_t retstate = 0;
    uint16_t i = 0;
    bool debug = false;
    
    enddata = cmdstring.indexOf(";",startdata);   // search next   ";"
    if (enddata - startdata > 4) {
        if (cmdstring.charAt(startdata+1) == 'd') {
            debug = true;
        }
        for (pos = startdata+3; pos<enddata; pos+=2) {
            if (!isHexadecimalDigit(cmdstring.charAt(pos)) || !isHexadecimalDigit(cmdstring.charAt(pos+1))) {
                retstate = TX_NO_HEX_ERROR;
                break;
            }
            val = tools::cmdstringPos2int(pos);
            if (debug == true) {
                cc1101::printHex2(val);
            }
            MBpacket[i] = val;
            i++;
        }
        //MSG_PRINT(" radionr=");
        //MSG_PRINT(radionr);
        if (debug == true) {
            MSG_PRINTLN("");
        }
        if (retstate == 0) {
            char mode = cmdstring.charAt(startdata+2);
            if (mode == 's' || mode == 't') {
                retstate = txSendPacket(MBpacket, MBbytes, i, 0, debug);
                // re-enable RX
                mbus_init_tx_end();
            //} else if (mode == 'c') {               to do: send cmode
            //    retstate = txSendPacket(MBpacket, MBbytes, i, 1, debug);
            //    MSG_PRINTLN("cmode");
            } else {
                retstate = TX_UNKNOWN_MODE_ERROR;
            }
        }
    } else {
        retstate = TX_TOO_SHORT_OR_NOEND_ERROR;
    }
    if (retstate > 0) {
        MSG_PRINT(F("wmbus send failed! ret="));
        MSG_PRINTLN(retstate);
    }
}

#endif
