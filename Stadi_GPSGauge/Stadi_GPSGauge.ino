#include <Arduino.h>
#include <Wire.h>
#include "U8g2lib.h"
#include <EEPROM.h>
#include <avr/wdt.h>
#include <avr/interrupt.h>
#include "stadionlogo.h"

// ============================================================

// Texty v PROGMEM = leží ve flash, ne v RAM.
const char FW_VERZE[] PROGMEM = "  Stadi GPSGauge V1.7";

//  Historie:
//    V1.0  GPS u-blox M10 (MicroAir MG-A01)
//    V1.1  volba GPS modulu (M8 / M10) v nastavení - GPS_MODUL;
//          konfigurace pro M8 (UBX-CFG-MSG + CFG-RATE);
//          GPS_BAUD 10480 = provizorium, MCU jede ~14,65 MHz místo 16 MHz
//          menší písmo počtu satelitů (GPS_FONT)
//    V1.2  hodiny z GPS (místní čas SEČ/SELČ) vlevo nahoře ve SPÍDU při < 10 km/h
//    V1.3  volba displeje OLED_LASKAKIT (výchozí 1 = SH1106 1.3")
//    V1.4  AUTOKALIBRACE TAKTU: krystal na desce kmitá ~14,6 MHz místo 16 MHz.
//          - skutečný takt se měří proti času z GPS (okno 60 s), ukládá do EEPROM
//          - baud GPS = 9600 / takt; při ztrátě spojení se baud změří přímo na D0
//          - RPM se násobí faktorem taktu
//          - ODO/TRIP se integruje podle časových značek GPS (na taktu nezávisí)
//          - hodiny dopočítávají s korekcí taktu
//          - takt navíc driftuje (91,3 % -> 90,4 %), kalibrace běží pořád (okno 60 s)
//            a UART se přenastaví, když se ideální baud liší o víc než 1 %
//          Funguje i po opravě krystalu (kalibrace se sama přenastaví na 100 %).
//    V1.5  úspora flash ~4 kB (V1.4 se na 328PB s logem nevešla do 32 kB):
//          - bez snprintf/atof/strtol (vlastní převody čísel, chování stejné)
//          - fonty _tr místo _tf: stejný vzhled, chybí jen znaky nad ASCII,
//            které budík nepoužívá
//          - přepínač UVODNI_LOGO (0 = start bez loga, ušetří velikost loga)
//    V1.6  horní řádek: hodiny jen HH:MM (HODINY_SEKUNDY 0), počet satelitů
//          stejným písmem jako hodiny (4x6), ikonky GPS zmenšené na 5x5 px
//          = výška číslic; hodiny počítají i se zlomkem sekundy z GPS
//          (dřív ho zahazovaly: po vypadlé větě se opožďovaly až o 0,8 s
//          a pak poskočily)
//    V1.7  stav "hledám modul": po startu a po ztrátě spojení se vpravo nahoře
//          točí čárka (max. GPS_PRIPOJENI_MS = 20 s, mezitím běží i autobaud),
//          teprve potom křížek = modul opravdu nekomunikuje;
//          když se modul restartuje (pokles napětí) a začne posílat vypnuté
//          věty, dostane konfiguraci (5 Hz, RMC+GGA) znovu
//
//  RYCHLOST se bere z GPS (u-blox M8 nebo M10, viz GPS_MODUL) po UARTu
//  D0 = RX (z GPS TX), D1 = TX (do GPS RX). Věty NMEA: RMC + GGA.
//  Tacho čte otáčky motoru na D3 = RPM (beze změny).
//  ODO/TRIP se počítá integrací GPS rychlosti (žádný snímač kola).
//  ODOmetr je v EEPROM. TRIP, TopRychlost a TopRPM v RAM.
//
//  Vpravo nahoře: ikonka satelitu + počet satelitů ve fixu.
//    plný satelit  = máme fix
//    blikající     = modul žije, ale hledá fix
//    křížek (X)    = od modulu nechodí žádná data (kabel/baud)
//
// ============================================================

// 1) NASTAVENÍ
// 2) STAV PROGRAMU
// 3) MĚŘENÍ NAPÁJENÍ (Vcc)
// 4) EEPROM - ukládání ODO
// 5) GPS - KONFIGURACE MODULU (UBX)
// 6) PŘERUŠENÍ - TACHO
// 7) GPS - PŘÍJEM A PARSER NMEA
// 8) FILTR TACHA
// 9A) HEARTBEAT LED (diagnostika, D13)
// 9B) ÚVODNÍ LOGO
// 10) HLAVNÍ SMYČKA - SETUP
// 11) ZPRACOVÁNÍ GPS RYCHLOSTI A ODO
// 12) ZPRACOVÁNÍ TACHA
// 13) KONTROLA ZTRÁTY GPS
// 14) KONTROLA ZASTAVENÍ TACHA
// 15) LOOP
// 16) DISPLEJ
//  16.1) VÝPOČTY A LOGIKA REŽIMŮ (PŘED KRESLENÍM)
//  16.2) KRESLENÍ
//  16.3) LAYOUT A: TACHO aka RevMode
//  16.4) LAYOUT B: SPÍDO

// ============================================================
// 1) NASTAVENÍ
// ============================================================

// --- TESTOVACÍ NÁSOBIČ (pro finální provoz změň na 1) ---
#define TEST_MULTIPLIER 1

// --- OLED init ---
// 1 = Laskakit 1.3" (SH1106), 0 = klasika 0.96" (SSD1306)
#define OLED_LASKAKIT 1
#if OLED_LASKAKIT
U8G2_SH1106_128X64_NONAME_2_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#else
U8G2_SSD1306_128X64_NONAME_2_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE);
#endif

// --- GPS modul: TADY VYBER TYP ---
#define GPS_MODUL_M8   8                   // NEO-M8N, M8Q ... (UBX-CFG-MSG + UBX-CFG-RATE)
#define GPS_MODUL_M10  10                  // MAX-M10S, MicroAir MG-A01 ... (UBX-CFG-VALSET)
#define GPS_MODUL      GPS_MODUL_M8

// --- GPS UART (HW, D0 = RX, D1 = TX) ---
// Skutečná rychlost, kterou vysílá modul (tovární M8 i M10 = 9600).
// Serial.begin() se volá s korekcí taktu (viz KALIBRACE TAKTU), ne s touto hodnotou přímo.
const unsigned long GPS_BAUD_MODULU = 9600UL;

// --- KALIBRACE TAKTU MCU proti GPS ---
const int KALIB_ADR = 512;                 // EEPROM: 4 bajty (ODO používá 0..255)
const long KALIB_OKNO_CS = 6000L;          // měřicí okno 60 s (v setinách s času GPS)
const float KALIB_MIN = 0.85;              // rozumný rozsah faktoru taktu
const float KALIB_MAX = 1.15;
const float KALIB_PRAH_ZAPISU = 0.01;      // do EEPROM jen při změně > 1 % (stačí pro start UARTu, šetří EEPROM)
const unsigned long GPS_AUTOBAUD_MS = 4000UL;      // bez dat tak dlouho -> změřit baud na D0
const unsigned long GPS_AUTOBAUD_MAX_MS = 60000UL; // při opakovaném neúspěchu prodlužovat až sem
#define GPS_KONFIGURACE 1                  // 1 = po první větě pošli modulu UBX konfiguraci (viz sekce 5)
const unsigned long GPS_REKONFIGURACE_MS = 30000UL; // vypnuté věty zas chodí (restart modulu) -> konfigurace znovu, max. 1x za 30 s
const unsigned int GPS_RATE_MS = 200;      // perioda měření: 200 = 5 Hz (při 9600 Bd víc nedávat)
const byte GPS_GGA_DELITEL = 1000 / GPS_RATE_MS;  // GGA (počet satelitů) stačí 1x za sekundu
const byte GPS_RADEK_MAX = 100;            // max. délka věty NMEA (norma 82)

// --- GPS rychlost ---
const float GPS_MIN_KMH = 5.0;             // pod tím je to šum stojícího GPS -> rychlost 0
const float GPS_VYHLAZENI = 0.5;           // 1.0 = bez vyhlazení, nižší = plynulejší, ale pomalejší
const float MAX_ROZUMNA_RYCHLOST_KMH = 120.0;  // nad tím vzorek ignorujem
const unsigned long GPS_TIMEOUT_MS = 2000UL;   // tohle dlouho bez věty = ztráta GPS
const unsigned long GPS_PRIPOJENI_MS = 20000UL; // po startu / ztrátě spojení se tak dlouho hledá modul (točí se čárka), pak křížek
const unsigned long GPS_MAX_MEZERA_MS = 1500UL; // delší mezera mezi RMC se do ODO nepočítá

// --- Horní řádek: hodiny vlevo, GPS ikonka + počet satelitů vpravo ---
// Hodiny i počet satelitů stejným písmem 4x6: číslice 5 px vysoké (řádky 1-5),
// ikonky GPS 5x5 px na stejných řádcích.
#define HORNI_FONT u8g2_font_4x6_tn
const int HORNI_BASELINE_Y = 6;            // baseline čísel v horním řádku
const int GPS_IKONA_Y = 1;                 // horní řádek ikonky 5x5
const int GPS_IKONA_MEZERA = 2;            // mezera mezi ikonkou a počtem satelitů (px)
// Stav GPS vpravo nahoře:
//   plný satelit + počet    = fix
//   prázdný satelit bliká   = modul komunikuje, hledá satelity
//   točící se čárka         = hledám modul (po startu / po ztrátě spojení, max. GPS_PRIPOJENI_MS)
//   křížek                  = modul nekomunikuje (nenapájený, vadný, přerušený vodič)
const byte GPS_STAV_BEZ_KOMUNIKACE = 0;
const byte GPS_STAV_HLEDA = 1;
const byte GPS_STAV_FIX = 2;
const byte GPS_STAV_PRIPOJUJE = 3;

// --- Hodiny z GPS ---
#define HODINY_ZAPNUTE 1                   // 0 = hodiny vůbec neukazovat
#define HODINY_SEKUNDY 0                   // 0 = HH:MM, 1 = HH:MM:SS (obojí písmem HORNI_FONT)
const int8_t CASOVA_ZONA_H = 1;            // SEČ = UTC+1
#define LETNI_CAS_EU 1                     // 1 = automaticky letní čas (poslední neděle 3. a 10. měsíce, 01:00 UTC)
const unsigned long HODINY_PLATNOST_MS = 60000UL; // bez nového času z GPS se dopočítává max. takhle dlouho
const int HODINY_X = 0;                    // levý horní roh (vejde se vedle jednomístné rychlosti)

// --- TACHO snímač motor rpm (INT1) ---
const byte TACHO_PIN = 3; // ducati energia simson

// --- TACHO tuning ---
// const unsigned long MIN_MEZERA_TACHO_US = 2800UL; v případě 1pulz=1ot.
const unsigned long MIN_MEZERA_TACHO_US = 1333UL; // (15Krpm 3pulz/ot)
const float PULZY_NA_OTACKU = 3.0;  // Tacho pulzy per otáčka DUCATI ENERGIA
const float MAX_ROZUMNE_RPM = 15000.0;
const float MIN_ROZUMNE_RPM = 500.0;
const float MAX_SKOK_RPM = 7000.0; // benevolentnější měření
const float MAX_ROZDIL_SOUSEDNICH_PULZU_RPM = 2500.0; // benevolentnější měření
const unsigned long CAS_DO_ZASTAVENI_TACHO_MS = 200UL; // Když 200 ms nic nepřijde, motor chcípl.
const float TACHO_KALMAN_Q = 2.0; // Vyšší Q = rychlejší reakce na vrknutí plynem.
const float TACHO_KALMAN_R = 8.0;

// --- Welcome logo ---
// 1 = při studeném startu logo + verze FW, 0 = jen verze FW (bitmapa loga
// se pak do flash vůbec nepřeloží, ušetří velikost loga, až 0,8 kB).
#define UVODNI_LOGO 1
const unsigned long LOGO_DOBA_ZOBRAZENI_MS = 1500UL;
const byte LOGO_POCET_BLIKNUTI = 8;

// --- EEPROM / ODO ---
const int ODO_ADR_START = 0;
const int ODO_ADR_KONEC = 252;
const unsigned long KROK_ULOZENI_M = 100UL;
const unsigned long ODO_FYZICKY_STROP_M = 100000000UL;
const unsigned long ODO_MAX_SKOK_MEZI_BUNKAMI_M = 1000000UL;
#define KONTROLA_NAPETI_ZAPNUTA 1
const long MIN_VCC_PRO_ZAPIS_MV = 3400L;

// --- Displej ---
const unsigned long DISPLEJ_INTERVAL_MS = 100;

// ============================================================
// 2) STAV PROGRAMU
// ============================================================

// -- Ujetá vzdálenost --
unsigned long odoMetry = 0;

// TRIP, TopRychlost a TopRPM + magic number leží v .noinit -> startup kód je při resetu
// nenuluje. Při studeném startu v nich je náhodný obsah.
unsigned long tripMetry __attribute__((section(".noinit")));
unsigned long tripMagic __attribute__((section(".noinit")));
unsigned int topRychlostKmh __attribute__((section(".noinit")));
unsigned int topRpm __attribute__((section(".noinit")));

// -- Aktuální rychlost (z GPS) --
unsigned int zobrazenaRychlostKmh = 0;

// -- Aktuální otáčky Tacho --
unsigned int zobrazeneRpm = 0;
bool rezimOtackomeru = false; // Režim otáčkoměru na začátku vypnutý

// -- GPS --
byte gpsPocetSatelitu = 0;            // satelity použité ve fixu (z GGA)
bool gpsMaFix = false;                // RMC status 'A'
bool gpsKomunikuje = false;           // chodí platné věty NMEA
bool gpsKonfigurovano = false;        // UBX konfigurace už byla poslána
unsigned long gpsCasKonfiguraceMs = 0; // millis() posledního poslání konfigurace
unsigned long gpsCasPosledniVetyMs = 0;   // millis() poslední platné věty (0 = nikdy)
unsigned long gpsCasPoslednihoRmcMs = 0;  // millis() posledního RMC (0 = nikdy)
float gpsRychlostVyhlazena = 0.0;
byte gpsCasH = 0, gpsCasM = 0, gpsCasS = 0;          // UTC z poslední RMC
byte gpsCasSetiny = 0;                                // setiny sekundy z RMC (při 5 Hz .00/.20/.../.80)
byte gpsDen = 0, gpsMesic = 0, gpsRok = 0;            // datum z RMC (rok 2000+)
unsigned long gpsCasPrijatMs = 0;                     // millis() příjmu času (0 = nikdy)
char hodinyText[9] = "";                              // připravený text pro displej
char gpsRadek[GPS_RADEK_MAX];         // právě skládaná věta (bez '$')
byte gpsDelka = 0;
bool gpsVRadku = false;               // jsme mezi '$' a koncem řádku

// -- Kalman tacho --
float tachoKalman_x = 0;
float tachoKalman_p = 1;

// -- Pomoc tacha s rušením --
float posledniSuroveRpm = 0.0;
bool tachoMamePredchoziPulz = false;
bool motorBezi = false;

// -- EEPROM housekeeping --
int odoAdresaAktualni = ODO_ADR_START;
unsigned long odoNaposledyUlozeno = 0;

// -- Časování displeje --
unsigned long displejNaposledyCas = 0;

// -- Sdílené s tacho ISR --
volatile unsigned long tachoIsrCasPoslednihoPulzuUs = 0;
volatile unsigned long tachoIsrDelkaPoslednihoIntervaluUs = 0;
volatile bool tachoIsrMameNovyPulz = false;
volatile unsigned long tachoMinMezeraUs = MIN_MEZERA_TACHO_US;   // přepočtená taktem

// -- Kalibrace taktu --
float taktFaktor = 1.0;               // skutečný takt / F_CPU (0,913 = krystal jede 14,6 MHz)
float taktFaktorUlozeny = 1.0;        // hodnota v EEPROM
long kalibZacatekCs = -1;             // čas GPS na začátku okna (setiny s od půlnoci), -1 = nezačalo
unsigned long kalibZacatekMs = 0;     // millis() na začátku okna
unsigned long gpsAktBaud = 9600UL;    // s čím je teď otevřený UART
unsigned long gpsPosledniAutobaudMs = 0;
unsigned long gpsAutobaudInterval = GPS_AUTOBAUD_MS;

// -- Heartbeat LED (diagnostika, D13) --
volatile uint8_t heartbeatPocitadloPreruseni = 0;

// ============================================================
// 3) MĚŘENÍ NAPÁJENÍ (Vcc)
// ============================================================

#if KONTROLA_NAPETI_ZAPNUTA
long nactiNapetiVcc()
{  // Na 328PB čteme interní bandgap vůči Vcc.
  ADCSRB &= ~(1 << 5);
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delayMicroseconds(500);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  uint16_t vysledekAdc = ADC;
  const long VCC_KALIBRACNI_KONSTANTA = 1125300L;
  return VCC_KALIBRACNI_KONSTANTA / vysledekAdc;}
#endif

// ============================================================
// 4) EEPROM a RAM - ukládání ODO, TRIP, topRpm
// ============================================================

void nactiOdoZEEPROM()
{  unsigned long nejvyssiPlatnaHodnota = 0;
  int adresaSNejvyssiHodnotou = ODO_ADR_START;
  for (int adr = ODO_ADR_START; adr <= ODO_ADR_KONEC; adr += 4)
  { unsigned long hodnota = 0;
    EEPROM.get(adr, hodnota);
    if (hodnota == 0xFFFFFFFFUL) continue;
    if (hodnota > ODO_FYZICKY_STROP_M) continue;
    bool jePodezreleVysoka =
      nejvyssiPlatnaHodnota > 0 &&
      hodnota > nejvyssiPlatnaHodnota + ODO_MAX_SKOK_MEZI_BUNKAMI_M;
    if (jePodezreleVysoka) continue;
    if (hodnota >= nejvyssiPlatnaHodnota)
    { nejvyssiPlatnaHodnota = hodnota;
      adresaSNejvyssiHodnotou = adr;}
  }
  odoMetry = nejvyssiPlatnaHodnota;
  odoAdresaAktualni = adresaSNejvyssiHodnotou;}

bool ulozOdoDoEEPROM(unsigned long hodnotaMetru)
{
#if KONTROLA_NAPETI_ZAPNUTA
  if (nactiNapetiVcc() < MIN_VCC_PRO_ZAPIS_MV)
  { return false; }
#endif
  odoAdresaAktualni += 4;
  if (odoAdresaAktualni > ODO_ADR_KONEC)
  { odoAdresaAktualni = ODO_ADR_START;}
  EEPROM.put(odoAdresaAktualni, hodnotaMetru);
  return true;}

// --- TRIP a TOP hodnoty přežívajou reset (detekce sraček v RAM) ---
const unsigned long TRIP_MAGIC = 0xA5C3F00DUL;  // platná RAM = pokračuj, jinak nuluj

// ============================================================
// 4B) KALIBRACE TAKTU MCU (proti času z GPS)
// ============================================================
// millis()/micros() i UART počítají s F_CPU = 16 MHz. Když krystal kmitá jinak,
// je všechno o stejný poměr mimo. Ten poměr (taktFaktor) si změříme proti GPS.

byte kalibKontrola(uint16_t h) { return (byte)(~((h & 0xFF) ^ (h >> 8))); }

void nastavTachoMez()
{ unsigned long mez = (unsigned long)(MIN_MEZERA_TACHO_US * taktFaktor);
  noInterrupts();
  tachoMinMezeraUs = mez;
  interrupts(); }

void nactiKalibraci()
{ byte magic = EEPROM.read(KALIB_ADR);
  uint16_t h = 0;
  EEPROM.get(KALIB_ADR + 1, h);
  byte kontrola = EEPROM.read(KALIB_ADR + 3);
  float f = h / 10000.0;
  if (magic == 0xA5 && kontrola == kalibKontrola(h) && f >= KALIB_MIN && f <= KALIB_MAX)
  { taktFaktor = f; }
  taktFaktorUlozeny = taktFaktor;
  nastavTachoMez(); }

void ulozKalibraci()
{
#if KONTROLA_NAPETI_ZAPNUTA
  if (nactiNapetiVcc() < MIN_VCC_PRO_ZAPIS_MV) { return; }
#endif
  uint16_t h = (uint16_t)(taktFaktor * 10000.0 + 0.5);
  EEPROM.update(KALIB_ADR, 0xA5);
  EEPROM.put(KALIB_ADR + 1, h);
  EEPROM.update(KALIB_ADR + 3, kalibKontrola(h));
  taktFaktorUlozeny = taktFaktor; }

// Baud pro Serial.begin(), aby skutečná rychlost UARTu byla GPS_BAUD_MODULU.
unsigned long gpsBaudSKorekci() { return (unsigned long)(GPS_BAUD_MODULU / taktFaktor + 0.5); }

void gpsOtevriUart(unsigned long baud)
{ Serial.end();
  Serial.begin(baud);
  gpsAktBaud = baud;
  gpsDelka = 0;
  gpsVRadku = false; }

// Volá parser pro každý RMC. cs = čas GPS v setinách s od půlnoci (-1 = neznámý).
void kalibrujTakt(bool maFix, long cs)
{ if (!maFix || cs < 0) { return; }
  unsigned long ted = millis();
  if (kalibZacatekCs < 0) { kalibZacatekCs = cs; kalibZacatekMs = ted; return; }

  long d = cs - kalibZacatekCs;
  if (d < 0) { d += 8640000L; }                    // přes půlnoc
  unsigned long m = ted - kalibZacatekMs;
  if (d < KALIB_OKNO_CS)
  { if (m > 300000UL) { kalibZacatekCs = cs; kalibZacatekMs = ted; }   // čas GPS stojí = nesmysl
    return; }

  float f = (float)m / ((float)d * 10.0);         // ms MCU / ms GPS
  kalibZacatekCs = cs;                             // další okno
  kalibZacatekMs = ted;
  if (f < KALIB_MIN || f > KALIB_MAX) { return; }  // skok času v modulu apod.

  taktFaktor = f;
  nastavTachoMez();
  if (fabs(taktFaktor - taktFaktorUlozeny) > KALIB_PRAH_ZAPISU) { ulozKalibraci(); }

  // Takt ujel -> UART přenastavit dřív, než se spojení rozpadne.
  unsigned long idealni = gpsBaudSKorekci();
  unsigned long rozdil = (idealni > gpsAktBaud) ? idealni - gpsAktBaud : gpsAktBaud - idealni;
  if (rozdil > gpsAktBaud / 100UL) { gpsOtevriUart(idealni); }
}


// ============================================================
// 5) GPS - KONFIGURACE MODULU (UBX)
// ============================================================
// Modul po zapnutí jede 1 Hz a posílá všechny věty. Tady mu (jen do RAM,
// po každém startu znovu) řekneme: 5 Hz, jen RMC + GGA.
//   M8:  UBX-CFG-MSG (zap/vyp věty) + UBX-CFG-RATE (perioda)
//   M10: UBX-CFG-VALSET (klíče z M10 interface description)
// Když modul příkaz nezná, odpoví NAK a jede dál s továrním nastavením.

// Pošle jednu UBX zprávu (synchronizace, hlavička, data, kontrolní součet).
void gpsPosliUbx(byte trida, byte id, const uint8_t *data, byte delka)
{
  wdt_reset();

  uint8_t hlavicka[4] = { trida, id, delka, 0 };   // délka dat LSB, MSB
  uint8_t ckA = 0, ckB = 0;

  Serial.write(0xB5);
  Serial.write(0x62);
  for (byte i = 0; i < 4; i++)     { Serial.write(hlavicka[i]); ckA += hlavicka[i]; ckB += ckA; }
  for (byte i = 0; i < delka; i++) { Serial.write(data[i]);     ckA += data[i];     ckB += ckA; }
  Serial.write(ckA);
  Serial.write(ckB);

  Serial.flush();
  delay(10);
}

#if GPS_MODUL == GPS_MODUL_M8

// ID NMEA vět pro UBX-CFG-MSG (třída 0xF0)
const byte NMEA_ID_GGA = 0x00;
const byte NMEA_ID_GLL = 0x01;
const byte NMEA_ID_GSA = 0x02;
const byte NMEA_ID_GSV = 0x03;
const byte NMEA_ID_RMC = 0x04;
const byte NMEA_ID_VTG = 0x05;

// UBX-CFG-MSG krátká forma: věta se posílá každé N-té měření na aktuálním portu (0 = vypnout).
void gpsNastavVetuM8(byte idVety, byte delitel)
{
  uint8_t data[3] = { 0xF0, idVety, delitel };
  gpsPosliUbx(0x06, 0x01, data, 3);
}

void gpsKonfiguruj()
{
  // Věty, které nepotřebujem, pryč (šetří přenos při 9600 Bd).
  gpsNastavVetuM8(NMEA_ID_GLL, 0);
  gpsNastavVetuM8(NMEA_ID_GSA, 0);
  gpsNastavVetuM8(NMEA_ID_VTG, 0);
  gpsNastavVetuM8(NMEA_ID_GSV, 0);

  // RMC (rychlost, fix) každé měření, GGA (satelity) každé N-té.
  gpsNastavVetuM8(NMEA_ID_RMC, 1);
  gpsNastavVetuM8(NMEA_ID_GGA, GPS_GGA_DELITEL);

  // Nakonec rychlost měření: UBX-CFG-RATE (measRate ms, navRate 1, timeRef 1 = GPS čas).
  uint8_t data[6] = { (uint8_t)(GPS_RATE_MS & 0xFF), (uint8_t)(GPS_RATE_MS >> 8), 1, 0, 1, 0 };
  gpsPosliUbx(0x06, 0x08, data, 6);
}

#elif GPS_MODUL == GPS_MODUL_M10

const uint32_t UBX_KLIC_RATE_MEAS = 0x30210001UL;  // CFG-RATE-MEAS (U2, ms)
const uint32_t UBX_KLIC_NMEA_RMC  = 0x209100acUL;  // CFG-MSGOUT-NMEA_ID_RMC_UART1 (U1)
const uint32_t UBX_KLIC_NMEA_GGA  = 0x209100bbUL;  // ... GGA
const uint32_t UBX_KLIC_NMEA_GLL  = 0x209100caUL;  // ... GLL
const uint32_t UBX_KLIC_NMEA_GSA  = 0x209100c0UL;  // ... GSA
const uint32_t UBX_KLIC_NMEA_GSV  = 0x209100c5UL;  // ... GSV
const uint32_t UBX_KLIC_NMEA_VTG  = 0x209100b1UL;  // ... VTG

// Pošle UBX-CFG-VALSET (vrstva RAM) s jedním klíčem a hodnotou o velikosti 1 nebo 2 bajty.
void gpsNastavKlic(uint32_t klic, uint16_t hodnota, byte velikost)
{
  uint8_t data[10];
  byte n = 0;

  data[n++] = 0;                         // verze
  data[n++] = 0x01;                      // vrstva: RAM
  data[n++] = 0;                         // rezervováno
  data[n++] = 0;
  for (byte i = 0; i < 4; i++) { data[n++] = (klic >> (8 * i)) & 0xFF; }
  for (byte i = 0; i < velikost; i++) { data[n++] = (hodnota >> (8 * i)) & 0xFF; }

  gpsPosliUbx(0x06, 0x8A, data, n);      // třída CFG, ID VALSET
}

void gpsKonfiguruj()
{
  // Věty, které nepotřebujem, pryč (šetří přenos při 9600 Bd).
  gpsNastavKlic(UBX_KLIC_NMEA_GLL, 0, 1);
  gpsNastavKlic(UBX_KLIC_NMEA_GSA, 0, 1);
  gpsNastavKlic(UBX_KLIC_NMEA_VTG, 0, 1);
  gpsNastavKlic(UBX_KLIC_NMEA_GSV, 0, 1);

  // RMC (rychlost, fix) každé měření, GGA (satelity) každé N-té.
  gpsNastavKlic(UBX_KLIC_NMEA_RMC, 1, 1);
  gpsNastavKlic(UBX_KLIC_NMEA_GGA, GPS_GGA_DELITEL, 1);

  // Nakonec rychlost měření.
  gpsNastavKlic(UBX_KLIC_RATE_MEAS, GPS_RATE_MS, 2);
}

#else
#error "GPS_MODUL: nastav GPS_MODUL_M8 nebo GPS_MODUL_M10"
#endif

// ============================================================
// 6) PŘERUŠENÍ - TACHO
// ============================================================

void snimacTachoPreruseni()
{ unsigned long ted = micros();
  if (tachoIsrCasPoslednihoPulzuUs == 0)
  { tachoIsrCasPoslednihoPulzuUs = ted;
    return;}
  unsigned long interval = ted - tachoIsrCasPoslednihoPulzuUs;

    // Bordel od zapalování - pokud je pulz moc brzo, ignorujem ho.
  if (interval < tachoMinMezeraUs)
  { return;}

  tachoIsrDelkaPoslednihoIntervaluUs = interval;
  tachoIsrCasPoslednihoPulzuUs = ted;
  tachoIsrMameNovyPulz = true;}

// ============================================================
// 7) GPS - PŘÍJEM A PARSER NMEA
// ============================================================

// Vrátí začátek aktuálního pole a posune kurzor za čárku. Prázdná pole zachová.
char *dalsiPole(char **kurzor)
{
  static char prazdne[] = "";
  char *zacatek = *kurzor;
  if (zacatek == NULL) { return prazdne; }

  char *carka = strchr(zacatek, ',');
  if (carka != NULL)
  { *carka = '\0';
    *kurzor = carka + 1; }
  else
  { *kurzor = NULL; }
  return zacatek;
}

// --- Čas z RMC ---
bool jsouCislice(const char *p, byte n)
{ for (byte i = 0; i < n; i++) { if (p[i] < '0' || p[i] > '9') { return false; } }
  return true; }

byte dveCislice(const char *p) { return (p[0] - '0') * 10 + (p[1] - '0'); }

// Jedna hex číslice ('0'-'9', 'A'-'F', 'a'-'f') -> 0-15, jinak 0xFF.
// (Náhrada strtol: ten by zabral ~0,5 kB flash.)
byte hexCislice(char c)
{ if (c >= '0' && c <= '9') { return c - '0'; }
  c |= 0x20;                                     // velké písmeno -> malé
  if (c >= 'a' && c <= 'f') { return c - 'a' + 10; }
  return 0xFF; }

// Desetinné číslo z NMEA pole ("12.345") -> float. Prázdné pole = 0.
// (Náhrada atof: ten by zabral ~0,7 kB flash.)
float nmeaNaFloat(const char *s)
{ unsigned long cislo = 0;
  float delitel = 1.0;
  bool zaTeckou = false;
  for (; *s; s++)
  { if (*s == '.') { zaTeckou = true; continue; }
    if (*s < '0' || *s > '9') { break; }
    if (cislo < 100000000UL)                     // víc platných číslic GPS nedává
    { cislo = cislo * 10 + (*s - '0');
      if (zaTeckou) { delitel *= 10.0; } } }
  return cislo / delitel; }

// Čas "hhmmss.ss" a datum "ddmmyy". Prázdné = modul čas ještě nezná -> nic.
void zpracujGpsCas(const char *cas, const char *datum)
{ if (strlen(cas) < 6 || strlen(datum) < 6) { return; }
  if (!jsouCislice(cas, 6) || !jsouCislice(datum, 6)) { return; }
  gpsCasH = dveCislice(cas);
  gpsCasM = dveCislice(cas + 2);
  gpsCasS = dveCislice(cas + 4);
  gpsCasSetiny = 0;                             // "hhmmss.ss": zlomek sekundy, je-li
  if (cas[6] == '.' && cas[7] >= '0' && cas[7] <= '9')
  { gpsCasSetiny = (cas[7] - '0') * 10;
    if (cas[8] >= '0' && cas[8] <= '9') { gpsCasSetiny += cas[8] - '0'; } }
  gpsDen = dveCislice(datum);
  gpsMesic = dveCislice(datum + 2);
  gpsRok = dveCislice(datum + 4);
  gpsCasPrijatMs = millis();
  if (gpsCasPrijatMs == 0) { gpsCasPrijatMs = 1; } }

// "hhmmss.ss" -> setiny sekundy od půlnoci, -1 = neplatné.
long casNaSetiny(const char *cas)
{ if (strlen(cas) < 6 || !jsouCislice(cas, 6)) { return -1; }
  long cs = ((long)dveCislice(cas) * 3600L + dveCislice(cas + 2) * 60L + dveCislice(cas + 4)) * 100L;
  if (cas[6] == '.' && cas[7] >= '0' && cas[7] <= '9')
  { cs += (cas[7] - '0') * 10;
    if (cas[8] >= '0' && cas[8] <= '9') { cs += cas[8] - '0'; } }
  return cs; }

// Zpracuje jednu kompletní větu (bez '$', bez CR/LF).
void zpracujNmeaRadek()
{
  // Kontrola checksumu: XOR všeho mezi '$' a '*'.
  char *hvezdicka = strchr(gpsRadek, '*');
  if (hvezdicka == NULL || strlen(hvezdicka) < 3) { return; }

  byte soucet = 0;
  for (char *p = gpsRadek; p < hvezdicka; p++) { soucet ^= (byte)*p; }

  byte horni = hexCislice(hvezdicka[1]);
  byte dolni = hexCislice(hvezdicka[2]);
  if (horni > 15 || dolni > 15) { return; }                  // nesmysl místo checksumu
  if (soucet != (byte)((horni << 4) | dolni)) { return; }   // rozbitá věta = zahodit

  *hvezdicka = '\0';
  gpsCasPosledniVetyMs = millis();   // modul žije

#if GPS_KONFIGURACE
  // První platná věta = modul je vzhůru, teď má smysl ho nakonfigurovat.
  if (!gpsKonfigurovano)
  { gpsKonfigurovano = true;
    gpsKonfiguruj();
    gpsCasKonfiguraceMs = millis();
    return; }
#endif

  if (strlen(gpsRadek) < 6) { return; }

#if GPS_KONFIGURACE
  // Chodí věta, kterou konfigurace vypíná -> modul se restartoval (třeba pokles
  // napětí při startování motoru) a jede zas 1 Hz s továrním nastavením.
  // Konfigurace znovu, max. 1x za GPS_REKONFIGURACE_MS (mezitím doběhnou věty,
  // které měl modul ještě v bufferu, a modul bez podpory příkazů se nezahltí).
  const char *typ = gpsRadek + 2;                          // GSV, GSA, GLL nebo VTG
  bool vypnutaVeta = (typ[0] == 'G' && typ[1] == 'S' && (typ[2] == 'V' || typ[2] == 'A')) ||
                     (typ[0] == 'G' && typ[1] == 'L' && typ[2] == 'L') ||
                     (typ[0] == 'V' && typ[1] == 'T' && typ[2] == 'G');
  if (vypnutaVeta && millis() - gpsCasKonfiguraceMs > GPS_REKONFIGURACE_MS)
  { gpsKonfiguruj();
    gpsCasKonfiguraceMs = millis();
    return; }
#endif

  // Věty se liší jen třemi písmeny za talkerem (GN/GP/...): GNRMC, GPRMC, GNGGA...
  if (strncmp(gpsRadek + 2, "RMC", 3) == 0)
  {
    char *kurzor = gpsRadek;
    dalsiPole(&kurzor);                                    // 0 = název věty
    char *cas = dalsiPole(&kurzor);                        // 1 = UTC čas hhmmss.ss
    char *status = dalsiPole(&kurzor);                     // 2 = A (fix) / V (bez fixu)
    for (byte i = 0; i < 4; i++) { dalsiPole(&kurzor); }   // 3-6 = poloha
    char *uzly = dalsiPole(&kurzor);                       // 7 = rychlost v uzlech
    dalsiPole(&kurzor);                                    // 8 = kurz
    char *datum = dalsiPole(&kurzor);                      // 9 = datum ddmmyy

    zpracujGpsCas(cas, datum);

    long casCs = casNaSetiny(cas);
    kalibrujTakt(status[0] == 'A', casCs);
    zpracujGpsRychlost(status[0] == 'A', nmeaNaFloat(uzly) * 1.852, casCs);   // 1 uzel = 1,852 km/h
  }
  else if (strncmp(gpsRadek + 2, "GGA", 3) == 0)
  {
    char *kurzor = gpsRadek;
    for (byte i = 0; i < 7; i++) { dalsiPole(&kurzor); }   // 0-6 = název, čas, poloha, kvalita
    int pocet = atoi(dalsiPole(&kurzor));                  // 7 = počet satelitů ve fixu
    if (pocet < 0) { pocet = 0; }
    if (pocet > 99) { pocet = 99; }
    gpsPocetSatelitu = (byte)pocet;
  }
}

// Čte bajty z UARTu a skládá věty. Volat často (loop + mezi stránkami displeje),
// jinak přeteče 64 B RX buffer.
void nactiGpsBajty()
{
  while (Serial.available())
  {
    char c = (char)Serial.read();

    if (c == '$')                       // začátek věty (i uprostřed rozbité = nová synchronizace)
    { gpsDelka = 0;
      gpsVRadku = true;
      continue; }

    if (!gpsVRadku) { continue; }

    if (c == '\r' || c == '\n')         // konec věty
    { gpsVRadku = false;
      gpsRadek[gpsDelka] = '\0';
      zpracujNmeaRadek();
      continue; }

    if (gpsDelka < GPS_RADEK_MAX - 1)
    { gpsRadek[gpsDelka++] = c; }
    else
    { gpsVRadku = false; }              // moc dlouhé = smetí
  }
}

// ============================================================
// 8) FILTR TACHA
// ============================================================

float vyhladRpm(float noveMereniRpm)
{ tachoKalman_p = tachoKalman_p + TACHO_KALMAN_Q;
  float zisk = tachoKalman_p / (tachoKalman_p + TACHO_KALMAN_R);
  tachoKalman_x = tachoKalman_x + zisk * (noveMereniRpm - tachoKalman_x);
  tachoKalman_p = (1.0 - zisk) * tachoKalman_p;
  return tachoKalman_x;
}

bool jePulzTachaDuveryhodny(float suroveRpm)
{ if (suroveRpm > MAX_ROZUMNE_RPM ||
      suroveRpm < MIN_ROZUMNE_RPM)
  { return false;}

  if (motorBezi)
  { float rozdil = fabs(suroveRpm - tachoKalman_x);

    if (rozdil > MAX_SKOK_RPM)
    { bool souhlasiSPredchozim =
        tachoMamePredchoziPulz &&
        fabs(suroveRpm - posledniSuroveRpm)
          < MAX_ROZDIL_SOUSEDNICH_PULZU_RPM;

      if (souhlasiSPredchozim) // Dva pulzy po sobě sedí -> motor fakt změnil otáčky.
      { tachoKalman_x = suroveRpm;
        tachoKalman_p = 1.0;
      } else { return false;}
    }}
  return true;}


// ============================================================
// 9A) HEARTBEAT LED (diagnostické blikání LED D13)
// ============================================================

// Timer2 -> jeden "tik" cca 16 ms.
// V ISR čeká 16 tiků (~256 ms), než LED přepne. Běží nezávisle na loop().

void nastavHeartbeatTimer()
{ pinMode(13, OUTPUT);
  TCCR2A = (1 << WGM21);                              // CTC mód
  TCCR2B = (1 << CS22) | (1 << CS21) | (1 << CS20);   // prescaler 1024
  OCR2A = 249;                                         // perioda ~16 ms
  TIMSK2 = (1 << OCIE2A);                              // povolit přerušení
}

ISR(TIMER2_COMPA_vect)
{ heartbeatPocitadloPreruseni++;
  if (heartbeatPocitadloPreruseni >= 16)   // ~16 x 16 ms ≈ 256 ms
  { heartbeatPocitadloPreruseni = 0;
    digitalWrite(13, !digitalRead(13));  }
}

// ============================================================
// 9B) ÚVODNÍ LOGO
// ============================================================

void zobrazUvodniLogo()
{ pinMode(13, OUTPUT);

#if UVODNI_LOGO
  const int VYSKA_OBLASTI_LOGA = 50;
  int x = (128 - STADION_WIDTH) / 2;
  int y = (VYSKA_OBLASTI_LOGA - STADION_HEIGHT) / 2;
#endif

  // Page buffer: kreslení se opakuje pro každou část displeje.
  u8g2.firstPage();
  do
  {
#if UVODNI_LOGO
    u8g2.drawXBMP(x, y, STADION_WIDTH, STADION_HEIGHT, logo_stadion);
#endif
    u8g2.setFont(u8g2_font_5x7_tr);
    u8g2.setCursor(0, 64);
    u8g2.print((__FlashStringHelper*)FW_VERZE); }
  while (u8g2.nextPage());

  const unsigned long krokMs =
    LOGO_DOBA_ZOBRAZENI_MS / (LOGO_POCET_BLIKNUTI * 2);

  for (byte i = 0; i < LOGO_POCET_BLIKNUTI; i++)
  { digitalWrite(13, HIGH);
    delay(krokMs);
    digitalWrite(13, LOW);
    delay(krokMs); }
}

// ============================================================
// 10) HLAVNÍ SMYČKA - SETUP
// ============================================================

void setup()

{ // Po resetu watchdogem by mohl zůstat běžet s krátkým limitem.
  MCUSR = 0;
  wdt_disable();
  wdt_enable(WDTO_8S);

  // === I2C BUS CLEAR ===
  // zvon na hajzl pro I2C. aka defibrilátor = kurva důležité.

  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(10);

  bool byloZaseknute = (digitalRead(SDA) == LOW);
  if (byloZaseknute) {
    // 9 hodinových pulzů
    for (int i = 0; i < 9; i++) {
      if (digitalRead(SDA) == HIGH) break; // Displej už pustil SDA, můžeme se na to vyjebat
      pinMode(SCL, OUTPUT);
      digitalWrite(SCL, LOW);
      delayMicroseconds(5);
      pinMode(SCL, INPUT_PULLUP);
      delayMicroseconds(5);
    }

    // STOP podmínka - VŽDY, když jsme dělali clearing
    pinMode(SCL, OUTPUT);
    digitalWrite(SCL, LOW);       // SCL = LOW
    delayMicroseconds(5);
    pinMode(SDA, OUTPUT);
    digitalWrite(SDA, LOW);       // SDA = LOW
    delayMicroseconds(5);
    pinMode(SCL, INPUT_PULLUP);   // SCL jde HIGH
    delayMicroseconds(5);
    pinMode(SDA, INPUT_PULLUP);   // SDA LOW->HIGH při SCL=HIGH = STOP
    delayMicroseconds(5);
  }

  // Obnovení běžného I2C režimu
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);


  u8g2.begin();

  // GPS: HW UART (D0/D1), baud s korekcí taktu z EEPROM.
  nactiKalibraci();
  gpsOtevriUart(gpsBaudSKorekci());

  // Tacho: D3 / INT1.
  pinMode(TACHO_PIN, INPUT_PULLUP);

  // Magic number nesedí = studený start (v RAM je bordel).
  // Sedí = reset za jízdy, TRIP a TOP zůstávají.
  bool studenyStart = (tripMagic != TRIP_MAGIC);
  if (studenyStart)
  { tripMetry = 0;
    topRychlostKmh = 0;
    topRpm = 0;
    tripMagic = TRIP_MAGIC;

    zobrazUvodniLogo();     // logo jen při studeném startu
  }

  // Během loga se RX buffer zaplnil starými větami - zahodit.
  while (Serial.available()) { Serial.read(); }

  // Heartbeat běží od teď dál, nezávisle na zbytku programu.
  nastavHeartbeatTimer();

  nactiOdoZEEPROM();
  odoNaposledyUlozeno = odoMetry;

  // Přerušení pro otáčky motoru.
  attachInterrupt(digitalPinToInterrupt(TACHO_PIN), snimacTachoPreruseni, FALLING);

  vykresliDashboard();
  gpsPosledniAutobaudMs = millis();

  // Přezbrojení na přísný 2s watchdog PRO BĚŽNÝ PROVOZ
  wdt_enable(WDTO_2S);
}

// ============================================================
// 11) ZPRACOVÁNÍ GPS RYCHLOSTI A ODO
// ============================================================

// Volá parser při každé větě RMC.
void zpracujGpsRychlost(bool maFix, float rychlostKmh, long casCs)
{
  unsigned long ted = millis();

  // Čas od minulého RMC (pro integraci vzdálenosti), pak teprve přepsat.
  // Přednostně z časových značek GPS (přesné, nezávislé na taktu MCU),
  // jinak z millis() s korekcí taktu.
  static long posledniCasCs = -1;
  unsigned long dtMs;
  bool mameReferenci;
  if (casCs >= 0 && posledniCasCs >= 0)
  { long d = casCs - posledniCasCs;
    if (d < 0) { d += 8640000L; }                  // přes půlnoc
    dtMs = (unsigned long)d * 10UL;
    mameReferenci = (d > 0) && (dtMs <= GPS_MAX_MEZERA_MS); }
  else
  { dtMs = (unsigned long)((ted - gpsCasPoslednihoRmcMs) / taktFaktor);
    mameReferenci = (gpsCasPoslednihoRmcMs != 0) && (dtMs <= GPS_MAX_MEZERA_MS); }
  posledniCasCs = casCs;
  gpsCasPoslednihoRmcMs = ted;

  gpsMaFix = maFix;

  // Bez fixu rychlost neexistuje.
  if (!maFix)
  { zobrazenaRychlostKmh = 0;
    gpsRychlostVyhlazena = 0;
    return; }

  // Nesmysl = vzorek ignorujem.
  if (rychlostKmh > MAX_ROZUMNA_RYCHLOST_KMH)
  { return; }

  // Stojíme (GPS šum): rychlost 0, do ODO nic.
  if (rychlostKmh < GPS_MIN_KMH)
  { zobrazenaRychlostKmh = 0;
    gpsRychlostVyhlazena = 0;
    return; }

  // Lehké vyhlazení (první hodnota po stání se bere rovnou).
  if (gpsRychlostVyhlazena == 0)
  { gpsRychlostVyhlazena = rychlostKmh; }
  else
  { gpsRychlostVyhlazena += GPS_VYHLAZENI * (rychlostKmh - gpsRychlostVyhlazena); }

  zobrazenaRychlostKmh = (unsigned int)(gpsRychlostVyhlazena + 0.5);

  //TOP SPEED
  if (zobrazenaRychlostKmh > topRychlostKmh)
  { topRychlostKmh = zobrazenaRychlostKmh; }

  if (!mameReferenci) { return; }

  // Akumulace zlomkových metrů: v [m/s] * dt [s].
  static float zbytekMetruAkumulator = 0.0;
  zbytekMetruAkumulator += (rychlostKmh / 3.6) * (dtMs / 1000.0);
  if (zbytekMetruAkumulator >= 1.0)
  {    unsigned long celeMetry =
      (unsigned long)zbytekMetruAkumulator;
    odoMetry += celeMetry;
    tripMetry += celeMetry;
    zbytekMetruAkumulator -= celeMetry;
  }

  // EEPROM zápis po 100 m.
  if (odoMetry - odoNaposledyUlozeno >= KROK_ULOZENI_M)
  { if (ulozOdoDoEEPROM(odoMetry))
    { odoNaposledyUlozeno = odoMetry; }}
}

// ============================================================
// 12) ZPRACOVÁNÍ TACHA
// ============================================================

void zpracujNovyTachoPulzPokudExistuje()
{ if (!tachoIsrMameNovyPulz)
  { return; }

  unsigned long intervalUs;

  noInterrupts();
  intervalUs = tachoIsrDelkaPoslednihoIntervaluUs;
  tachoIsrMameNovyPulz = false;
  interrupts();

  // 1 pulz = 1 otáčka / PULZY_NA_OTACKU.
  // 60 000 000 us za minutu / perioda / pulzy_na_otacku = RPM.
  float suroveRpm =
    (60000000.0 / intervalUs) / PULZY_NA_OTACKU * taktFaktor;   // korekce taktu MCU

  if (!jePulzTachaDuveryhodny(suroveRpm))
  {tachoMamePredchoziPulz = false; return;}

  tachoMamePredchoziPulz = true;
  posledniSuroveRpm = suroveRpm;
  motorBezi = true;

  float vyhlazeneRpm = vyhladRpm(suroveRpm);
  zobrazeneRpm = (unsigned int)(vyhlazeneRpm + 0.5);

  if (zobrazeneRpm > topRpm)
  { topRpm = zobrazeneRpm; }
}

// ============================================================
// 13) KONTROLA ZTRÁTY GPS
// ============================================================

void zkontrolujZtratuGps()
{
  unsigned long ted = millis();

  // Dlouho bez RMC: rychlost neznáme -> 0, fix neplatí.
  if (gpsCasPoslednihoRmcMs != 0 && ted - gpsCasPoslednihoRmcMs > GPS_TIMEOUT_MS)
  { zobrazenaRychlostKmh = 0;
    gpsRychlostVyhlazena = 0;
    gpsMaFix = false;
  }

  // Dlouho bez jakékoliv platné věty: modul nekomunikuje.
  gpsKomunikuje = (gpsCasPosledniVetyMs != 0) &&
                  (ted - gpsCasPosledniVetyMs <= GPS_TIMEOUT_MS);
}

// --- AUTOBAUD: změří délku bitu na D0 (Timer1) a vrátí baud pro Serial.begin() ---
// Vrací 0, když se nic rozumného nenaměřilo. Blokuje s vypnutým přerušením max ~2x 1 s,
// proto se volá jen když GPS nekomunikuje.
unsigned long gpsZmerBaud()
{ byte hist[64];                        // histogram délek pulzů, bin = 4 us (při 16 MHz)
  memset(hist, 0, sizeof(hist));
  uint32_t suma = 0;
  uint16_t pocet = 0;
  uint16_t od = 0, doT = 0;

  for (byte pruchod = 0; pruchod < 2; pruchod++)
  { if (pruchod == 1)
    { // nejkratší výrazný vrchol = 1 bit
      byte maxV = 0;
      for (byte i = 3; i < 64; i++) { if (hist[i] > maxV) { maxV = hist[i]; } }
      byte bin = 0;
      for (byte i = 3; i < 64; i++)
      { if (hist[i] >= 3 && hist[i] >= (uint16_t)maxV * 3 / 10)
        { bin = i;
          for (byte j = i; j < i + 3 && j < 64; j++) { if (hist[j] > hist[bin]) { bin = j; } }
          break; } }
      if (bin == 0) { return 0; }
      uint16_t stred = bin * 8 + 4;     // tiky (0,5 us)
      od = (uint32_t)stred * 85 / 100;
      doT = (uint32_t)stred * 115 / 100; }

    wdt_reset();
    uint8_t sreg = SREG;
    cli();
    uint8_t t1a = TCCR1A, t1b = TCCR1B;
    TCCR1A = 0;
    TCCR1B = _BV(CS11);                 // F_CPU/8
    TCNT1 = 0;
    TIFR1 = _BV(TOV1);
    byte posl = PIND & 1;
    uint16_t tPosl = TCNT1;
    byte ovf = 0, ovfCelkem = 0;
    uint16_t pulzu = 0;

    while (ovfCelkem < 30 && pulzu < 200)            // max ~1 s
    { if (TIFR1 & _BV(TOV1)) { TIFR1 = _BV(TOV1); if (ovf < 2) { ovf++; } ovfCelkem++; }
      byte v = PIND & 1;
      if (v != posl)
      { uint16_t ted = TCNT1;
        bool dlouhy = (ovf > 1) || (ovf == 1 && ted >= tPosl);
        uint16_t w = ted - tPosl;
        if (!dlouhy && w >= 40 && w <= 4000)         // 20 us .. 2 ms
        { pulzu++;
          if (pruchod == 0)
          { byte bin = w / 8;
            if (bin < 64 && hist[bin] < 255) { hist[bin]++; } }
          else if (w >= od && w <= doT)
          { suma += w; pocet++; } }
        posl = v; tPosl = ted; ovf = 0; } }

    TCCR1A = t1a; TCCR1B = t1b;
    SREG = sreg;
    wdt_reset(); }

  if (pocet < 20) { return 0; }
  return (F_CPU / 8UL) * pocet / suma;    // max 2e6 * 200 = 4e8, vejde se do 32 bitů
}

// Když GPS nekomunikuje: zkusit baud s korekcí, a když ani to ne, změřit ho na D0.
void gpsHlidejSpojeni()
{ if (gpsKomunikuje) { gpsAutobaudInterval = GPS_AUTOBAUD_MS; return; }

  unsigned long ted = millis();
  if (ted - gpsPosledniAutobaudMs < gpsAutobaudInterval) { return; }

  // Leze vůbec něco po D0? (bez vypnutí přerušení, max 600 ms = pokryje mezeru i při 1 Hz)
  bool aktivni = false;
  byte p = PIND & 1;
  while (millis() - ted < 600UL) { if ((PIND & 1) != p) { aktivni = true; break; } }

  unsigned long b = 0;
  if (aktivni)
  { Serial.end();
    b = gpsZmerBaud(); }

  if (b != 0)
  { // Blízko očekávané hodnoty -> vzít přesnou z kalibrace.
    unsigned long ocekavany = gpsBaudSKorekci();
    if (b > ocekavany * 0.97 && b < ocekavany * 1.03) { b = ocekavany; }
    gpsOtevriUart(b);
    gpsKonfigurovano = false;            // po obnovení spojení znovu poslat konfiguraci
    gpsAutobaudInterval = GPS_AUTOBAUD_MS; }
  else
  { gpsOtevriUart(gpsBaudSKorekci());
    gpsAutobaudInterval *= 2;            // GPS asi chybí: zkoušet čím dál méně často
    if (gpsAutobaudInterval > GPS_AUTOBAUD_MAX_MS) { gpsAutobaudInterval = GPS_AUTOBAUD_MAX_MS; } }

  gpsPosledniAutobaudMs = millis(); }

// ============================================================
// 14) KONTROLA ZASTAVENÍ TACHA
// ============================================================

void zkontrolujJestliStojimeTacho()
{
  unsigned long casPoslednihoPulzu;

  noInterrupts();
  casPoslednihoPulzu =
    tachoIsrCasPoslednihoPulzuUs;
  interrupts();

  bool mameAsponJedenPulz =
    (casPoslednihoPulzu != 0);

  unsigned long dobaBezPulzuUs =
    micros() - casPoslednihoPulzu;

  if (mameAsponJedenPulz &&
      dobaBezPulzuUs >
        CAS_DO_ZASTAVENI_TACHO_MS * 1000UL)
  {
    tachoKalman_x = 0;
    tachoKalman_p = 1;
    zobrazeneRpm = 0;
    tachoMamePredchoziPulz = false;
    motorBezi = false;
  }
}

// ============================================================
// 15) LOOP
// ============================================================

void loop()
{
  // Watchdog krmíme pravidelně, jinak MCU udělá reset.
  wdt_reset();

  nactiGpsBajty();
  zpracujNovyTachoPulzPokudExistuje();

  zkontrolujZtratuGps();
  gpsHlidejSpojeni();
  zkontrolujJestliStojimeTacho();

  unsigned long ted = millis();

  if (ted - displejNaposledyCas > DISPLEJ_INTERVAL_MS)
  {
    vykresliDashboard();
    displejNaposledyCas = ted;
  }
}

// ============================================================
// 16) DISPLEJ
// ============================================================

// Zapíše kladné číslo desítkově a ukončí nulou. Vrací ukazatel na tu nulu,
// aby šlo psát dál. (Náhrada snprintf: ten by zabral ~1,3 kB flash.)
char *zapisCislo(char *cil, unsigned long cislo)
{ char obracene[10];                             // 4294967295 = 10 číslic
  byte n = 0;
  do { obracene[n++] = '0' + (cislo % 10); cislo /= 10; } while (cislo > 0);
  while (n > 0) { *cil++ = obracene[--n]; }
  *cil = '\0';
  return cil; }

// --- Hodiny: UTC z GPS -> místní čas ---
// Den v týdnu, 0 = neděle (Sakamoto).
byte denVTydnu(int rok, byte mesic, byte den)
{ static const byte t[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
  if (mesic < 3) { rok--; }
  return (rok + rok / 4 - rok / 100 + rok / 400 + t[mesic - 1] + den) % 7; }

// EU: letní čas od poslední neděle v březnu 01:00 UTC do poslední neděle v říjnu 01:00 UTC.
bool jeLetniCas(int rok, byte mesic, byte den, byte hodinaUtc)
{ if (mesic < 3 || mesic > 10) { return false; }
  if (mesic > 3 && mesic < 10) { return true; }
  byte posledniNedele = 31 - denVTydnu(rok, mesic, 31);   // březen i říjen mají 31 dní
  if (mesic == 3) { return den > posledniNedele || (den == posledniNedele && hodinaUtc >= 1); }
  return den < posledniNedele || (den == posledniNedele && hodinaUtc < 1); }

// Připraví hodinyText (prázdný = čas neznáme nebo je moc starý).
void pripravHodiny()
{ hodinyText[0] = '\0';
#if HODINY_ZAPNUTE
  if (gpsCasPrijatMs == 0) { return; }
  unsigned long stariMs = millis() - gpsCasPrijatMs;
  if (stariMs > HODINY_PLATNOST_MS) { return; }

  long posun = CASOVA_ZONA_H;
#if LETNI_CAS_EU
  if (jeLetniCas(2000 + gpsRok, gpsMesic, gpsDen, gpsCasH)) { posun++; }
#endif
  // Zlomek sekundy z RMC + doba od příjmu (millis běží o taktFaktor pomaleji), v setinách.
  long setiny = gpsCasSetiny + (long)(stariMs / taktFaktor / 10.0);
  long sekundy = (long)gpsCasH * 3600L + gpsCasM * 60L + gpsCasS
                 + setiny / 100L + posun * 3600L;
  sekundy %= 86400L;
  if (sekundy < 0) { sekundy += 86400L; }

  byte casti[3] = { (byte)(sekundy / 3600L), (byte)((sekundy / 60L) % 60L), (byte)(sekundy % 60L) };
#if HODINY_SEKUNDY
  const byte pocet = 3;
#else
  const byte pocet = 2;
#endif
  byte n = 0;
  for (byte i = 0; i < pocet; i++)
  { if (i > 0) { hodinyText[n++] = ':'; }
    hodinyText[n++] = '0' + casti[i] / 10;
    hodinyText[n++] = '0' + casti[i] % 10; }
  hodinyText[n] = '\0';
#endif
}

// Ikonka TOP 5x7: (šipka nahoru)
const uint8_t IKONA_TOP[] PROGMEM = {
  0xff, 0xe4, 0xee, 0xff, 0xe4, 0xe4, 0xe4
};

// Ikonky GPS 5x5 = výška číslic v horním řádku
// (XBM: 1 bajt = 1 řádek, nejnižší bit = levý pixel; ikonky jsou symetrické).
// Fix: plný satelit
const uint8_t IKONA_GPS_FIX[] PROGMEM = {
  0x04,   // ..#..
  0x15,   // #.#.#
  0x1F,   // #####
  0x15,   // #.#.#
  0x04    // ..#..
};
// Hledá: prázdný satelit (v displeji bliká)
const uint8_t IKONA_GPS_HLEDA[] PROGMEM = {
  0x04,   // ..#..
  0x15,   // #.#.#
  0x1B,   // ##.##
  0x15,   // #.#.#
  0x04    // ..#..
};
// Bez komunikace s modulem: křížek
const uint8_t IKONA_GPS_NIC[] PROGMEM = {
  0x11,   // #...#
  0x0A,   // .#.#.
  0x04,   // ..#..
  0x0A,   // .#.#.
  0x11    // #...#
};
// Hledám modul: čárka, která se točí (4 fáze, mění se 4x za sekundu)
const uint8_t IKONA_GPS_KOLECKO[4][5] PROGMEM = {
  { 0x04, 0x04, 0x04, 0x04, 0x04 },   // svisle
  { 0x10, 0x08, 0x04, 0x02, 0x01 },   // šikmo /
  { 0x00, 0x00, 0x1F, 0x00, 0x00 },   // vodorovně
  { 0x01, 0x02, 0x04, 0x08, 0x10 }    // šikmo opačně
};

void vykresliDashboard()
{
  // --------------------------------------------------------
  // 16.1) VÝPOČTY A LOGIKA REŽIMŮ (PŘED KRESLENÍM)
  // --------------------------------------------------------
  // Kreslení v page bufferu se opakuje (u "_2_" 4x), takže uvnitř smyčky
  // má být jen kreslení, nic jiného (kromě čtení GPS, viz níž).
  // --------------------------------------------------------

  // Aplikace násobiče pro testovací účely
  unsigned int testRpm = zobrazeneRpm * TEST_MULTIPLIER;
  unsigned int testRychlost = zobrazenaRychlostKmh * TEST_MULTIPLIER;

  // Hystereze a logika přepínání do Režimu Otáčkoměru (Rev Mode)
  if (odoMetry < 100 && testRpm > 0)     // kdyz ma budik najeto 0km, ukazujem tacho.
  {rezimOtackomeru = true;}
  else if (topRychlostKmh == 0 && testRpm > 0)   // túrujem na místě ale ještě jsme nevyjeli: budík je tacho
  {rezimOtackomeru = true;}
  else if (testRychlost == 0 && testRpm >= 5000)  // tůrujem po jízdě, ukazujem tacho.
  {rezimOtackomeru = true;}
  else if (testRychlost > 0 || testRpm < 2400)  // dotůrovali jsme.
  {rezimOtackomeru = false;}

  // RPM ve stovkách (8000 RPM = 80)
  unsigned int rpmStovky = testRpm / 100;

  // TRIP KM celé+desetiny (2.3km)- příprava proměnných pro celý scope
  char tripText[16] = "";
  int sirkaTripu = 0;
  if (tripMetry > 0)
  { unsigned long tripDesetiny = tripMetry / 100UL;
    char *p = tripText;
    *p++ = 't';
    *p++ = ' ';
    p = zapisCislo(p, tripDesetiny / 10);          // "t 12.3"
    *p++ = '.';
    zapisCislo(p, tripDesetiny % 10); }

  pripravHodiny();

  // GPS indikátor: stav a text s počtem satelitů
  byte gpsStav = GPS_STAV_BEZ_KOMUNIKACE;
  if (gpsKomunikuje) { gpsStav = gpsMaFix ? GPS_STAV_FIX : GPS_STAV_HLEDA; }
  else if (millis() - gpsCasPosledniVetyMs < GPS_PRIPOJENI_MS)   // od startu (0 = žádná věta) / od poslední věty
  { gpsStav = GPS_STAV_PRIPOJUJE; }

  char gpsText[4] = "";
  if (gpsKomunikuje) { zapisCislo(gpsText, gpsPocetSatelitu); }

  bool gpsBlikFaze = ((millis() / 500UL) % 2UL) == 0;   // hledání satelitů: ikonka bliká 1 Hz
  byte gpsKoleckoFaze = (millis() / 250UL) % 4;          // hledání modulu: čárka se točí

  // Šířky pro zarovnání doprava (font musí být nastavený před getStrWidth)
  u8g2.setFont(u8g2_font_6x10_tr);
  sirkaTripu = u8g2.getStrWidth(tripText);
  u8g2.setFont(HORNI_FONT);
  int sirkaGps = u8g2.getStrWidth(gpsText);
  int gpsTextX = 128 - sirkaGps;
  int gpsIkonaX = 128 - sirkaGps - (sirkaGps > 0 ? GPS_IKONA_MEZERA : 0) - 5;

  // --------------------------------------------------------
  // 16.2) KRESLENÍ
  // --------------------------------------------------------

  u8g2.firstPage(); do {

    // Mezi stránkami displeje (každá cca 25 ms I2C) dočteme GPS, ať nepřeteče RX buffer.
    nactiGpsBajty();

    // ----------------------------------------------------
    // GPS indikátor vpravo nahoře (společný pro oba layouty)
    // ----------------------------------------------------
    if (gpsStav == GPS_STAV_FIX)
    { u8g2.drawXBMP(gpsIkonaX, GPS_IKONA_Y, 5, 5, IKONA_GPS_FIX); }
    else if (gpsStav == GPS_STAV_HLEDA)
    { if (gpsBlikFaze) { u8g2.drawXBMP(gpsIkonaX, GPS_IKONA_Y, 5, 5, IKONA_GPS_HLEDA); } }
    else if (gpsStav == GPS_STAV_PRIPOJUJE)
    { u8g2.drawXBMP(gpsIkonaX, GPS_IKONA_Y, 5, 5, IKONA_GPS_KOLECKO[gpsKoleckoFaze]); }
    else
    { u8g2.drawXBMP(gpsIkonaX, GPS_IKONA_Y, 5, 5, IKONA_GPS_NIC); }

    if (sirkaGps > 0)
    { u8g2.setFont(HORNI_FONT);
      u8g2.setCursor(gpsTextX, HORNI_BASELINE_Y);
      u8g2.print(gpsText); }

    if (rezimOtackomeru)
    {
      // ====================================================
      // 16.3) TACHO aka RevMode
      // ====================================================

      u8g2.setFont(u8g2_font_logisoso42_tn);
      unsigned int tisiceRpm = testRpm / 1000;
      unsigned int stovkyZbytekRpm = testRpm % 1000;

      if (testRpm < 1000)
      { if (testRpm < 10)       { u8g2.setCursor(50, 45); }
        else if (testRpm < 100) { u8g2.setCursor(33, 45); }
        else                    { u8g2.setCursor(20, 45); }
        u8g2.print(testRpm);}
      else {
        int RpmStartX = (tisiceRpm >= 10) ? -14 : 0;
        u8g2.setCursor(RpmStartX, 45);
        u8g2.print(tisiceRpm);
        // Mezera 10px mezi tisíci a stovkami
        int xKurzor = u8g2.getCursorX() + 10;
        u8g2.setCursor(xKurzor, 45);
        if (stovkyZbytekRpm < 10)       { u8g2.print(F("00")); }
        else if (stovkyZbytekRpm < 100) { u8g2.print('0'); }
        u8g2.print(stovkyZbytekRpm);
      }

      u8g2.setFont(u8g2_font_6x10_tr);
      u8g2.setCursor(0, 64);
      u8g2.print(F("RPM"));

      if (topRpm != 0)   // TOP RPM
      { u8g2.drawXBMP(26, 57, 5, 7, IKONA_TOP);
        u8g2.setCursor(35, 64);
        u8g2.print(topRpm * TEST_MULTIPLIER);}

      if (tripMetry > 100) // TRIP v otáčkoměru
      { u8g2.setCursor(128 - sirkaTripu, 64);
        u8g2.print(tripText);
      }
    }else{


      // ====================================================
      // 16.4) LAYOUT B: SPÍDO
      // ====================================================


    // ----------------------------------------------------
    // RPM vpravo nahoře (ve stovkách RPM). Zobrazí se pokud nějaké otáčky čteme
    // ----------------------------------------------------

    if (testRpm != 0){
      u8g2.setFont(u8g2_font_logisoso24_tn);
      if (rpmStovky < 100) { u8g2.setCursor(99, 31); }  // dvoumístné
      else                 { u8g2.setCursor(85, 31); }  // třímístné
      if (rpmStovky < 10)  { u8g2.print('0'); }         // vodicí nula
      u8g2.print(rpmStovky);
    }

    // ----------------------------------------------------
    // Hodiny vlevo nahoře - jen když je rychlost jednomístná (jinak tam je číslo).
    // ----------------------------------------------------
#if HODINY_ZAPNUTE
    if (testRychlost < 10 && hodinyText[0])
    { u8g2.setFont(HORNI_FONT);
      u8g2.setCursor(HODINY_X, HORNI_BASELINE_Y);
      u8g2.print(hodinyText);
    }
#endif

    // ----------------------------------------------------
    // Velké číslo rychlosti.
    // ----------------------------------------------------

    u8g2.setFont(u8g2_font_logisoso58_tn);

    if (testRychlost < 10)       { u8g2.setCursor(37, 58); }  // (x,y)
    else if (testRychlost < 100) { u8g2.setCursor(6, 58); }
    else                         { u8g2.setCursor(-20, 58); }
    u8g2.print(testRychlost);


    // ----------------------------------------------------
    // TOP SPEED (jen když stojíme a něco už se zaznamenalo).
    // ----------------------------------------------------

    if (testRychlost == 0 && topRychlostKmh != 0)
    { if (testRpm == 0) { u8g2.drawXBMP(98, 17, 5, 7, IKONA_TOP); }  // (šipka nahoru; x,y,w,h)
      else              { u8g2.drawXBMP(0, 10, 5, 7, IKONA_TOP); }

      u8g2.setFont(u8g2_font_6x10_tr);
      if (testRpm == 0) { u8g2.setCursor(106, 24); }
      else              { u8g2.setCursor(7, 17); }
      u8g2.print(topRychlostKmh * TEST_MULTIPLIER);
    }

    // ----------------------------------------------------
    // Drobné nápisy: TRIP, km/h, rpm, ODO
    // ----------------------------------------------------
    u8g2.setFont(u8g2_font_6x10_tr);

    // TRIP, zarovnaný doprava
    //_______________________________________
    if (tripMetry > 90) {
    u8g2.setCursor(128 - sirkaTripu, 64);
    u8g2.print(tripText);}

    // Popisek km/h, jen když nečteme RPM
    //_______________________________________
    if (testRpm == 0)
    { u8g2.setCursor(98, 36);
      u8g2.print(F("km/h"));
    }

    // Při pomalé jízdě: popisek rpm a ODO km
    //_______________________________________
    if (testRychlost <= 19)
    { if (testRpm != 0)
      { u8g2.setCursor(103, 41);
        u8g2.print(F("rpm"));
      }
      if (odoMetry >= 900) // pokud už jsme nějaké zaznamenali
      { u8g2.setCursor(0, 64);
        u8g2.print(odoMetry / 1000);}
    }
    }
  }while (u8g2.nextPage());
}
