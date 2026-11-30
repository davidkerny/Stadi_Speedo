#include <Arduino.h>
#include <Wire.h>  // upravena s timeoutem
//  je potreba mit zapnuty #define WIRE_TIMEOUT
//  v C:\Users\**\AppData\Local\Arduino15\packages\MiniCore\hardware\avr\3.1.3\libraries\Wire\src\Wire_timeout.h
#include "U8g2lib.h"
#include <EEPROM.h>
#include <avr/wdt.h>
#include <avr/interrupt.h>
#include "stadionlogo.h"

// ============================================================

const char FW_VERZE[] = "AnaloGauge X27 V2.3";

//  Speedo furt čte kolo na D2. = KM/H
//  Tacho funkce se nepoužívá, ale lze v budoucnu zapnout
//
//  RYCHLOST se ukazuje analogově přes krokový motorek
//  X27 168. Od nějaké rychlosti pouze digitálně na displej.
//
//  V2.3: Ručička se krokuje z Timer1 přerušení (nezávisle na loop() a
//  displeji / I2C) a cíl se vyhlazuje dolní propustí -> plynulý pohyb.
//  Po resetu (i watchdogem) ručička zůstane kde je a čeká na první pulz.
//
//  Malý OLED (128x32) ukazuje km/h, ODO (v EEPROM), MAX SPEED a TRIP (v RAM).
//
//  Ochrana proti rušení, falešným pulzům, zamrznutí procesoru, rozbití I2C komunikace, 
//  Ochrana EEPROM proti korupci, obnovení dat z RAM po resetu
//  Po restartu za jízdy se displej kreslí hned, ručka se kalibruje jen když KALIBRACE_PO_RESETU.
//  DEBUG_MODE: čítače I2C / resetů / EEPROM-napětí + Vcc přímo na displeji.
// ============================================================

// 1)  NASTAVENÍ
// 1B) NASTAVENÍ X27 168 - RUČIČKA SPEEDA
// 2)  STAV PROGRAMU
// 3)  MĚŘENÍ NAPÁJENÍ (Vcc)
// 4)  EEPROM - ukládání ODO
// 5)  PŘERUŠENÍ - SPEEDO
// 6)  PŘERUŠENÍ - TACHO
// 7)  FILTR SPEEDA
// 8)  FILTR TACHA
// 8B) X27 168 - RUČIČKA SPEEDA (Timer1 ISR + plynulý cíl)
// 9A) HEARTBEAT LED (diagnostika, D13)
// 9B) ÚVODNÍ LOGO
// 9C) I2C FIX / BUS CLEAR (HAJZLZVON)
// 10) HLAVNÍ SMYČKA - SETUP
// 11) ZPRACOVÁNÍ SPEEDA
// 12) ZPRACOVÁNÍ TACHA
// 13) KONTROLA ZASTAVENÍ SPEEDA
// 14) KONTROLA ZASTAVENÍ TACHA
// 15) LOOP
// 16) DISPLEJ

// ============================================================
// 1) NASTAVENÍ
// ============================================================

// --- TESTOVACÍ NÁSOBIČ (běžný provoz = 1) ---
#define TEST_MULTIPLIER 1

// --- TEST STUPNICE: zobrazit pevnou hodnotu pro test ---
//#define TEST_RUCICKA_KMH 60

// --- DEBUG: zobrazit čítače závad a Vcc ---
#define DEBUG_MODE


// --- BUDÍK: VYBER TYP STUPNICE ---
#define STADION_BUDIK
//#define FICHTL_BUDIK

// Obvod kola v metrech. = vzdálenost per pulz
//const float OBVOD_KOLA_M = 1.74;  //16" kolo, guma terénní 16x2.75 FICHTL / SIMSON
const float OBVOD_KOLA_M = 1.86;    //19" kolo, guma 19x2.25 STADION


// --- SPEEDO snímač kola (INT0) ---
const byte SENSOR_PIN = 2;

// --- SPEEDO tuning ---
const unsigned long MIN_MEZERA_PULZU_US = 45000UL; // do 120 km/h. Rychlejší pulz ignorujem.
const float MAX_ROZUMNA_RYCHLOST_KMH = 120.0;
const float MAX_SKOK_KMH = 120.0;
const float MAX_ROZDIL_SOUSEDNICH_PULZU_KMH = 8.0;
const unsigned long CAS_DO_ZASTAVENI_MS = 2000UL;
const float KALMAN_Q = 0.5;
const float KALMAN_R = 8.0;


// --- TACHO funkce Zapnout / Vypnout ---
//#define TACHO

// --- TACHO snímač motor rpm (INT1) ---
const byte TACHO_PIN = 3;

// --- TACHO tuning ---
const unsigned long MIN_MEZERA_TACHO_US = 1333UL;
const float PULZY_NA_OTACKU = 3.0;  // Tacho pulzy per otáčka DUCATI ENERGIA
const float MAX_ROZUMNE_RPM = 15000.0;
const float MIN_ROZUMNE_RPM = 500.0;
const float MAX_SKOK_RPM = 5000.0;
const float MAX_ROZDIL_SOUSEDNICH_PULZU_RPM = 1500.0;
const unsigned long CAS_DO_ZASTAVENI_TACHO_MS = 200UL; // Když 200 ms nic nepřijde, motor chcípl.
const float TACHO_KALMAN_Q = 2.0; // Vyšší Q = rychlejší reakce na vrknutí plynem.
const float TACHO_KALMAN_R = 8.0;


// --- Welcome logo ---
const unsigned long LOGO_DOBA_ZOBRAZENI_MS = 2000UL;
const byte LOGO_POCET_BLIKNUTI = 8;

// --- EEPROM / ODO ---
const int ODO_ADR_START = 0;
const int ODO_ADR_KONEC = 252;
const unsigned long KROK_ULOZENI_M = 100UL;
const unsigned long ODO_FYZICKY_STROP_M = 100000000UL;
const unsigned long ODO_MAX_SKOK_MEZI_BUNKAMI_M = 1000000UL;
#define KONTROLA_NAPETI_ZAPNUTA 1
const long MIN_VCC_PRO_ZAPIS_MV = 3400L;

// --- DISPLEJ ---
U8G2_SSD1306_128X32_UNIVISION_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE); // OLED Init: Placatej zmrd 0.91"
const unsigned long DISPLEJ_INTERVAL_MS = 100;
const unsigned long I2C_TIMEOUT_US = 10000UL;  // max čekání na jednu I2C operaci (10 ms)
const unsigned long I2C_RYCHLOST_HZ = 100000UL; // 100kHz, pripadne zrychlit 

// ============================================================
// 1B) NASTAVENÍ X27 168 - RUČIČKA SPEEDA
// ============================================================

const byte X27_A = A0;
const byte X27_B = 4;
const byte X27_C = A1;
const byte X27_D = 5;

// Kolik kroků odpovídá CELÉMU rozsahu krokouše (0 až max)
const int X27_KROKU_CELKEM = 159*4;    // *4 bo jeden krok je sekvence 4 kliků

#if defined(STADION_BUDIK)             // STADION
  const float X27_MIN_KMH = 4.0;       //   km/h, kdy ručička opustí doraz
  const float X27_MAX_KMH = 83.0;      //   Konec rozsahu ručičky
  const float LIMIT_STUPNICE = 60.0;   //   MAX rozsah stupnice Stadion
  const uint16_t PRAH_RYCHLOSTI = 30;  //   Od kolika zobrazujem na displeji velké km/h
  
#elif defined(FICHTL_BUDIK)            // FICHTL
  const float X27_MIN_KMH = 4.0;       //   km/h, kdy ručička opustí doraz
  const float X27_MAX_KMH = 103.0;     //   Konec rozsahu ručičky
  const float LIMIT_STUPNICE = 75.0;   //   MAX rozsah stupnice Fichtl 80
  const uint16_t PRAH_RYCHLOSTI = 30;  //   Od kolika zobrazujem na displeji velké km/h
#else
  #error "Vyber budík: odkomentuj STADION_BUDIK nebo FICHTL_BUDIK"
#endif

// Minimální doba mezi kroky aka rychlost pohybu (perioda Timer1 ISR)
const unsigned long X27_MIN_KROK_US = 2000UL;
const unsigned long X27_HOMING_KROK_US = 1500UL;  // puvodne 1300. Pomalejsi kvuli line rucicce s feritama

const bool X27_OBRACENY_SMER = 1;

const bool KALIBRACE_PO_RESETU = false; // Kalibrovat ručičku jen po zapnutí nebo i po resetu za jízdy?

// --- Plynulost ručičky ---
const unsigned long X27_CIL_PERIODA_MS = 10;       // jak často se přepočítá cíl ručičky
const float X27_VYHLAZENI = 0.10;                  // 0.05 = líná/měkká, 0.20 = svižná (setrvačnost ~100 ms při 0.10)
const unsigned long X27_DRZET_PO_RESETU_MS = 3000UL; // po resetu za jízdy ručka stojí a čeká na první pulz

// ============================================================
// 2) STAV PROGRAMU
// ============================================================

// -- Ujetá vzdálenost --
unsigned long odoMetry = 0;

// TRIP a TOPSPEED + magic number leží v .noinit -> startup kód je při resetu
// nenuluje. Při studeném startu v nich je náhodný obsah.
unsigned long tripMetry __attribute__((section(".noinit")));
unsigned long tripMagic __attribute__((section(".noinit")));
unsigned int topRychlostKmh __attribute__((section(".noinit")));

// -- Aktuální rychlost --
unsigned int zobrazenaRychlostKmh = 0;

// -- Aktuální otáčky (počítá se dál na pozadí, i když se teď
//    nikde nezobrazuje - připraveno pro budoucí druhou ručičku) --
unsigned int zobrazeneRpm = 0;

// -- Kalman speedo --
float kalman_x = 0;
float kalman_p = 1;

// -- Pomoc speeda s rušením --
float posledniSurovaRychlostKmh = 0.0;
bool mamePredchoziPulz = false;
bool jsmeVPohybu = false;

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
long posledniZmereneVccMv = 0; // v mV, např. 4200 = 4.2V, 0 = ještě se neměřilo
bool nizkeNapeti = false;      // hnědý poplach: zápis ODO odmítnut kvůli nízkému Vcc (tečka na displeji)

// -- Časování displeje --
unsigned long displejNaposledyCas = 0;

// -- Sdílené se speedo ISR --
volatile unsigned long speedoIsrCasPoslednihoPulzuUs = 0;
volatile unsigned long speedoIsrDelkaPoslednihoIntervaluUs = 0;
volatile bool speedoIsrMameNovyPulz = false;

// -- Sdílené s tacho ISR --
volatile unsigned long tachoIsrCasPoslednihoPulzuUs = 0;
volatile unsigned long tachoIsrDelkaPoslednihoIntervaluUs = 0;
volatile bool tachoIsrMameNovyPulz = false;

// -- X27 ručička speeda (sdílené s Timer1 ISR -> volatile) --
volatile long x27AktualniKrok __attribute__((section(".noinit")));  // kde ručička skutečně je (v krocích od nuly); přežije reset, ať víme, kde ručka vězí
volatile long x27CilovyKrok = 0;     // kam se má dojet

// -- Plynulý cíl ručičky (dolní propust) --
float rucickaPlynule = 0.0;               // aktuální vyhlazená hodnota km/h
bool rucickaDrzetPoResetu = false;        // po resetu za jízdy: držet ručku na místě
unsigned long rucickaDrzetOdMs = 0;

// -- Heartbeat LED (diagnostika, D13) --
volatile uint8_t heartbeatPocitadloPreruseni = 0;

// -- DEBUG MODE: počítadla přežívají reset (.noinit) --
#ifdef DEBUG_MODE
unsigned long i2cTimeoutPocet __attribute__((section(".noinit")));    // I2C timeouty zotavené bez resetu
unsigned int resetPocet __attribute__((section(".noinit")));          // resety za provozu (RAM přežila)
unsigned long eepromNapetiPocet __attribute__((section(".noinit")));  // pokusy o zápis ODO odmítnuté kvůli nízkému Vcc
#endif

// Dopředné deklarace (funkce jsou definované níž)
void vykresliDashboard();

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
// 4) EEPROM - ukládání ODO
// ============================================================

void nactiOdoZEEPROM()
{ unsigned long nejvyssiPlatnaHodnota = 0;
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
    {nejvyssiPlatnaHodnota = hodnota;
      adresaSNejvyssiHodnotou = adr;}}

  odoMetry = nejvyssiPlatnaHodnota;
  odoAdresaAktualni = adresaSNejvyssiHodnotou;}

bool ulozOdoDoEEPROM(unsigned long hodnotaMetru)
{
#if KONTROLA_NAPETI_ZAPNUTA
  posledniZmereneVccMv = nactiNapetiVcc();   // změřit jednou, uložit, použít i na displeji
  if (posledniZmereneVccMv < MIN_VCC_PRO_ZAPIS_MV)
  { nizkeNapeti = true;                      // hnědý poplach -> tečka na displeji
#ifdef DEBUG_MODE
    eepromNapetiPocet++;                     // zápis odmítnut kvůli napětí
#endif
    return false; }
#endif
  odoAdresaAktualni += 4;
  if (odoAdresaAktualni > ODO_ADR_KONEC)
  {odoAdresaAktualni = ODO_ADR_START;}
  EEPROM.put(odoAdresaAktualni, hodnotaMetru);
  return true;}

  // --- TRIP a MAX RPM přežívajou reset (detekce sraček v RAM) ---
const unsigned long TRIP_MAGIC = 0xA5C3F00DUL;  // platná RAM = pokračuj, jinak nuluj


// ============================================================
// 5) PŘERUŠENÍ - SPEEDO
// ============================================================

void snimacSpeedoPreruseni()
{ unsigned long ted = micros();
  if (speedoIsrCasPoslednihoPulzuUs == 0)
  {    speedoIsrCasPoslednihoPulzuUs = ted;
    return; }
  unsigned long interval = ted - speedoIsrCasPoslednihoPulzuUs;
  // Kratší pulzy zahazujem rovnou v ISR jako rušení.
  if (interval < MIN_MEZERA_PULZU_US)
  { return;}
  speedoIsrDelkaPoslednihoIntervaluUs = interval;
  speedoIsrCasPoslednihoPulzuUs = ted;
  speedoIsrMameNovyPulz = true;
}

// ============================================================
// 6) PŘERUŠENÍ - TACHO
// ============================================================

void snimacTachoPreruseni()
{unsigned long ted = micros();
if (tachoIsrCasPoslednihoPulzuUs == 0)
  { tachoIsrCasPoslednihoPulzuUs = ted; return;}
  unsigned long interval = ted - tachoIsrCasPoslednihoPulzuUs;
  // Bordel od zapalování - pokud je pulz moc brzo, ignorujem ho.
  if (interval < MIN_MEZERA_TACHO_US)
  {return;}
  tachoIsrDelkaPoslednihoIntervaluUs = interval;
  tachoIsrCasPoslednihoPulzuUs = ted;
  tachoIsrMameNovyPulz = true;
}

// ============================================================
// 7) FILTR SPEEDA
// ============================================================

float vyhladRychlost(float noveMereniKmh)
{kalman_p = kalman_p + KALMAN_Q;
  float zisk = kalman_p / (kalman_p + KALMAN_R);
  kalman_x = kalman_x + zisk * (noveMereniKmh - kalman_x);
  kalman_p = (1.0 - zisk) * kalman_p;
  return kalman_x;}

bool jePulzSpeedaDuveryhodny(float surovaRychlostKmh)
{bool vysledek = true;
 if (surovaRychlostKmh > MAX_ROZUMNA_RYCHLOST_KMH)
  {vysledek = false;}

  if (vysledek && jsmeVPohybu)
  {float rozdilOdVyhlazene = fabs(surovaRychlostKmh - kalman_x);

    if (rozdilOdVyhlazene > MAX_SKOK_KMH)
    { bool souhlasiSPredchozim =
        mamePredchoziPulz &&
        fabs(surovaRychlostKmh - posledniSurovaRychlostKmh)
          < MAX_ROZDIL_SOUSEDNICH_PULZU_KMH;

      if (souhlasiSPredchozim)
      { // Dva pulzy za sebou si sedí -> reálné zrychlení. 
        // NEBO rychlá resynchronizace po resetu za jízdy
        kalman_x = surovaRychlostKmh;
        kalman_p = 1.0;
      }
      else{vysledek = false;}
    }
  }

  return vysledek;
}

// ============================================================
// 8) FILTR TACHA
// ============================================================

float vyhladRpm(float noveMereniRpm)
{ tachoKalman_p = tachoKalman_p + TACHO_KALMAN_Q;
  float zisk =
    tachoKalman_p / (tachoKalman_p + TACHO_KALMAN_R);
  tachoKalman_x =
    tachoKalman_x +
    zisk * (noveMereniRpm - tachoKalman_x);
  tachoKalman_p =
    (1.0 - zisk) * tachoKalman_p;
  return tachoKalman_x;}

bool jePulzTachaDuveryhodny(float suroveRpm)
{if (suroveRpm > MAX_ROZUMNE_RPM ||
      suroveRpm < MIN_ROZUMNE_RPM)
  {return false;}

  if (motorBezi)
  { float rozdil = fabs(suroveRpm - tachoKalman_x);

    if (rozdil > MAX_SKOK_RPM)
    { bool souhlasiSPredchozim =
        tachoMamePredchoziPulz &&
        fabs(suroveRpm - posledniSuroveRpm)
          < MAX_ROZDIL_SOUSEDNICH_PULZU_RPM;

      if (souhlasiSPredchozim)
      {// Dva pulzy po sobě sedí -> motor fakt změnil otáčky.
        tachoKalman_x = suroveRpm;
        tachoKalman_p = 1.0;}
      else
      {return false;}
    }
  }

  return true;
}

// ============================================================
// 8B) X27 168 - RUČIČKA SPEEDA (Timer1 ISR + plynulý cíl)
// ============================================================

// Postupným průchodem stavy 0->1->2->3 se motorek
// otáčí jedním směrem, opačným průchodem druhým směrem.
const uint8_t X27_SEKVENCE[4][4] = {
  { 1, 0, 0, 0 },
  { 0, 1, 0, 0 },
  { 0, 0, 1, 0 },
  { 0, 0, 0, 1 },
};

// Pošle na cívky napětí odpovídající danému kroku. "krok" může
// být jakékoliv celé číslo (i záporné) - bitová maska &3 dá vždy
// platný index do tabulky (a je rychlá, hodí se do ISR).
void provedKrokX27(long krok)
{
  int stav = (int)(krok & 3);

  if (X27_OBRACENY_SMER)
  {
    stav = 3 - stav;
  }

  digitalWrite(X27_A, X27_SEKVENCE[stav][0]);
  digitalWrite(X27_B, X27_SEKVENCE[stav][1]);
  digitalWrite(X27_C, X27_SEKVENCE[stav][2]);
  digitalWrite(X27_D, X27_SEKVENCE[stav][3]);
}

// Homing ručičky: zajede plný rozsah a zpátky na nulu.
// POZOR: musí běžet PŘED spuštěním Timer1 (blokující, ISR do něj nesmí zasahovat).
void HomingRucicky()
{

  // Dojet na plný rozsah.
  for (long i = 0; i < X27_KROKU_CELKEM; i++)
  {
    wdt_reset();
    x27AktualniKrok++;
    provedKrokX27(x27AktualniKrok);
    delayMicroseconds(X27_HOMING_KROK_US);
  }

  //chvíli počkáme, ať to neni tak uspěchaný
  delay(100);

  // A zpátky na nulu.
  for (long i = 0; i < X27_KROKU_CELKEM; i++)
  {
    wdt_reset();
    x27AktualniKrok--;
    provedKrokX27(x27AktualniKrok);
    delayMicroseconds(X27_HOMING_KROK_US);
  }

  x27CilovyKrok = 0;  // ať se ISR nesnaží znovu nikam jet
}

// Převod km/h -> cílový krok (stejné jako dřív, jen vrací hodnotu).
long kmhNaKrok(float hodnotaKmh)
{
  if (hodnotaKmh < 0) hodnotaKmh = 0;
  if (hodnotaKmh > LIMIT_STUPNICE) hodnotaKmh = LIMIT_STUPNICE;  // konec stupnice na ciferníku
  if (hodnotaKmh > X27_MAX_KMH) hodnotaKmh = X27_MAX_KMH;

  // Pod minimem = ručička na dorazu
  if (hodnotaKmh <= X27_MIN_KMH) return 0;

  float podil =
    (hodnotaKmh - X27_MIN_KMH) / (X27_MAX_KMH - X27_MIN_KMH);

  return (long)(podil * X27_KROKU_CELKEM + 0.5);
}

// Opačný převod: krok -> km/h (pro navázání po resetu).
float krokNaKmh(long krok)
{
  if (krok <= 0) return 0.0;
  return X27_MIN_KMH +
    ((float)krok / X27_KROKU_CELKEM) * (X27_MAX_KMH - X27_MIN_KMH);
}

// Veřejné API - zavolej kdykoliv s požadovanou rychlostí,
// ručička se k ní sama a plynule dopočítá v Timer1 ISR.
// Zápis cíle je atomický (ISR čte x27CilovyKrok).
void nastavRucickuKmH(float hodnotaKmh)
{
  long novyCil = kmhNaKrok(hodnotaKmh);

  uint8_t sreg = SREG;
  cli();
  x27CilovyKrok = novyCil;
  SREG = sreg;
}

// Timer1: CTC, prescaler 8, přerušení každých X27_MIN_KROK_US.
// Běží nezávisle na loop(), displeji a I2C (i když I2C visí v timeoutu).
void nastavX27Timer()
{
  uint8_t sreg = SREG;
  cli();
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11);                                  // CTC, /8
  OCR1A  = (uint16_t)(((F_CPU / 8UL) / 1000000UL) * X27_MIN_KROK_US - 1); // 3999 = 2 ms při 16 MHz
  TCNT1  = 0;
  TIFR1  = (1 << OCF1A);                                                // smazat případný starý flag
  TIMSK1 = (1 << OCIE1A);
  SREG = sreg;
}

// Jeden krok motorku za tik. Žádné blokování, žádná matika navíc.
ISR(TIMER1_COMPA_vect)
{
  long a = x27AktualniKrok;
  long c = x27CilovyKrok;
  if (a == c) return;
  if (a < c) a++; else a--;
  x27AktualniKrok = a;
  provedKrokX27(a);
}

// Volej z loop() při každém průchodu. Každých X27_CIL_PERIODA_MS posune
// vyhlazený cíl ručičky o kousek k reálné (necelé) rychlosti -> analogový pohyb.
void aktualizujCilRucicky()
{
  static unsigned long posledni = 0;
  unsigned long ted = millis();
  if (ted - posledni < X27_CIL_PERIODA_MS) return;
  posledni = ted;

  // Po resetu za jízdy ručička stojí tam, kde byla, a čeká na první pulz.
  // Když žádný nepřijde (stojíme), po čase se uvolní a sjede na nulu.
  if (rucickaDrzetPoResetu)
  {
    if (jsmeVPohybu || (ted - rucickaDrzetOdMs >= X27_DRZET_PO_RESETU_MS))
    { rucickaDrzetPoResetu = false; }
    else
    { return; }
  }

  float cil = jsmeVPohybu ? kalman_x : 0.0;   // float, ne zaokrouhlené km/h
  cil *= TEST_MULTIPLIER;
#ifdef TEST_RUCICKA_KMH
  cil = TEST_RUCICKA_KMH;
#endif

  float rozdil = cil - rucickaPlynule;
  if (fabs(rozdil) < 0.05) { rucickaPlynule = cil; }
  else { rucickaPlynule += rozdil * X27_VYHLAZENI; }

  nastavRucickuKmH(rucickaPlynule);
}

// ============================================================
// 9A) HEARTBEAT LED (diagnostika, D13)
// ============================================================

// Timer2 v CTC módu, prescaler 1024 -> jeden "tik" cca 16 ms.
// V ISR čekáme 16 tiků (~256 ms), než LED přepneme - vznikne
// viditelné, pomalé blikání (~2 Hz). Běží nezávisle na loop().
//
// Nekoliduje s X27 ani se speedo/tacho piny (D13 je jinak
// volný) a nekoliduje ani s Timerem0 (millis/delay), Timerem1
// (krokování ručičky) ani s hardwarovým I2C.

void nastavHeartbeatTimer()
{
  pinMode(13, OUTPUT);

  TCCR2A = (1 << WGM21);                              // CTC mód
  TCCR2B = (1 << CS22) | (1 << CS21) | (1 << CS20);   // prescaler 1024
  OCR2A = 249;                                         // perioda ~16 ms
  TIMSK2 = (1 << OCIE2A);                              // povolit přerušení
}

ISR(TIMER2_COMPA_vect)
{
  heartbeatPocitadloPreruseni++;

  if (heartbeatPocitadloPreruseni >= 16)   // ~16 x 16 ms ≈ 256 ms
  {
    heartbeatPocitadloPreruseni = 0;
    digitalWrite(13, !digitalRead(13));
  }
}

// ============================================================
// 9B) ÚVODNÍ LOGO
// ============================================================

void zobrazUvodniLogo()
{
  pinMode(LED_BUILTIN, OUTPUT);

  // Displej je teď jen 32 px vysoký - logo (16 px) dáme nahoru,
  // verzi firmwaru na spodní řádek.
  int x = (128 - STADION_WIDTH) / 2 -4;  //posunuty o -4px, aby to vycházelo do výřezu
  int y = 0;

  u8g2.clearBuffer();
  u8g2.drawXBMP(x, y, STADION_WIDTH, STADION_HEIGHT, logo_stadion);

  u8g2.setFont(u8g2_font_5x7_tr);
  u8g2.setCursor(15, 28);
  u8g2.print(FW_VERZE);
#ifdef DEBUG_MODE
  u8g2.print(F(" D"));   // debug build
#endif

  u8g2.sendBuffer();

  pinMode(13, OUTPUT);

  const unsigned long krokMs =
    LOGO_DOBA_ZOBRAZENI_MS / (LOGO_POCET_BLIKNUTI * 2);

  for (byte i = 0; i < LOGO_POCET_BLIKNUTI; i++)
  {
    wdt_reset();
    digitalWrite(13, HIGH);
    delay(krokMs);
    digitalWrite(13, LOW);
    delay(krokMs);
  }
}

// ============================================================
// 9C) I2C FIX / BUS CLEAR (HAJZLZVON)
// ============================================================

// Pokud displej drží SDA dole (zaseklý uprostřed bajtu), vyklepe se
// ručně 9 hodinovými pulzy a STOP podmínkou. Funguje jen když TWI
// hardware nedrží piny (před Wire.begin() nebo po Wire.end()).
void i2cBusClearPokudJeZaseknuto()
{
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
  delayMicroseconds(10);

  bool byloZaseknute = (digitalRead(SDA) == LOW);
  if (byloZaseknute) {
    // 9 hodinových pulzů
    for (int i = 0; i < 9; i++) {
      if (digitalRead(SDA) == HIGH) break; // Displej už pustil SDA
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

  // Návrat do běžného I2C režimu
  pinMode(SDA, INPUT_PULLUP);
  pinMode(SCL, INPUT_PULLUP);
}

// Start I2C od nuly: uvolnit piny, vyklepat sběrnici, nahodit Wire s timeoutem a displej.
// Volá se při startu i po timeoutu za běhu.
// Ručička se přitom dál hýbe (Timer1 ISR), I2C ji nijak neblokuje.
void i2cStart()
{
  Wire.end();                                  // bez tohohle bit-bang na pinech nic nehne
  i2cBusClearPokudJeZaseknuto();
  Wire.setWireTimeout(I2C_TIMEOUT_US, true);   // při timeoutu resetni TWI hardware
  u8g2.setBusClock(I2C_RYCHLOST_HZ);           // rychlejší sběrnice = kratší překreslení
  u8g2.begin();                                // Wire.begin() + init displeje
  Wire.clearWireTimeoutFlag();                 // begin() na mrtvém displeji mohl nastavit flag
}

// Překreslí displej a když při tom vypršel I2C timeout, obnoví sběrnici i displej.
void vykresliDashboardBezpecne()
{
  vykresliDashboard();

  if (Wire.getWireTimeoutFlag())
  {
#ifdef DEBUG_MODE
    i2cTimeoutPocet++;
#endif
    i2cStart();
  }
}

// ============================================================
// 10) HLAVNÍ SMYČKA - SETUP
// ============================================================

void setup()
{
  // Po resetu watchdogem by mohl zůstat běžet s krátkým limitem.
  MCUSR = 0;

  // Některé bootloadery nechávaj watchdog po resetu běžet.
  wdt_disable();

  // Benevolentní watchdog už od úplného začátku setup() -
  // 8 s je hardwarový strop AVR 
  wdt_enable(WDTO_8S);

  // X27 - všechny 4 piny jako výstup. A0/A1 fungujou jako
  // normální GPIO přesně stejně jako D4/D5 - nic zvláštního
  // se s nima dělat nemusí. (Hned na začátku, ať je ručka držená co nejdřív.)
  pinMode(X27_A, OUTPUT);
  pinMode(X27_B, OUTPUT);
  pinMode(X27_C, OUTPUT);
  pinMode(X27_D, OUTPUT);

  // Magic number nesedí = studený start (v RAM je bordel).
  // Sedí = reset za jízdy, TRIP a TOP zůstávají.
  bool studenyStart = (tripMagic != TRIP_MAGIC);

  // Poloha ručky: přežila reset a dává smysl?
  bool poziceOk = (!studenyStart &&
                   x27AktualniKrok >= 0 && x27AktualniKrok <= X27_KROKU_CELKEM);

  // Při resetu za jízdy hned pustit proud do cívek, ať ručku drží (než naběhne I2C a zbytek).
  if (poziceOk) { provedKrokX27(x27AktualniKrok); }

  // I2C: bus clear + Wire s timeoutem + displej (viz sekce 9C)
  i2cStart();

  // Speedo: D2 / INT0.
  pinMode(SENSOR_PIN, INPUT_PULLUP);

  // Tacho: D3 / INT1.
  pinMode(TACHO_PIN, INPUT_PULLUP);

  if (studenyStart)
  { tripMetry = 0;
    topRychlostKmh = 0;
    tripMagic = TRIP_MAGIC;
    
  zobrazUvodniLogo();     // logo jen při studeném startu
  }

  // DEBUG MODE: počítadla jsou v .noinit -> po studeném startu vynulovat,
  // jinak (RAM přežila) byl tohle reset za provozu.
#ifdef DEBUG_MODE
  if (studenyStart)
  { resetPocet = 0;
    i2cTimeoutPocet = 0;
    eepromNapetiPocet = 0; }
  else
  { resetPocet++; }
#endif

  nastavHeartbeatTimer();

 
  nactiOdoZEEPROM();  // ODO načíst DŘÍV než kalibrace ručky, ať je co kreslit.
  odoNaposledyUlozeno = odoMetry;

  // Restart za jízdy (RAM přežila): hned vykreslit displej
  if (!studenyStart)
  { vykresliDashboardBezpecne(); }

  // Kalibrace ručky: studený start vždycky, po resetu vypnutelné
  if (studenyStart || KALIBRACE_PO_RESETU || !poziceOk)
  { x27AktualniKrok = 0;
    HomingRucicky();                    // blokující, Timer1 ještě neběží
    rucickaPlynule = 0.0;
    rucickaDrzetPoResetu = false; }
  else
  { // Reset za jízdy: ručka zůstává kde je. Cíl = aktuální poloha, jinak by ISR
    // ručku stáhla na nulu (x27CilovyKrok je po resetu 0).
    provedKrokX27(x27AktualniKrok);
    x27CilovyKrok = x27AktualniKrok;
    rucickaPlynule = krokNaKmh(x27AktualniKrok);  // dolní propust naváže odtud, žádný skok
    rucickaDrzetPoResetu = true;                  // čekat na první pulz kola
    rucickaDrzetOdMs = millis(); }

  // Teprve TEĎ (poloha i cíl jsou konzistentní) pustit krokování ručky.
  nastavX27Timer();

  // Přerušení pro kolo.
  attachInterrupt(
    digitalPinToInterrupt(SENSOR_PIN),
    snimacSpeedoPreruseni,
    FALLING
  );

#ifdef TACHO
  // Přerušení pro otáčky motoru.
  attachInterrupt(
    digitalPinToInterrupt(TACHO_PIN),
    snimacTachoPreruseni,
    FALLING
  );
#endif

  vykresliDashboardBezpecne();

  // Přezbrojení na přísný 2s watchdog PRO BĚŽNÝ PROVOZ
  wdt_enable(WDTO_2S);
}

// ============================================================
// 11) ZPRACOVÁNÍ SPEEDA
// ============================================================

void zpracujNovySpeedoPulzPokudExistuje()
{
  if (!speedoIsrMameNovyPulz)
  {
    return;
  }

  unsigned long intervalUs;

  noInterrupts();
  intervalUs = speedoIsrDelkaPoslednihoIntervaluUs;
  speedoIsrMameNovyPulz = false;
  interrupts();

  const float MS_PER_HODINU = 3600000.0;

  float surovaRychlostKmh =
    (OBVOD_KOLA_M * MS_PER_HODINU) / intervalUs;

  bool duveryhodny = jePulzSpeedaDuveryhodny(surovaRychlostKmh);

  // Bez ohledu na výsledek si VŽDYCKY zapamatujeme surovou
  // hodnotu... i zamítnutý pulz je platný referenční bod
  // pro porovnání s tím příštím. Bez tohohle by jediné zamítnutí
  // při prudkém zrychlení nebo při resetu za jízdy mohlo přetrhnout řetězec
  // a ukazovalo by to furt stejnou rychlost až do zastavení.
  posledniSurovaRychlostKmh = surovaRychlostKmh;
  mamePredchoziPulz = true;

  if (!duveryhodny)
  { return;}

    // První pulz po stání/resetu: filtr rovnou na změřenou hodnotu (žádný rozběh od nuly).
  if (!jsmeVPohybu)
  { kalman_x = surovaRychlostKmh;
    kalman_p = 1.0; }

  jsmeVPohybu = true;

  float vyhlazenaKmh = vyhladRychlost(surovaRychlostKmh);
  zobrazenaRychlostKmh =
    (unsigned int)(vyhlazenaKmh + 0.5);

   //TOP SPEED
  if (zobrazenaRychlostKmh > topRychlostKmh)
  { topRychlostKmh = zobrazenaRychlostKmh;}

  // Akumulace zlomkových metrů.
  static float zbytekMetruAkumulator = 0.0;

  zbytekMetruAkumulator += OBVOD_KOLA_M;

  if (zbytekMetruAkumulator >= 1.0)
  {    unsigned long celeMetry =
      (unsigned long)zbytekMetruAkumulator;

    odoMetry += celeMetry;
    tripMetry += celeMetry;

    zbytekMetruAkumulator -= celeMetry;}

  // EEPROM zápis po 100 m.
  if (odoMetry - odoNaposledyUlozeno >= KROK_ULOZENI_M)
  {  if (ulozOdoDoEEPROM(odoMetry))
    {   odoNaposledyUlozeno = odoMetry; } }
}

// ============================================================
// 12) ZPRACOVÁNÍ TACHA
// ============================================================

void zpracujNovyTachoPulzPokudExistuje()
{  if (!tachoIsrMameNovyPulz)
  {   return;  }
  unsigned long intervalUs;
  noInterrupts();
  intervalUs = tachoIsrDelkaPoslednihoIntervaluUs;
  tachoIsrMameNovyPulz = false;
  interrupts();

  // 1 pulz = 1 otáčka / PULZY_NA_OTACKU.
  // 60 000 000 us za minutu / perioda / pulzy_na_otacku = RPM.
  float suroveRpm =
    (60000000.0 / intervalUs) / PULZY_NA_OTACKU;

  if (!jePulzTachaDuveryhodny(suroveRpm))
  {    tachoMamePredchoziPulz = false;
    return; }

  tachoMamePredchoziPulz = true;
  posledniSuroveRpm = suroveRpm;
  motorBezi = true;

  float vyhlazeneRpm = vyhladRpm(suroveRpm);

  zobrazeneRpm =
    (unsigned int)(vyhlazeneRpm + 0.5);}

// ============================================================
// 13) KONTROLA ZASTAVENÍ SPEEDA
// ============================================================

void zkontrolujJestliStojimeSpeedo()
{ unsigned long casPoslednihoPulzu;
  noInterrupts();
  casPoslednihoPulzu = speedoIsrCasPoslednihoPulzuUs;
  interrupts();
  bool jsmeUzNekdyJeli =
    (casPoslednihoPulzu != 0);
  unsigned long dobaBezPulzuUs =
    micros() - casPoslednihoPulzu;
  if (jsmeUzNekdyJeli &&
      dobaBezPulzuUs > CAS_DO_ZASTAVENI_MS * 1000UL)
  { kalman_x = 0;
    kalman_p = 1;
    zobrazenaRychlostKmh = 0;
    mamePredchoziPulz = false;
    jsmeVPohybu = false;}
}

// ============================================================
// 14) KONTROLA ZASTAVENÍ TACHA
// ============================================================

void zkontrolujJestliStojimeTacho()
{ unsigned long casPoslednihoPulzu;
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
  { tachoKalman_x = 0;
    tachoKalman_p = 1;
    zobrazeneRpm = 0;
    tachoMamePredchoziPulz = false;
    motorBezi = false; }
}

// ============================================================
// 15) LOOP
// ============================================================

void loop()
{
  // Kost pro WatchDoga
  wdt_reset();

  zpracujNovySpeedoPulzPokudExistuje();
  zpracujNovyTachoPulzPokudExistuje();

  zkontrolujJestliStojimeSpeedo();
  zkontrolujJestliStojimeTacho();

  // Plynulý cíl ručičky (samotné krokování dělá Timer1 ISR,
  // takže ručka jede dál i když se zrovna kreslí displej nebo visí I2C).
  aktualizujCilRucicky();

  unsigned long ted = millis();
  if (ted - displejNaposledyCas >
      DISPLEJ_INTERVAL_MS)
  { vykresliDashboardBezpecne();
    displejNaposledyCas = ted; }
}

// ============================================================
// 16) DISPLEJ
// ============================================================

// Ikonka top speed 5x7: (šipka nahoru)
const uint8_t IKONA_TOP[] PROGMEM = {
0xff,0xe4,0xee,0xff,0xe4,0xe4,0xe4
};

void vykresliDashboard()
{
  // Aplikace TEST násobiče - škáluje OLED (ručička má vlastní cíl v aktualizujCilRucicky)
  unsigned int testRychlost = zobrazenaRychlostKmh * TEST_MULTIPLIER;
#ifdef TEST_RUCICKA_KMH
  testRychlost = TEST_RUCICKA_KMH;   // kalibrace stupnice: ručka i displej drží pevnou hodnotu
#endif

  u8g2.clearBuffer();
  //u8g2.setFont(u8g2_font_9x15B_tf);
  //u8g2.setFont(u8g2_font_10x20_tf);
  //u8g2.setFont(u8g2_font_VCR_OSD_tu);  //deprecated
  //u8g2.setFont(u8g2_font_logisoso16_tn); //hezke.  moc vysoke na origo fichtl face
  u8g2.setFont(u8g2_font_crox4h_tn);  //výška 21, álá helvetica (setcursor 0,14)

  
  // -- Řádek 1: ODO --
  if (testRychlost < PRAH_RYCHLOSTI){
  char radekOdo[16];  snprintf(radekOdo, sizeof(radekOdo), "%lu", odoMetry / 1000UL);
  u8g2.setCursor(0, 17);
  u8g2.print(radekOdo);}


  // -- TRIP (zarovnaný vpravo) --
  float tripKm = tripMetry / 1000.0;
  char cisloTripu[12];
  dtostrf(tripKm, 1, 1, cisloTripu);          // min. šířka 1 = žádné mezery na začátku
  int sirka = u8g2.getStrWidth(cisloTripu);   // šířka textu v pixelech
  u8g2.setCursor(u8g2.getDisplayWidth() - sirka, 17);
  u8g2.print(cisloTripu);


  // -- VELKA RYCHLOST nad xx km/h --
 u8g2.setFont(u8g2_font_logisoso32_tn);
  if (testRychlost >= PRAH_RYCHLOSTI){
 char radekRychlost[16];
  snprintf(radekRychlost, sizeof(radekRychlost), "%u", testRychlost);
  if (testRychlost > 99) {u8g2.setCursor(30, 32);}
    else {u8g2.setCursor(43, 32);}
  u8g2.print(radekRychlost);}

 u8g2.setFont(u8g2_font_6x10_tr);

   // -- VELKA RYCHLOST: maly popisek km/h --
  if (testRychlost != 0 && testRychlost >= PRAH_RYCHLOSTI){
  u8g2.setCursor(7, 18);
  u8g2.print("km/h");}



  // -- Řádek 2: Pomalá Rychlost + km/h --
  if (testRychlost != 0 && testRychlost < PRAH_RYCHLOSTI){
  char radekRychlost[16];
  snprintf(radekRychlost, sizeof(radekRychlost), "%u km/h", testRychlost);
  u8g2.setCursor(43, 32);
  u8g2.print(radekRychlost);}

  // -- Řádek 2: TOP speed --
    if (testRychlost == 0 && topRychlostKmh !=0){
    u8g2.drawXBMP(50, 25, 5, 7, IKONA_TOP);// (šipka nahoru; x,y,w,h)
    u8g2.setCursor(60,32);
    u8g2.print(topRychlostKmh * TEST_MULTIPLIER);}


  // -- Hnědý poplach: tečka v rohu po odmítnutém zápisu ODO (nízké Vcc) --
  if (nizkeNapeti)
  { u8g2.drawBox(0, 0, 1, 1); }


  // -- DEBUG: počítadla závad + Vcc (jen při pomalé jízdě, jinak by to kreslilo přes velké číslo) --
  #ifdef DEBUG_MODE
  if (testRychlost < PRAH_RYCHLOSTI &&
    (i2cTimeoutPocet > 0 || resetPocet > 0 || eepromNapetiPocet > 0))
  {
    u8g2.setFont(u8g2_font_5x7_tr);
    u8g2.setCursor(0, 24);
    u8g2.print(F("I2C")); u8g2.print(i2cTimeoutPocet);   // timeouty zotavené bez resetu
    u8g2.print(F(" R"));  u8g2.print(resetPocet);         // resety za provozu
    u8g2.print(F(" E"));  u8g2.print(eepromNapetiPocet);  // pokusy o zápis ODO odmítnuté kvůli Vcc
    if (posledniZmereneVccMv > 0)                         // Vcc z posledního pokusu o zápis
    { u8g2.print(F(" "));
      u8g2.print(posledniZmereneVccMv / 1000);
      u8g2.print(F("."));
      u8g2.print((posledniZmereneVccMv % 1000) / 100);
      u8g2.print(F("V")); }
  }
#endif


  u8g2.sendBuffer();
}
