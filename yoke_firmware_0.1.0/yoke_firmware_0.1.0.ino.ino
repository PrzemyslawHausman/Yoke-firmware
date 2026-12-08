/*
  =====================================================================
  WOLANT FFB - Arduino DUE - X-Plane 11 / X-Plane 12 (UDP)
  =====================================================================
  Dwa enkodery magnetyczne AS5600 (RobTillaart/AS5600) na multiplekserze
  I2C TCA9548A (RobTillaart/TCA9548, 0x70): kanal 0 = ROLL, kanal 1 = PITCH,
  czytane wylacznie przez klase ChannelEncoder (rollEncoder/pitchEncoder),
  ktora sama wybiera wlasciwy kanal przed kazdym odczytem. Shield Ethernet +
  karta micro SD (kalibracja w test.txt).

  Budowa pliku:
  - diagnostyka startowa (beep codes) + kontrola utraty magnesu w locie +
    programowy watchdog (TC2 + RSTC)
  - setup()
  - petla glowna / komunikacja z X-Plane (odczyt pozycji, sily FFB, sterowanie
    silnikami)
  - nieblokujaca kalibracja (automat stanow) + generyczna funkcja DREF
    (szkielet TRIM zakomentowany, do podpiecia w przyszlosci) + loop()
  =====================================================================
*/

#include <Ethernet.h>
#include <EthernetUdp.h>

#include <Wire.h>
#include <AS5600.h>
#include <TCA9548.h> //biblioteka RobTillaart/TCA9548 (v0.3.2)

#include <SPI.h>
#include <SD.h>
File myFile;

#ifdef ARDUINO_SAMD_VARIANT_COMPLIANCE
  #define SERIAL SerialUSB
  #define SYS_VOL   3.3
#else
  #define SERIAL Serial
  #define SYS_VOL   5
#endif

//==================== OBIEKTY CZUJNIKOW ====================
AS5600 ams56001; //ROLL - kanal 0 TCA9548
AS5600 ams56002; //PITCH - kanal 1 TCA9548
TCA9548 TCA(0x70);

//==================== KONFIGURACJA (stale) ====================
const uint8_t CH_ROLL  = 0;
const uint8_t CH_PITCH = 1;

//==================== ENKODER "KANALOWY" (automatyczny wybor kanalu) ====================
// Owija jeden AS5600 razem z numerem JEGO kanalu na multiplekserze TCA9548A.
// Kazda metoda ponizej SAMA, wewnatrz siebie, najpierw wybiera wlasciwy kanal,
// a dopiero potem odpytuje czujnik - dzieki temu reszta kodu w ogole nie musi
// juz pamietac o TCA.selectChannel() i strukturalnie nie da sie przypadkiem
// odczytac zlego czujnika (dokladnie ten blad, ktory wczesniej naprawialismy
// recznie w kilku miejscach automatu kalibracji). Caly plik powinien odtad
// czytac enkodery WYLACZNIE przez rollEncoder/pitchEncoder ponizej, nigdy
// bezposrednio przez ams56001/ams56002 + reczny TCA.selectChannel().
class ChannelEncoder {
  public:
    ChannelEncoder(TCA9548 &muxRef, AS5600 &sensorRef, uint8_t channelNum)
      : mux(muxRef), sensor(sensorRef), channel(channelNum) {}

    int rawAngle() {
      mux.selectChannel(channel);
      return sensor.rawAngle();
    }

    bool magnetDetected() {
      mux.selectChannel(channel);
      return sensor.magnetDetected();
    }

    bool isConnected() {
      mux.selectChannel(channel);
      return sensor.isConnected();
    }

    int readMagnitude() {
      mux.selectChannel(channel);
      return sensor.readMagnitude();
    }

    uint8_t getChannel() const { return channel; }

  private:
    TCA9548 &mux;
    AS5600 &sensor;
    uint8_t channel;
};

ChannelEncoder rollEncoder(TCA, ams56001, CH_ROLL);
ChannelEncoder pitchEncoder(TCA, ams56002, CH_PITCH);

const int MOTOR_MAX_ROLL  = 70;   //maksymalny PWM silnika ROLL (0-255)
const int MOTOR_MAX_PITCH = 80;   //maksymalny PWM silnika PITCH (0-255)
const float MOTOR_DEADZONE = 0.02; //2% martwej strefy symetrycznie

const float GAIN_ROLL  = 8.0;
const float GAIN_PITCH = 10.0;

const int DREF_PACKET_SIZE = 509; //potwierdzony rozmiar pakietu DREF X-Plane (uzyte w czesci C)

//==================== ZMIENNE POZYCJI / STANU LOTU ====================
int pitchRawBit;
int pitchRawBit_PreviousLoop;

int obrot = 0;
int aktualna_pozycja;

float rollRawBit;

unsigned long time_of_packet;
unsigned long tic;
unsigned long toc;

//======================TRIM (logika uzycia w czesci C, zakomentowana)=============================
int TRIMbuttonup = 41;
int TRIMbuttondown = 42;
float trim_ratio = 0;
float trim_gain = 0.2;
float frequency = 20; //uzywane tylko w zakomentowanym szkielecie TRIM w czesci C

unsigned long czas_kontrolny;
unsigned long czas_bezpieczenstwa;
int prog_czasu = 1000000; //po sekundzie (1000000 mikrosekund) bez pakietow silniki sie wylacza

//==============BUZZER=================================
int buzzer_pin = 19;

//==============DC motor pinout============
int R_PWM_1 = 2;
int R_EN_1 =  22;
int R_IS_1 = A0;

int L_PWM_1 = 3;
int L_EN_1 = 23;
int L_IS_1 = A1;

int R_PWM_2 = 5;
int R_EN_2 = 24;
int R_IS_2 = A2;

int L_PWM_2 = 6;
int L_EN_2 = 25;
int L_IS_2 = A3;

int MotorSpeed1 = 0;
int MotorSpeed2 = 0;

//============================kalibracja=============================
int przycisk_kalibracji = 53;

  // WRITE DATA (pozycje wyznaczane podczas kalibracji)
int lewy_skrajny = 2332;
int prawy_skrajny = 312;
int przedni_skrajny = -4000;
int tylny_skrajny = 10000;

   //READ DATA (wczytane z karty SD, uzywane w petli)
int lewy_skrajny_odczytany_z_SD;
int prawy_skrajny_odczytany_z_SD;
int przedni_skrajny_odczytany_z_SD;
int tylny_skrajny_odczytany_z_SD;

int ip1R = -1; //-1 = brak wpisu na karcie SD, uzyty zostanie domyslny adres IP
int ip2R = -1;
int ip3R = -1;
int ip4R = -1;

//=============UNIA (bajty <-> float, do dekodowania pakietow DATA)===================
 union {
        float f;
        unsigned char c_data[4];
        } char2float;

//========================ethernet shield================
byte mac[] = {
  0x48, 0x9D, 0x31, 0xC5, 0xCF, 0xFF
}; //MAC prawdziwy, z naklejki na shieldzie Ethernet
IPAddress ip(192, 168, 101, 177); //domyslny - nadpisywany w setup() wartoscia z karty SD

unsigned int localPort = 49004;

// Bufor pakietu przychodzacego DATA (5 + n*36 bajtow, n = liczba wierszy
// zaznaczonych naraz w panelu Data Output X-Plane przy tym samym tempie
// wysylki). 1472 B to maksymalny bezpieczny rozmiar pojedynczego pakietu UDP
// bez fragmentacji IP na standardowym Ethernecie (MTU 1500 - 28 B naglowkow
// IP/UDP) - starczy na >40 wierszy, z duzym zapasem na przyszlosc. Pamiec na
// Due (96 KB SRAM) to zaden problem.
const size_t PACKET_BUFFER_SIZE = 1472;
char packetBuffer[PACKET_BUFFER_SIZE];

EthernetUDP Udp;

int ilosc_odbieranych_parametrow;
int k;

//==================== FLAGI STANU DIAGNOSTYCZNEGO (ustawiane w setup(), aktualizowane w locie) ====================
bool g_muxOK = false;
bool g_rollEncoderOK = false;
bool g_pitchEncoderOK = false;

//========================MICRO SD=====================================
void parseAndSave(char *buff)
{
    char *name = strtok(buff, " =");
    if(name)
    {
        char *junk = strtok(NULL, " ");
        if(junk)
        {
            char *valu = strtok(NULL, " ");
            if(valu)
            {
                int val = atoi(valu);
                if(strcmp(name, "lewy_skrajny") == 0)      { lewy_skrajny_odczytany_z_SD = val; }
                if(strcmp(name, "prawy_skrajny") == 0)     { prawy_skrajny_odczytany_z_SD = val; }
                if(strcmp(name, "przedni_skrajny") == 0)   { przedni_skrajny_odczytany_z_SD = val; }
                if(strcmp(name, "tylny_skrajny") == 0)     { tylny_skrajny_odczytany_z_SD = val; }
                if(strcmp(name, "ip1") == 0)               { ip1R = val; }
                if(strcmp(name, "ip2") == 0)               { ip2R = val; }
                if(strcmp(name, "ip3") == 0)               { ip3R = val; }
                if(strcmp(name, "ip4") == 0)               { ip4R = val; }
            }
         }
      }
}

void loadCalibrationFromSD()
{
  //piny wspolne dla karty micro SD i modulu sieciowego (ta sama magistrala SPI)
  digitalWrite(10,HIGH); //wstrzymanie modulu sieciowego
  digitalWrite(4,LOW);   //uzbrojenie karty micro SD

  Serial.print(F("Initializing SD card..."));

  if (!SD.begin(4)) {
    Serial.println(F("initialization failed!"));
  } else {
    Serial.println(F("initialization done."));

    myFile = SD.open("calibration_and_IP.txt");
    if (myFile) {
      Serial.println(F("test.txt:"));
      char buffer[40];
      byte index = 0;
      while (myFile.available())
      {
        char c = myFile.read();
        if(c == '\n' || c == '\r')
        {
          parseAndSave(buffer);
          index = 0;
          buffer[index] = '\0';
        }
        else
        {
          buffer[index++] = c;
          buffer[index] = '\0';
        }
      }
      myFile.close();
    }
  }

  if(ip1R >= 0 && ip1R <= 255 && ip2R >= 0 && ip2R <= 255 && ip3R >= 0 && ip3R <= 255 && ip4R >= 0 && ip4R <= 255){
    ip = IPAddress(ip1R, ip2R, ip3R, ip4R);
    Serial.print(F("Adres IP wczytany z karty SD: "));
  } else {
    Serial.print(F("Brak poprawnego adresu IP na karcie SD, uzywam domyslnego: "));
  }
  Serial.println(ip);

  //wylaczenie karty micro SD i uzbrojenie modulu sieciowego
  digitalWrite(4,HIGH);
  digitalWrite(10,LOW);
}

//==================== DIAGNOSTYKA STARTOWA / BEEP CODES ====================
// beep(): N krotkich piknięć z pauza miedzy nimi (ostatnie bez koncowej pauzy)
void beep(uint8_t count, unsigned int onMs, unsigned int offMs)
{
  for (uint8_t i = 0; i < count; i++) {
    digitalWrite(buzzer_pin, HIGH);
    delay(onMs);
    digitalWrite(buzzer_pin, LOW);
    if (i < count - 1) delay(offMs);
  }
}

bool testMultiplexer()
{
  bool ok = TCA.isConnected();
  Serial.print(F("[DIAG] Multiplekser TCA9548A (0x70): "));
  Serial.println(ok ? F("OK") : F("BRAK ODPOWIEDZI NA I2C"));
  return ok;
}

bool testEncoder(ChannelEncoder &encoder, const __FlashStringHelper* name)
{
  Serial.print(F("[DIAG] Enkoder "));
  Serial.print(name);
  Serial.print(F(" (AS5600, kanal "));
  Serial.print(encoder.getChannel());
  Serial.print(F(" TCA9548): "));

  if (!encoder.isConnected()) {
    Serial.println(F("BRAK POLACZENIA I2C"));
    return false;
  }
  if (!encoder.magnetDetected()) {
    Serial.println(F("BRAK MAGNESU"));
    return false;
  }
  Serial.print(F("OK, magnitude="));
  Serial.println(encoder.readMagnitude());
  return true;
}

// Sekwencja CELOWO sprawdza multiplekser i OBA enkodery niezaleznie od wynikow
// poprzednich testow - w przeciwienstwie do starej wersji (while(1) na pierwszym
// niedzialajacym urzadzeniu). Dzieki temu kazdy start daje PELNA diagnoze
// wszystkich trzech elementow, a plytka nigdy nie zawiesza sie w setup().
// Kody piknięć: 1 = wszystko OK, 3 = multiplekser, 4 = enkoder ROLL (pierwszy),
// 5 = enkoder PITCH (drugi). Jesli jest kilka awarii naraz - uslyszysz kazdy
// kod po kolei, z pauza miedzy nimi.
void runStartupDiagnostics()
{
  Serial.println(F("====== DIAGNOSTYKA STARTOWA ======"));

  g_muxOK = testMultiplexer();
  g_rollEncoderOK  = testEncoder(rollEncoder,  F("ROLL (pierwszy)"));
  g_pitchEncoderOK = testEncoder(pitchEncoder, F("PITCH (drugi)"));

  if (g_muxOK && g_rollEncoderOK && g_pitchEncoderOK) {
    Serial.println(F("[DIAG] Wszystko sprawne - 1 piknięcie."));
    beep(1, 100, 0);
    return;
  }

  Serial.println(F("[DIAG] Wykryto awarie - sygnalizuje kazda z osobna:"));
  if (!g_muxOK) {
    Serial.println(F("  -> 3 piknięcia: multiplekser TCA9548A"));
    beep(3, 150, 150);
    delay(500);
  }
  if (!g_rollEncoderOK) {
    Serial.println(F("  -> 4 piknięcia: enkoder ROLL (pierwszy, kanal 0)"));
    beep(4, 150, 150);
    delay(500);
  }
  if (!g_pitchEncoderOK) {
    Serial.println(F("  -> 5 piknięć: enkoder PITCH (drugi, kanal 1)"));
    beep(5, 150, 150);
    delay(500);
  }
}

void initEthernet()
{
  Ethernet.begin(mac, ip);

  if (Ethernet.hardwareStatus() == EthernetNoHardware) {
    Serial.println(F("[DIAG] Shield Ethernet NIE wykryty - 2 piknięcia."));
    // W oryginalnej wersji byl tu while(true){delay(1);} - blokujace NA ZAWSZE.
    // Tu: sygnal dzwiekowy + KONTYNUACJA dzialania. Bez sieci urzadzenie nie
    // dostanie danych z X-Plane, ale kalibracja (przycisk + enkodery + silniki)
    // powinna dzialac lokalnie, wiec nie ma powodu blokowac calego sprzetu.
    beep(2, 150, 150);
    delay(500);
  } else if (Ethernet.linkStatus() == LinkOFF) {
    Serial.println(F("[DIAG] Kabel Ethernet nie jest podlaczony (shield OK, link DOWN)."));
  }

  Udp.begin(localPort);
}

void initMotorPins()
{
  pinMode(R_PWM_1, OUTPUT); pinMode(R_EN_1, OUTPUT); pinMode(R_IS_1, INPUT);
  pinMode(L_PWM_1, OUTPUT); pinMode(L_EN_1, OUTPUT); pinMode(L_IS_1, INPUT);
  pinMode(R_PWM_2, OUTPUT); pinMode(R_EN_2, OUTPUT); pinMode(R_IS_2, INPUT);
  pinMode(L_PWM_2, OUTPUT); pinMode(L_EN_2, OUTPUT); pinMode(L_IS_2, INPUT);
  analogReadResolution(12);

  digitalWrite(R_EN_1, HIGH); digitalWrite(L_EN_1, HIGH);
  digitalWrite(R_EN_2, HIGH); digitalWrite(L_EN_2, HIGH);
}

// Pelne, bezpieczne zatrzymanie obu silnikow: PWM=0 ORAZ rozbrojenie EN (stan
// wysokiej impedancji / swobodny obrot), a nie samo PWM=0 (ktore przy obu
// polmostkach wysterowanych na 0 jednoczesnie daje w praktyce HAMOWANIE, a
// nie swobodny obrot). W sytuacji awaryjnej (zgubiony magnes, utracona
// komunikacja, przerwana kalibracja) chcemy, zeby wolant dal sie swobodnie
// obracac reka, a nie stawial nieoczekiwany opor - dlatego to jest jedyna,
// ujednolicona funkcja "zatrzymaj silniki" uzywana wszedzie. Ponowne
// uzbrojenie EN dzieje sie automatycznie na poczatku handleIncomingPacket()
// przy kazdym kolejnym odebranym pakiecie (i na starcie startCalibration()),
// wiec nic dodatkowo nie trzeba robic, zeby wrocic do normalnej pracy.
void stopAllMotors()
{
  analogWrite(R_PWM_1, 0); analogWrite(L_PWM_1, 0);
  analogWrite(R_PWM_2, 0); analogWrite(L_PWM_2, 0);

  digitalWrite(R_EN_1, LOW); digitalWrite(L_EN_1, LOW);
  digitalWrite(R_EN_2, LOW); digitalWrite(L_EN_2, LOW);
}

//==================== KONTROLA UTRATY MAGNESU W LOCIE ====================
// W odroznieniu od testu startowego (jednorazowego), to sprawdzenie dziala
// co kazda iteracje petli i chroni przed sytuacja, w ktorej magnes "zniknie"
// (np. odklei sie / obluzuje) juz PODCZAS lotu, a nie tylko na starcie.
bool g_rollMagnetOK = true;
bool g_pitchMagnetOK = true;

unsigned long g_alarmLastToggle = 0;
bool g_alarmState = false;
const unsigned long ALARM_TOGGLE_MS = 200;

void checkMagnetPresence()
{
  bool rollNow = rollEncoder.magnetDetected();
  bool pitchNow = pitchEncoder.magnetDetected();

  if (!rollNow && g_rollMagnetOK)  Serial.println(F("[ALARM] Utrata magnesu: ROLL! Silniki zatrzymane."));
  if (!pitchNow && g_pitchMagnetOK) Serial.println(F("[ALARM] Utrata magnesu: PITCH! Silniki zatrzymane."));
  if (rollNow && !g_rollMagnetOK)  Serial.println(F("[ALARM] Magnes ROLL odzyskany."));
  if (pitchNow && !g_pitchMagnetOK) Serial.println(F("[ALARM] Magnes PITCH odzyskany."));

  g_rollMagnetOK = rollNow;
  g_pitchMagnetOK = pitchNow;
}

bool magnetAlarmActive()
{
  return !g_rollMagnetOK || !g_pitchMagnetOK;
}

// Nieblokujacy sygnal dzwiekowy alarmu (miganie buzzera przez millis(), bez
// delay()) - dziala rownolegle z reszta petli (UDP, silniki, watchdog).
void serviceAlarmBuzzer()
{
  if (magnetAlarmActive()) {
    unsigned long now = millis();
    if (now - g_alarmLastToggle >= ALARM_TOGGLE_MS) {
      g_alarmLastToggle = now;
      g_alarmState = !g_alarmState;
      digitalWrite(buzzer_pin, g_alarmState ? HIGH : LOW);
    }
  } else if (g_alarmState) {
    g_alarmState = false;
    digitalWrite(buzzer_pin, LOW);
  }
}

//==================== PROGRAMOWY WATCHDOG (TIMER + RESET) ====================
// Arduino Due (SAM3X8E) NIE ma bezpiecznie dostepnego z poziomu szkicu
// sprzetowego WDT: rdzen Arduino wylacza go w variant.cpp PRZED setup(), a
// rejestr WDT_MR jest "write-once" per reset - pozniejsze wlaczenie WDT z
// poziomu szkicu moze zostac po cichu zignorowane albo (udokumentowany
// przypadek na forum Arduino) doprowadzic do zawieszenia plytki wymagajacego
// procedury "erase". Bezpieczne uzycie prawdziwego WDT wymaga edycji
// variant.cpp (plik rdzenia, POZA tym szkicem) - nie robimy tego.
//
// Zamiast tego: niezalezny Timer Counter generuje przerwanie co ok. 100ms.
// Jesli od ostatniego feedWatchdog() (wywolywane na poczatku kazdej iteracji
// loop()) minelo wiecej niz WATCHDOG_TIMEOUT_MS, przerwanie wymusza PELNY
// reset procesora przez kontroler RSTC - oddzielny peryferal, ktory NIE
// dotyka WDT_MR i nie jest objety opisanym wyzej ryzykiem.
//
// Uzyto TC2/kanal 0 (ID_TC6) celowo - NIE TC0: pin 2 (R_PWM_1, uzywany tu z
// analogWrite() do sterowania silnikiem ROLL) jest fizycznie podlaczony do
// TC0/kanal 0 (TIOA0) na Due, wiec TC0 jest dla nas zakazany. TC2/kanal 0
// (ID_TC6) odpowiada za TIOB6 na pinie 4 - ten pin w tym szkicu sluzy
// wylacznie jako zwykle cyfrowe CS karty SD (pinMode/digitalWrite), nigdy
// analogWrite(), wiec uzycie TC2/kanal 0 na potrzeby watchdoga nie koliduje
// z zadnym PWM w tym projekcie (kazdy kanal TC ma wlasny, niezalezny ID
// zegara/przerwania, wiec nawet gdyby inny pin silnika dzielil ten sam
// modul TC2 na INNYM kanale, nie mialoby to znaczenia).
//
// Chroni to przede wszystkim przed najbardziej prawdopodobnym realnym
// zawieszeniem tego ukladu: zablokowana magistrala I2C (np. SDA/SCL
// przytrzymane nisko przez TCA9548A/AS5600). NIE zabezpiecza przed
// zawieszeniem w sekcji z wylaczonymi przerwaniami globalnymi - ten szkic
// takiej sekcji nigdzie nie uzywa.
//
// ZALECENIE: przed zaufaniem temu mechanizmowi w locie, przetestuj go osobno
// (np. tymczasowo wstaw "while(1);" gdziekolwiek w loop() i potwierdz, ze
// plytka faktycznie resetuje sie sama po ok. WATCHDOG_TIMEOUT_MS).

const unsigned long WATCHDOG_TIMEOUT_MS = 3000UL;
const unsigned long WATCHDOG_CHECK_HZ   = 10;

volatile unsigned long g_watchdogLastFeed = 0;
volatile bool g_watchdogArmed = false;

void feedWatchdog()
{
  g_watchdogLastFeed = millis();
}

void forceSystemReset()
{
  RSTC->RSTC_CR = RSTC_CR_KEY(0xA5) | RSTC_CR_PROCRST | RSTC_CR_PERRST;
  while (true) {} // nie powinno tu dotrzec - reset nastepuje natychmiast
}

void TC6_Handler()
{
  TC_GetStatus(TC2, 0); //kasuje flage przerwania
  if (!g_watchdogArmed) return;
  if (millis() - g_watchdogLastFeed > WATCHDOG_TIMEOUT_MS) {
    forceSystemReset();
  }
}

void initWatchdog()
{
  pmc_set_writeprotect(false);
  pmc_enable_periph_clk(ID_TC6);
  TC_Configure(TC2, 0, TC_CMR_WAVE | TC_CMR_WAVSEL_UP_RC | TC_CMR_TCCLKS_TIMER_CLOCK4);
  uint32_t rc = VARIANT_MCK / 128 / WATCHDOG_CHECK_HZ; //TIMER_CLOCK4 = MCK/128
  TC_SetRC(TC2, 0, rc);
  TC_Start(TC2, 0);
  TC2->TC_CHANNEL[0].TC_IER = TC_IER_CPCS;
  TC2->TC_CHANNEL[0].TC_IDR = ~TC_IER_CPCS;
  NVIC_EnableIRQ(TC6_IRQn);

  feedWatchdog();
  g_watchdogArmed = true;
  Serial.println(F("[WATCHDOG] Uzbrojony (programowy, TC2/kanal0 + RSTC, timeout 3000 ms)"));
}

//##############################VOID SETUP####################################
void setup() {
  pinMode(4, OUTPUT);  //CS karty SD
  pinMode(10, OUTPUT); //CS modulu Ethernet

  Serial.begin(115200);
  while (!Serial) { ; }

  pinMode(buzzer_pin, OUTPUT);
  digitalWrite(buzzer_pin, LOW);

  loadCalibrationFromSD();
  initEthernet();
  initMotorPins();

  //==============czujnik magnetyczny===============
  Wire.begin();
  TCA.begin();
  ams56001.begin();
  ams56002.begin();

  pinMode(przycisk_kalibracji, INPUT_PULLUP);
  pinMode(TRIMbuttonup, INPUT);
  pinMode(TRIMbuttondown, INPUT);

  runStartupDiagnostics();
  initWatchdog();

  czas_kontrolny = micros();
  Serial.println(F("[SETUP] Zakonczono."));
}//###################end of void setup##############################

//===================== CZESC B: PETLA GLOWNA / KOMUNIKACJA Z X-PLANE =====================

//---------------- ROLL ----------------
float readRollPosition()
{
  lewy_skrajny = lewy_skrajny_odczytany_z_SD;
  prawy_skrajny = prawy_skrajny_odczytany_z_SD;

  rollRawBit = rollEncoder.rawAngle();

  if (lewy_skrajny > prawy_skrajny) {
    prawy_skrajny += 4096;
    if (rollRawBit >= 0 && rollRawBit < lewy_skrajny - 300) {
      rollRawBit += 4096;
    }
  }

  float rel = map(rollRawBit, lewy_skrajny, prawy_skrajny, -1000, 1000);
  rel = rel / 1000.0;
  rel = constrain(rel, -1.00, 1.00);
  return rel;
}

//---------------- PITCH ----------------
// Odczyt surowego kata i aktualizacja licznika pelnych obrotow (obrot) na
// podstawie przejscia przez granice 0/4095. Wspolna logika dla normalnej
// pracy (pakiet odebrany) i fazy "bez pakietu" (podtrzymanie synchronizacji).
void updatePitchRevolutionCounter()
{
  pitchRawBit = pitchEncoder.rawAngle();
  if (pitchRawBit_PreviousLoop > 3000 && pitchRawBit < 1000) obrot += 1;
  if (pitchRawBit_PreviousLoop < 1000 && pitchRawBit > 3000) obrot -= 1;
  pitchRawBit_PreviousLoop = pitchRawBit;
  aktualna_pozycja = pitchRawBit + obrot * 4096;
}

// NOWOSC: korekta "zgubionego" obrotu zamiast samego constrain().
// Jesli oś podluzna przy starcie jest fizycznie wyciagnieta/wepchnieta wzgledem
// zakladanej pozycji, zliczanie obrotow (obrot*4096 + raw) moze wyladowac
// daleko poza skalibrowanym zakresem [przedni_skrajny_odczytany_z_SD, tylny_skrajny_odczytany_z_SD].
// Dotychczas taka wartosc byla po prostu "obcinana" przez constrain() - co w
// praktyce tworzylo ogromna martwa strefe (oś fizycznie sie rusza, a
// aktualna_pozycja stoi przy sciance zakresu). Tutaj: jesli przekroczenie jest
// WIEKSZE NIZ JEDNA PELNA REWOLUCJA (PITCH_RESYNC_MARGIN), zakladamy ze to
// pomylka liczby obrotow (a nie normalne, chwilowe przekroczenie np. przez
// docisniecie pilota), i korygujemy "obrot" tak, zeby pozycja wylladowala
// dokladnie na najblizszej granicy zakresu. Mniejsze przekroczenia (w
// granicach jednej rewolucji) NIE sa korygowane - to normalny zakres pracy
// obsluzony przez zwykly constrain() ponizej.
const int PITCH_RESYNC_MARGIN = 4096; //jedna pelna rewolucja marginesu

void resyncPitchIfOutOfRange()
{
  int range = tylny_skrajny_odczytany_z_SD - przedni_skrajny_odczytany_z_SD;
  if (range <= 0) return; //kalibracja niepoprawna/niewykonana - nic nie rob

  if (aktualna_pozycja < przedni_skrajny_odczytany_z_SD - PITCH_RESYNC_MARGIN) {
    int obrotCorrection = (przedni_skrajny_odczytany_z_SD - aktualna_pozycja + 2048) / 4096;
    obrot += obrotCorrection;
    aktualna_pozycja += obrotCorrection * 4096;
    Serial.print(F("[RESYNC PITCH] Pozycja znacznie poza zakresem (za daleko) - skorygowano obrot o "));
    Serial.println(obrotCorrection);
  }
  else if (aktualna_pozycja > tylny_skrajny_odczytany_z_SD + PITCH_RESYNC_MARGIN) {
    int obrotCorrection = (tylny_skrajny_odczytany_z_SD - aktualna_pozycja - 2048) / 4096;
    obrot += obrotCorrection;
    aktualna_pozycja += obrotCorrection * 4096;
    Serial.print(F("[RESYNC PITCH] Pozycja znacznie poza zakresem (za blisko) - skorygowano obrot o "));
    Serial.println(obrotCorrection);
  }
}

float readPitchPosition()
{
  updatePitchRevolutionCounter();
  resyncPitchIfOutOfRange();

  aktualna_pozycja = constrain(aktualna_pozycja, przedni_skrajny_odczytany_z_SD, tylny_skrajny_odczytany_z_SD);
  float rel = map(aktualna_pozycja, przedni_skrajny_odczytany_z_SD, tylny_skrajny_odczytany_z_SD, -1000, 1000);
  rel = rel / 1000.0;
  rel = constrain(rel, -1.00, 1.00);
  return rel;
}

//---------------- GESTOSC WZGLEDNA (XP11 idx 6 / XP12 idx 151) ----------------
float findRelativeDensity(const int id[], double receivedValues[][8], int count)
{
  for (int j = 0; j < count; j++) {
    if (id[j] == 151) return receivedValues[j][3]; //X-Plane 12 (priorytet)
  }
  for (int j = 0; j < count; j++) {
    if (id[j] == 6) return receivedValues[j][3]; //X-Plane 11 (fallback)
  }
  return 1.0; //brak danych o gestosci - wartosc neutralna
}

//---------------- WZORY NA SILE ----------------
void computeForces(float rollPos, float pitchPos, float relDensity, double iasKts, double &F_roll, double &F_pitch)
{
  iasKts = constrain(iasKts, 0, 200);
  F_roll  = GAIN_ROLL  * pow((iasKts / 200.0), 2) * relDensity * rollPos;
  F_pitch = GAIN_PITCH * pow((iasKts / 200.0), 2) * relDensity * pitchPos;
  F_roll  = constrain(F_roll, -1, 1);
  F_pitch = constrain(F_pitch, -1, 1);
}

//---------------- GENERYCZNE STEROWANIE SILNIKIEM DC ----------------
// Zastepuje dwa prawie identyczne bloki ROLL/PITCH z oryginalnej wersji.
// Zwraca aktualnie zadany PWM (0 w martwej strefie) - do logowania.
int driveMotor(double force, uint8_t pinR_PWM, uint8_t pinL_PWM, int pwmMax, float deadzone)
{
  int pwmOut = 0;
  int joypos = (int)(fabs(force) * 1000);
  joypos = constrain(joypos, 0, 1000);

  if (force <= -deadzone) {
    pwmOut = map(joypos, 20, 1000, 0, pwmMax);
    analogWrite(pinL_PWM, 0);
    analogWrite(pinR_PWM, pwmOut);
  } else if (force > deadzone) {
    pwmOut = map(joypos, 20, 1000, 0, pwmMax);
    analogWrite(pinR_PWM, 0);
    analogWrite(pinL_PWM, pwmOut);
  } else {
    analogWrite(pinR_PWM, 0);
    analogWrite(pinL_PWM, 0);
  }
  return pwmOut;
}

//---------------- ODPOWIEDZ DO X-PLANE (pakiet DATA) ----------------
void sendReplyToXPlane(float rollPos, float pitchPos)
{
  byte *b  = (byte *)&rollPos;
  byte *b2 = (byte *)&pitchPos;

  //indeks wiersza DATA (8 = "joystick ail/elev/rud") jako int32 - TAK JAK W ORYGINALE.
  //Potwierdzone na prawdziwym sprzecie: X-Plane oczekuje int32 w obie strony.
  byte msg[41] = {
    0x44,0x41,0x54,0x41,0x00, 0x08,0x00,0x00,0x00,
    b2[0],b2[1],b2[2],b2[3], b[0],b[1],b[2],b[3],
    0x00,0xc0,0x79,0xc4, 0x00,0xc0,0x79,0xc4,
    0x00,0xc0,0x79,0xc4, 0x00,0xc0,0x79,0xc4,
    0x00,0xc0,0x79,0xc4, 0x00,0xc0,0x79,0xc4
  };

  IPAddress wysylka_ip = Udp.remoteIP();
  unsigned int wysylka_port = Udp.remotePort() - 1; //port o 1 mniejszy niz port z ktorego odbieramy

  Serial.print(F("[WYSYLKA] 41 B do "));
  Serial.print(wysylka_ip);
  Serial.print(F(":"));
  Serial.println(wysylka_port);

  Udp.beginPacket(wysylka_ip, wysylka_port);
  Udp.write(msg, 41);
  Udp.endPacket();
}

void logMotorDiagnostics(double F_roll, double F_pitch)
{
  Serial.print(F("[SILNIKI] ROLL: sila="));
  Serial.print(F_roll, 3);
  Serial.print(F("  PWM="));
  if (F_roll <= -MOTOR_DEADZONE) { Serial.print(MotorSpeed1); Serial.print(F(" (R_PWM_1)")); }
  else if (F_roll > MOTOR_DEADZONE) { Serial.print(MotorSpeed1); Serial.print(F(" (L_PWM_1)")); }
  else { Serial.print(F("0 (STOP)")); }

  Serial.print(F("   |   PITCH: sila="));
  Serial.print(F_pitch, 3);
  Serial.print(F("  PWM="));
  if (F_pitch <= -MOTOR_DEADZONE) { Serial.print(MotorSpeed2); Serial.print(F(" (R_PWM_2)")); }
  else if (F_pitch > MOTOR_DEADZONE) { Serial.print(MotorSpeed2); Serial.print(F(" (L_PWM_2)")); }
  else { Serial.print(F("0 (STOP)")); }
  Serial.println();
}

//---------------- OBSLUGA ODEBRANEGO PAKIETU DATA ----------------
void handleIncomingPacket(int packetSize)
{
  tic = micros();

  // BUGFIX: zabezpieczenie przed przepelnieniem packetBuffer. Udp.read()
  // nizej kopiuje dokladnie packetSize bajtow - bez tej kontroli pakiet
  // wiekszy niz bufor nadpisalby sasiednie zmienne globalne w pamieci.
  // Pakiet po prostu jest odrzucany (nie wywolujemy Udp.read()) - kolejne
  // wywolanie Udp.parsePacket() samo przejdzie do nastepnego pakietu.
  if (packetSize > (int)PACKET_BUFFER_SIZE) {
    Serial.print(F("[ODBIOR] Pakiet za duzy ("));
    Serial.print(packetSize);
    Serial.print(F(" B > bufor "));
    Serial.print(PACKET_BUFFER_SIZE);
    Serial.println(F(" B) - ODRZUCONY."));
    return;
  }

  // BUGFIX: minimalny bezpieczny rozmiar to naglowek (5 B) + co najmniej
  // jeden pelny wiersz danych (36 B) = 41 B. Bez tej kontroli zbyt maly albo
  // znieksztalcony pakiet (np. przypadkowy pakiet UDP z innego urzadzenia w
  // sieci, trafiajacy akurat na ten port) dawalby
  // ilosc_odbieranych_parametrow <= 0 - a przy tablicach o zmiennym rozmiarze
  // (receivedValues[][8], id[]) ponizej to zachowanie niezdefiniowane. Kod dalej i
  // tak zaklada co najmniej jeden wiersz (np. receivedValues[0][0] jako predkosc
  // IAS), wiec odrzucamy pakiet zanim cokolwiek z nim zrobimy.
  const int MIN_DATA_PACKET_SIZE = 41; // 5 B naglowka + 1 wiersz (36 B)
  if (packetSize < MIN_DATA_PACKET_SIZE) {
    Serial.print(F("[ODBIOR] Pakiet za maly ("));
    Serial.print(packetSize);
    Serial.print(F(" B < min "));
    Serial.print(MIN_DATA_PACKET_SIZE);
    Serial.println(F(" B) - ODRZUCONY."));
    return;
  }

  IPAddress remote = Udp.remoteIP();
  unsigned int remote_port = Udp.remotePort();

  Serial.print(F("[ODBIOR] "));
  Serial.print(packetSize);
  Serial.print(F(" B od "));
  Serial.print(remote);
  Serial.print(F(":"));
  Serial.print(remote_port);
  Serial.print(F(" -> nasz port "));
  Serial.println(localPort);

  Udp.read(packetBuffer, packetSize);

  ilosc_odbieranych_parametrow = (packetSize - 5) / 36;
  double receivedValues[ilosc_odbieranych_parametrow][8];
  int id[ilosc_odbieranych_parametrow];

  for (int j = 0; j < ilosc_odbieranych_parametrow; j++) {
    id[j] = (((packetBuffer[8+36*j]) * 256 + packetBuffer[7+36*j]) * 256 + packetBuffer[6+36*j]) * 256 + packetBuffer[5+36*j];
  }
  for (int j = 0; j < ilosc_odbieranych_parametrow; j++) {
    k = 0;
    for (int i = 9+36*j; i < 5+36+36*j; i += 4) {
      char2float.c_data[0] = packetBuffer[i];
      char2float.c_data[1] = packetBuffer[i+1];
      char2float.c_data[2] = packetBuffer[i+2];
      char2float.c_data[3] = packetBuffer[i+3];
      receivedValues[j][k] = char2float.f;
      k++;
    }
  }

  float rollPos = readRollPosition();
  Serial.print(F("aktualny bit ")); Serial.println(rollRawBit);
  Serial.print(F(" pozycja relatywna ")); Serial.println(rollPos);

  float pitchPos = readPitchPosition();
  Serial.print(F("obrot: ")); Serial.print(obrot);
  Serial.print(F("  aktualna pozycja: ")); Serial.print(aktualna_pozycja);
  Serial.print(F(" pozycja relatywna2 ")); Serial.println(pitchPos);

  sendReplyToXPlane(rollPos, pitchPos);

  float relDensity = findRelativeDensity(id, receivedValues, ilosc_odbieranych_parametrow);

  double F_roll, F_pitch;
  computeForces(rollPos, pitchPos, relDensity, receivedValues[0][0], F_roll, F_pitch);

  digitalWrite(R_EN_1,HIGH); digitalWrite(L_EN_1,HIGH);
  digitalWrite(R_EN_2,HIGH); digitalWrite(L_EN_2,HIGH);

  if (magnetAlarmActive()) {
    stopAllMotors();
    MotorSpeed1 = 0; MotorSpeed2 = 0;
  } else {
    MotorSpeed1 = driveMotor(F_roll,  R_PWM_1, L_PWM_1, MOTOR_MAX_ROLL,  MOTOR_DEADZONE);
    MotorSpeed2 = driveMotor(F_pitch, R_PWM_2, L_PWM_2, MOTOR_MAX_PITCH, MOTOR_DEADZONE);
  }

  logMotorDiagnostics(F_roll, F_pitch);

  toc = micros();
  time_of_packet = toc - tic;

  czas_bezpieczenstwa = 0;
  czas_kontrolny = micros();
}

//---------------- BRAK PAKIETU W TEJ ITERACJI ----------------
void handleNoPacket()
{
  czas_bezpieczenstwa = micros() - czas_kontrolny;
  if (czas_bezpieczenstwa >= (unsigned long)prog_czasu) {
    stopAllMotors(); //PWM=0 + EN=LOW juz w jednym miejscu, patrz definicja funkcji
  }

  //utrzymanie synchronizacji licznika obrotow PITCH nawet bez pakietow z X-Plane
  updatePitchRevolutionCounter();
  resyncPitchIfOutOfRange();
}

//===================== CZESC C: NIEBLOKUJACA KALIBRACJA (automat stanow) + DREF =====================

// Parametry czasowe identyczne jak w oryginalnej (blokujacej) wersji - tylko
// realizowane przez millis() zamiast delay(), zeby nie zamrazac reszty petli
// (UDP, watchdog, alarm magnesu) na kilka-kilkanascie sekund kalibracji.
const int CAL_MOTOR_ROLL = 45;
const int CAL_MOTOR_PITCH = 80;
const unsigned long CAL_ROLL_PHASE_MS = 2000UL;
const unsigned long CAL_PITCH_SETTLE_MS = 2000UL;
const unsigned long CAL_PITCH_REVCOUNT_MS = 3000UL;
// Zabezpieczenie timeout: cala sekwencja kalibracji (suma wszystkich faz
// powyzej to ok. 9-10s) nie powinna nigdy przekroczyc tej wartosci. Jesli
// przekroczy - to znak, ze cos poszlo nie tak (np. zawieszony odczyt I2C w
// trakcie), wiec przerywamy kalibracje bezpiecznie zamiast ja konczyc i
// zapisywac potencjalnie bledne dane na karte SD.
const unsigned long CAL_SEQUENCE_TIMEOUT_MS = 20000UL;

enum CalState : uint8_t {
  CAL_IDLE = 0,
  CAL_ROLL_LEFT_RUN,
  CAL_ROLL_LEFT_BEEP,
  CAL_ROLL_RIGHT_RUN,
  CAL_ROLL_RIGHT_BEEP,
  CAL_PITCH_FRONT_RUN,
  CAL_PITCH_FRONT_BEEP,
  CAL_PITCH_BACK_RUN,
  CAL_PITCH_BACK_BEEP,
  CAL_SAVE,
  CAL_FINISH_BEEP1_ON,
  CAL_FINISH_BEEP1_OFF,
  CAL_FINISH_BEEP2_ON,
  CAL_FINISH_BEEP2_OFF
};

CalState g_calState = CAL_IDLE;
unsigned long g_calStateStart = 0;
unsigned long g_calSequenceStart = 0;

bool calibrationInProgress() { return g_calState != CAL_IDLE; }

void calEnter(CalState next)
{
  g_calState = next;
  g_calStateStart = millis();
}

void abortCalibration(const __FlashStringHelper* reason)
{
  Serial.print(F("[KALIBRACJA] PRZERWANO: "));
  Serial.println(reason);
  stopAllMotors();
  //pojedynczy dlugi sygnal bledu - odrozniony od normalnego zakonczenia (dwa krotkie)
  digitalWrite(buzzer_pin, HIGH);
  delay(1000);
  digitalWrite(buzzer_pin, LOW);
  g_calState = CAL_IDLE;
}

void saveCalibrationToSD()
{
  digitalWrite(10, HIGH);
  digitalWrite(4, LOW);

  Serial.print(F("Initializing SD card..."));
  if (!SD.begin(4)) {
    Serial.println(F("initialization failed!"));
    digitalWrite(4, HIGH);
    digitalWrite(10, LOW);
    return;
  }
  Serial.println(F("initialization done."));

  SD.remove("calibration_and_IP.txt");
  myFile = SD.open("calibration_and_IP.txt", FILE_WRITE);
  if (myFile) {
    Serial.print(F("Writing to test.txt..."));
    myFile.print(F("lewy_skrajny = "));    myFile.println(lewy_skrajny);
    myFile.print(F("prawy_skrajny = "));   myFile.println(prawy_skrajny);
    myFile.print(F("przedni_skrajny = ")); myFile.println(przedni_skrajny);
    myFile.print(F("tylny_skrajny = "));   myFile.println(tylny_skrajny);
    myFile.close();
    Serial.println(F("done."));
  } else {
    Serial.println(F("error opening test.txt"));
  }

  //ponowny odczyt, zeby nowe wartosci od razu zaczely obowiazywac w petli
  myFile = SD.open("calibration_and_IP.txt");
  if (myFile) {
    char buffer[40];
    byte index = 0;
    while (myFile.available()) {
      char c = myFile.read();
      if (c == '\n' || c == '\r') {
        parseAndSave(buffer);
        index = 0;
        buffer[index] = '\0';
      } else {
        buffer[index++] = c;
        buffer[index] = '\0';
      }
    }
    myFile.close();
  }

  Serial.print(F("lewy_skrajny "));    Serial.println(lewy_skrajny_odczytany_z_SD);
  Serial.print(F("prawy_skrajny "));   Serial.println(prawy_skrajny_odczytany_z_SD);
  Serial.print(F("przedni_skrajny ")); Serial.println(przedni_skrajny_odczytany_z_SD);
  Serial.print(F("tylny_skrajny "));   Serial.println(tylny_skrajny_odczytany_z_SD);

  digitalWrite(4, HIGH);
  digitalWrite(10, LOW);
}

void startCalibration()
{
  Serial.println(F("[KALIBRACJA] Start (automat stanow, nieblokujacy)"));
  g_calSequenceStart = millis();

  digitalWrite(R_EN_1,HIGH); digitalWrite(L_EN_1,HIGH);
  digitalWrite(R_EN_2,HIGH); digitalWrite(L_EN_2,HIGH);

  MotorSpeed1 = CAL_MOTOR_ROLL;
  analogWrite(R_PWM_1, 0);
  analogWrite(L_PWM_1, MotorSpeed1); //counter clock wise
  calEnter(CAL_ROLL_LEFT_RUN);
}

// Wywolywana co kazda iteracje loop(), gdy kalibracja jest w toku. Zastepuje
// oryginalna, w pelni blokujaca wersje (ktora przez caly czas kalibracji -
// kilkanascie sekund - nie obslugiwala ani UDP, ani watchdoga). Tutaj kazdy
// stan sprawdza tylko ile czasu minelo (millis()) i albo czeka, albo
// przechodzi dalej - loop() zawsze wraca natychmiast.
void updateCalibration()
{
  if (g_calState == CAL_IDLE) return;

  feedWatchdog();

  if (millis() - g_calSequenceStart > CAL_SEQUENCE_TIMEOUT_MS) {
    abortCalibration(F("przekroczono globalny limit czasu calej sekwencji"));
    return;
  }

  unsigned long elapsed = millis() - g_calStateStart;

  switch (g_calState) {

    case CAL_ROLL_LEFT_RUN:
      if (elapsed >= CAL_ROLL_PHASE_MS) {
        lewy_skrajny = rollEncoder.rawAngle(); //rollEncoder sam wybiera swoj kanal
        digitalWrite(buzzer_pin, HIGH);
        calEnter(CAL_ROLL_LEFT_BEEP);
      }
      break;

    case CAL_ROLL_LEFT_BEEP:
      if (elapsed >= 200) {
        digitalWrite(buzzer_pin, LOW);
        if (elapsed >= 400) {
          analogWrite(L_PWM_1, 0);
          analogWrite(R_PWM_1, MotorSpeed1); //clock wise
          calEnter(CAL_ROLL_RIGHT_RUN);
        }
      }
      break;

    case CAL_ROLL_RIGHT_RUN:
      if (elapsed >= CAL_ROLL_PHASE_MS) {
        prawy_skrajny = rollEncoder.rawAngle();
        digitalWrite(buzzer_pin, HIGH);
        calEnter(CAL_ROLL_RIGHT_BEEP);
      }
      break;

    case CAL_ROLL_RIGHT_BEEP:
      if (elapsed >= 200) {
        digitalWrite(buzzer_pin, LOW);
        if (elapsed >= 400) {
          analogWrite(R_PWM_1, 0);
          analogWrite(L_PWM_1, 0);

          MotorSpeed2 = CAL_MOTOR_PITCH;
          analogWrite(R_PWM_2, 0);
          analogWrite(L_PWM_2, MotorSpeed2);
          calEnter(CAL_PITCH_FRONT_RUN);
        }
      }
      break;

    case CAL_PITCH_FRONT_RUN:
      if (elapsed >= CAL_PITCH_SETTLE_MS) {
        przedni_skrajny = pitchEncoder.rawAngle();
        digitalWrite(buzzer_pin, HIGH);
        calEnter(CAL_PITCH_FRONT_BEEP);
      }
      break;

    case CAL_PITCH_FRONT_BEEP:
      if (elapsed >= 200) {
        digitalWrite(buzzer_pin, LOW);
        if (elapsed >= 400) {
          analogWrite(L_PWM_2, 0);
          analogWrite(R_PWM_2, MotorSpeed2); //kierunek w strone pilota
          pitchRawBit_PreviousLoop = pitchEncoder.rawAngle();
          obrot = 0;
          calEnter(CAL_PITCH_BACK_RUN);
        }
      }
      break;

    case CAL_PITCH_BACK_RUN:
      //probkowanie co kazda iteracje petli (szybciej/dokladniej niz oryginalne
      //delay(10)) przez CAL_PITCH_REVCOUNT_MS, zeby poprawnie zliczyc pelne
      //obroty magnesu (obrot) w tym kierunku.
      pitchRawBit = pitchEncoder.rawAngle();
      if (pitchRawBit_PreviousLoop > 3000 && pitchRawBit < 1000) obrot += 1;
      if (pitchRawBit_PreviousLoop < 1000 && pitchRawBit > 3000) obrot -= 1;
      pitchRawBit_PreviousLoop = pitchRawBit;

      if (elapsed >= CAL_PITCH_REVCOUNT_MS) {
        aktualna_pozycja = pitchRawBit + obrot * 4096;
        tylny_skrajny = aktualna_pozycja;
        digitalWrite(buzzer_pin, HIGH);
        calEnter(CAL_PITCH_BACK_BEEP);
      }
      break;

    case CAL_PITCH_BACK_BEEP:
      if (elapsed >= 200) {
        digitalWrite(buzzer_pin, LOW);
        if (elapsed >= 400) {
          analogWrite(R_PWM_2, 0);
          analogWrite(L_PWM_2, 0);
          calEnter(CAL_SAVE);
        }
      }
      break;

    case CAL_SAVE:
      saveCalibrationToSD();
      digitalWrite(buzzer_pin, HIGH);
      calEnter(CAL_FINISH_BEEP1_ON);
      break;

    case CAL_FINISH_BEEP1_ON:
      if (elapsed >= 100) { digitalWrite(buzzer_pin, LOW);  calEnter(CAL_FINISH_BEEP1_OFF); }
      break;
    case CAL_FINISH_BEEP1_OFF:
      if (elapsed >= 100) { digitalWrite(buzzer_pin, HIGH); calEnter(CAL_FINISH_BEEP2_ON); }
      break;
    case CAL_FINISH_BEEP2_ON:
      if (elapsed >= 100) { digitalWrite(buzzer_pin, LOW);  calEnter(CAL_FINISH_BEEP2_OFF); }
      break;
    case CAL_FINISH_BEEP2_OFF:
      if (elapsed >= 100) {
        Serial.println(F("[KALIBRACJA] Zakonczona."));
        g_calState = CAL_IDLE;
      }
      break;

    default:
      g_calState = CAL_IDLE;
      break;
  }
}

//---------------- GENERYCZNA FUNKCJA DREF (do przyszlego uzycia np. w TRIM) ----------------
// Buduje i wysyla pakiet DREF (ustawienie zapisywalnego datarefa w X-Plane).
// Format potwierdzony na prawdziwym sprzecie: 4 bajty "DREF" + 1 bajt
// wypelnienia (0x00) + 4 bajty float32 (wartosc) + 500 bajtow sciezki
// datarefa (zero-padded), razem 509 bajtow. X-Plane NIE wysyla zadnego
// potwierdzenia odbioru tego pakietu. Dla datarefow tablicowych indeks
// podaje sie w nawiasach kwadratowych wewnatrz sciezki, np.
// "sim/aircraft/view/acf_ICAO[0]". Wartosc jest zawsze typu float (rzutuj
// wartosci calkowite przed wyslaniem).
void sendDataref(const char* drefPath, float value)
{
  byte packet[DREF_PACKET_SIZE];
  memset(packet, 0, sizeof(packet));
  packet[0] = 'D'; packet[1] = 'R'; packet[2] = 'E'; packet[3] = 'F'; packet[4] = 0x00;
  memcpy(&packet[5], &value, 4);

  size_t pathLen = strlen(drefPath);
  if (pathLen > 500) pathLen = 500; //zabezpieczenie przed przepelnieniem bufora
  memcpy(&packet[9], drefPath, pathLen);
  //pozostale bajty sciezki sa juz wyzerowane przez memset powyzej

  IPAddress destIp = Udp.remoteIP();
  unsigned int destPort = Udp.remotePort() - 1;
  Udp.beginPacket(destIp, destPort);
  Udp.write(packet, DREF_PACKET_SIZE);
  Udp.endPacket();

  Serial.print(F("[DREF] Wyslano: "));
  Serial.print(drefPath);
  Serial.print(F(" = "));
  Serial.println(value, 4);
}

/*
  ====================TRIM - PRZYCISKI NA WOLANCIE (odlozone na pozniej)====================
  Ponizej szkielet logiki TRIM z oryginalnej wersji, przerobiony pod nowa,
  generyczna funkcje sendDataref(drefPath, value). Zakomentowane w calosci -
  do odkomentowania i podpiecia w przyszlosci, gdy bedzie znana docelowa
  sciezka datarefa trymu w uzywanym samolocie (rozne samoloty/addony czesto
  maja wlasne, niestandardowe datarefy trymu zamiast ogolnego
  sim/flightmodel/controls/...).

  if (digitalRead(TRIMbuttonup) == HIGH) {
    if (trim_ratio >= -1 && trim_ratio <= 1) {
      trim_ratio += trim_gain / frequency;
    }
  }
  if (digitalRead(TRIMbuttondown) == HIGH) {
    if (trim_ratio >= -1 && trim_ratio <= 1) {
      trim_ratio -= trim_gain / frequency;
    }
  }
  trim_ratio = constrain(trim_ratio, -1, 1);

  // sendDataref("sim/flightmodel/controls/elv_trim", trim_ratio);
*/

void loop() {
  feedWatchdog();
  checkMagnetPresence();
  serviceAlarmBuzzer();

  //edge-detect przycisku kalibracji, zeby nie probowac uruchamiac kalibracji
  //ponownie w kazdej iteracji petli, dopoki jest trzymany
  static int lastCalButtonState = HIGH;
  int calButtonState = digitalRead(przycisk_kalibracji);
  if (calButtonState == LOW && lastCalButtonState == HIGH && !calibrationInProgress()) {
    startCalibration();
  }
  lastCalButtonState = calButtonState;

  if (calibrationInProgress()) {
    updateCalibration();
    return; //na czas kalibracji IGNORUJEMY komunikacje z X-Plane
  }

  int packetSize = Udp.parsePacket();
  if (packetSize) {
    handleIncomingPacket(packetSize);
  } else {
    handleNoPacket();
  }
}
