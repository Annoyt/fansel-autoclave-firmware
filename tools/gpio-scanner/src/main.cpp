/*
 * TM1650 KEY READER (непрерывный). CLK=GPIO5, DIO=GPIO4.
 * Печатает код кнопки в Serial при каждом изменении + показывает на индикаторе.
 * Жми кнопки ПО ОДНОЙ — сопоставим код <-> кнопка.
 */
#include <Arduino.h>

static const int CLK = 5, DIO = 4;
static const uint8_t FONT[10] = {0x3F,0x06,0x5B,0x4F,0x66,0x6D,0x7D,0x07,0x7F,0x6F};
static const uint8_t DIG[3] = {0x68,0x6A,0x6C};

static inline void ud(){ delayMicroseconds(5); }
static inline void clkH(){ pinMode(CLK,OUTPUT); digitalWrite(CLK,HIGH); }
static inline void clkL(){ pinMode(CLK,OUTPUT); digitalWrite(CLK,LOW ); }
static inline void dioH(){ pinMode(DIO,OUTPUT); digitalWrite(DIO,HIGH); }
static inline void dioL(){ pinMode(DIO,OUTPUT); digitalWrite(DIO,LOW ); }
static inline void dioIn(){ pinMode(DIO, INPUT_PULLUP); }
static inline int  dioRd(){ return digitalRead(DIO); }

static void stt(){ dioH(); clkH(); ud(); dioL(); ud(); clkL(); ud(); }
static void stp(){ clkL(); dioL(); ud(); clkH(); ud(); dioH(); ud(); }
static bool wr(uint8_t b){
  for (int i=0;i<8;i++){ clkL(); if(b&0x80) dioH(); else dioL(); b<<=1; ud(); clkH(); ud(); }
  clkL(); dioIn(); ud(); clkH(); ud(); bool a=(dioRd()==0); clkL(); ud(); return a;
}
static uint8_t rd(){
  uint8_t b=0; dioIn();
  for (int i=0;i<8;i++){ clkL(); ud(); clkH(); ud(); b=(b<<1)|(dioRd()&1); }
  clkL(); dioH(); ud(); clkH(); ud(); clkL(); ud(); return b;
}
static void tmCtrl(uint8_t c){ stt(); wr(0x48); wr(c); stp(); }
static void tmW(uint8_t a,uint8_t v){ stt(); wr(a); wr(v); stp(); }
static uint8_t tmKey(){ stt(); wr(0x49); uint8_t k=rd(); stp(); return k; }
static void showNum(int n){ if(n<0)n=0; if(n>999)n=999; tmW(DIG[0],FONT[(n/100)%10]); tmW(DIG[1],FONT[(n/10)%10]); tmW(DIG[2],FONT[n%10]); }

void setup(){
  Serial.begin(115200); delay(300);
  Serial.println(F("\n=== TM1650 KEY READER (CLK5/DIO4). Жми кнопки по одной ==="));
  pinMode(12, INPUT);
  dioH(); clkH(); delay(2);
  tmCtrl(0x01);
  uint8_t idle = tmKey();
  Serial.print(F("idle (без нажатия) = ")); Serial.print(idle); Serial.print(F(" (0x")); Serial.print(idle,HEX); Serial.println(F(")"));
  showNum(idle);
}

void loop(){
  // фильтр стабильности: код выводим только если держится >=5 чтений подряд (~200мс)
  static uint8_t reported = 0xEE;
  static uint8_t cand = 0xEE;
  static int cnt = 0;
  uint8_t k = tmKey();
  if (k == cand) cnt++; else { cand = k; cnt = 1; }
  if (cnt == 5 && cand != reported){
    Serial.print(F("STABLE KEY = ")); Serial.print(cand);
    Serial.print(F(" (0x")); Serial.print(cand, HEX); Serial.println(F(")"));
    showNum(cand);
    reported = cand;
  }
  delay(40);
}
