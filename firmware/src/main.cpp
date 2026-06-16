/*
 * FANSEL автоклав — ЭТАП 4: метка программы на индикаторе, ускорение кнопок,
 * гистерезис + анти-дребезг реле, миграция настроек (без сброса при обновлениях).
 * Железо: реле=GPIO12, датчик=A0, TM1650 CLK=GPIO5/DIO=GPIO4.
 * Кнопки(0x49): menu=0x27 down=0x5F start=0x57 up=0x77.
 */
#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <ESP8266WebServer.h>
#include <ESP8266HTTPUpdateServer.h>
#include <ESP8266mDNS.h>
#include <ArduinoOTA.h>
#include <WiFiManager.h>
#include <math.h>

#define FW_VERSION "4.1-stage5"
static const int PIN_RELAY=12; static const bool RELAY_ACTIVE_HIGH=true;
static const int CLK=5, DIO=4;
static const uint8_t K_MENU=0x27,K_DOWN=0x5F,K_START=0x57,K_UP=0x77;
static const uint8_t LED_HEAT=0x01,LED_COOL=0x02,LED_MIN=0x04,LED_STER=0x20,LED_DEG=0x40;
static const uint8_t FONT[10]={0x3F,0x06,0x5B,0x4F,0x66,0x6D,0x7D,0x07,0x7F,0x6F};
static const uint8_t SEG_E=0x79,SEG_N=0x54,SEG_D=0x5E,SEG_DASH=0x40,SEG_BLANK=0x00,SEG_P=0x73;
static const uint8_t DIG[3]={0x68,0x6A,0x6C};

#define MAXST 4
#define NPRESET 6
struct Stage { int16_t temp; int16_t minutes; };
struct Preset { char name[16]; uint8_t nStages; Stage st[MAXST]; int16_t cool; bool used; };
struct Settings {                       // ПРЕФИКС до preset[] менять нельзя (миграция)
  uint32_t magic; int sterilTemp,sterilMin,coolTemp;
  int adc1; float t1; int adc2; float t2; bool calibrated; char name[24];
  Preset preset[NPRESET];
  // --- хвост (добавляется без сброса префикса) ---
  uint32_t tail; int16_t hystX10; uint8_t reserved[24];
};
Settings cfg;
static const uint32_t HEAD_MAGIC=0xFA5E1003;   // не менять — иначе сброс
static const uint32_t TAIL_MAGIC=0xC0DE0001;

void setPreset(int i,const char*nm,int cool,int n,int t0,int m0,int t1,int m1){
  Preset&p=cfg.preset[i]; memset(&p,0,sizeof(p)); strncpy(p.name,nm,15); p.used=true; p.cool=cool; p.nStages=n;
  p.st[0]={(int16_t)t0,(int16_t)m0}; if(n>1)p.st[1]={(int16_t)t1,(int16_t)m1};
}
void cfgDefaults(){
  memset(&cfg,0,sizeof(cfg)); cfg.magic=HEAD_MAGIC; cfg.tail=TAIL_MAGIC; cfg.hystX10=15;
  cfg.sterilTemp=100; cfg.sterilMin=30; cfg.coolTemp=40;
  cfg.adc1=723; cfg.t1=27.0; cfg.adc2=300; cfg.t2=100.0; cfg.calibrated=false; strcpy(cfg.name,"fansel");
  setPreset(0,"Yogurt",0,1,40,480,0,0); setPreset(1,"Moloko",40,1,72,2,0,0);
  setPreset(2,"Myaso",40,1,115,60,0,0); setPreset(3,"Steril",40,1,120,30,0,0);
  setPreset(4,"Banki+",40,2,70,10,120,30); setPreset(5,"Svoy",40,1,60,30,0,0);
}
void cfgSave(){ EEPROM.put(0,cfg); EEPROM.commit(); }
void cfgLoad(){ EEPROM.begin(1024); EEPROM.get(0,cfg);
  if(cfg.magic!=HEAD_MAGIC){ cfgDefaults(); cfgSave(); }
  else if(cfg.tail!=TAIL_MAGIC){ // префикс (калибровка/пресеты/имя) сохраняем, новые поля инициализируем
    cfg.tail=TAIL_MAGIC; cfg.hystX10=15; memset(cfg.reserved,0,sizeof(cfg.reserved)); cfgSave(); }
  cfg.name[23]=0; if(cfg.name[0]==0)strcpy(cfg.name,"fansel");
  if(cfg.hystX10<5||cfg.hystX10>50)cfg.hystX10=15;
}

// ---------- TM1650 ----------
static inline void ud(){delayMicroseconds(5);}
static inline void clkH(){pinMode(CLK,OUTPUT);digitalWrite(CLK,HIGH);} static inline void clkL(){pinMode(CLK,OUTPUT);digitalWrite(CLK,LOW);}
static inline void dioH(){pinMode(DIO,OUTPUT);digitalWrite(DIO,HIGH);} static inline void dioL(){pinMode(DIO,OUTPUT);digitalWrite(DIO,LOW);}
static inline void dioIn(){pinMode(DIO,INPUT_PULLUP);} static inline int dioRd(){return digitalRead(DIO);}
static void tStart(){dioH();clkH();ud();dioL();ud();clkL();ud();}
static void tStop(){clkL();dioL();ud();clkH();ud();dioH();ud();}
static void tWrite(uint8_t b){for(int i=0;i<8;i++){clkL();if(b&0x80)dioH();else dioL();b<<=1;ud();clkH();ud();}clkL();dioIn();ud();clkH();ud();(void)dioRd();clkL();ud();}
static uint8_t tRead(){uint8_t b=0;dioIn();for(int i=0;i<8;i++){clkL();ud();clkH();ud();b=(b<<1)|(dioRd()&1);}clkL();dioH();ud();clkH();ud();clkL();ud();return b;}
static void tCtrl(uint8_t c){tStart();tWrite(0x48);tWrite(c);tStop();}
static void tReg(uint8_t a,uint8_t v){tStart();tWrite(a);tWrite(v);tStop();}
static uint8_t tKeyRaw(){tStart();tWrite(0x49);uint8_t k=tRead();tStop();return k;}
void setLeds(uint8_t b){tReg(0x6E,b);}
void showSeg(uint8_t a,uint8_t b,uint8_t c){tReg(DIG[0],a);tReg(DIG[1],b);tReg(DIG[2],c);}
void showInt(int n){if(n>999)n=999;if(n<0)n=0;uint8_t d0,d1,d2;
  if(n<10){d0=SEG_BLANK;d1=SEG_BLANK;d2=FONT[n];}else if(n<100){d0=SEG_BLANK;d1=FONT[(n/10)%10];d2=FONT[n%10];}
  else{d0=FONT[(n/100)%10];d1=FONT[(n/10)%10];d2=FONT[n%10];}showSeg(d0,d1,d2);}
void showEnd(){showSeg(SEG_E,SEG_N,SEG_D);} void showErr(){showSeg(SEG_E,0x50,0x50);}

// ---------- датчик / реле ----------
int readADC(){long s=0;for(int i=0;i<8;i++){s+=analogRead(A0);delay(2);}return (int)(s/8);}
float adcToTemp(int adc){if(cfg.adc2==cfg.adc1)return cfg.t1;return cfg.t1+(float)(adc-cfg.adc1)*(cfg.t2-cfg.t1)/(float)(cfg.adc2-cfg.adc1);}
int curAdc=0; float curTemp=0; bool sensorFault(){return(curAdc<5||curAdc>1019);}
const float HARD_MAX_C=128.0; bool relayOn=false; String faultMsg="";
unsigned long lastRelayMs=0; const unsigned long MIN_DWELL=5000; // анти-дребезг: не включать чаще, чем раз в 5с
void relayWrite(bool on){relayOn=on;digitalWrite(PIN_RELAY,(on==RELAY_ACTIVE_HIGH)?HIGH:LOW);}
void applyHeat(bool want){
  if(want==relayOn)return;
  if(!want){ relayWrite(false); lastRelayMs=millis(); return; }   // выключение — всегда сразу
  if(millis()-lastRelayMs<MIN_DWELL)return;                       // включение — не чаще MIN_DWELL
  relayWrite(true); lastRelayMs=millis();
}

// ---------- автомат ----------
enum St{IDLE,MENU_T,MENU_M,MENU_C,RUN,ST_END}; St state=IDLE,menuReturn=IDLE; bool menuActive=false;
unsigned long menuInputMs=0; bool heatReq=false;
Stage runSt[MAXST]; int runN=0,runCool=0,runIdx=0,runPreset=0; bool runHold=false,runCooling=false; unsigned long holdEnd=0,runStartMs=0; String runName="";

void startProgram(const Stage*s,int n,int cool,const char*nm,int pnum){
  if(sensorFault()||curTemp>=HARD_MAX_C)return;
  runN=n>MAXST?MAXST:n; for(int i=0;i<runN;i++)runSt[i]=s[i];
  runCool=cool; runIdx=0; runHold=false; runCooling=false; runName=nm; runPreset=pnum; runStartMs=millis(); faultMsg=""; state=RUN;
}
void startSimple(){Stage s={(int16_t)cfg.sterilTemp,(int16_t)cfg.sterilMin};startProgram(&s,1,cfg.coolTemp,"Steril",0);}
void startPreset(int i){if(i<0||i>=NPRESET||!cfg.preset[i].used)return;Preset&p=cfg.preset[i];startProgram(p.st,p.nStages,p.cool,p.name,i+1);}
void stopCycle(){state=IDLE;heatReq=false;applyHeat(false);}

void enterMenu(){menuReturn=(state==RUN)?RUN:IDLE;menuActive=true;state=MENU_T;menuInputMs=millis();}
void exitMenu(){cfgSave();menuActive=false;state=menuReturn;}
void adjust(uint8_t key,int step){int d=(key==K_UP)?step:-step;
  if(state==MENU_T)cfg.sterilTemp=constrain(cfg.sterilTemp+d,30,125);
  else if(state==MENU_M)cfg.sterilMin=constrain(cfg.sterilMin+d,1,999);
  else if(state==MENU_C)cfg.coolTemp=constrain(cfg.coolTemp+d,30,60);}

void onKeyDown(uint8_t k){
  if(state==ST_END){state=IDLE;faultMsg="";return;}
  switch(state){
    case IDLE: if(k==K_MENU)enterMenu(); else if(k==K_START)startSimple(); break;
    case MENU_T: case MENU_M: case MENU_C: menuInputMs=millis();
      if(k==K_MENU){if(state==MENU_T)state=MENU_M;else if(state==MENU_M)state=MENU_C;else exitMenu();}
      else if(k==K_START)exitMenu();
      else if(k==K_UP||k==K_DOWN)adjust(k,1);
      break;
    case RUN: if(k==K_START)stopCycle(); else if(k==K_MENU)enterMenu(); break;
    default: break;
  }
}

void runTick(){
  if(sensorFault()){heatReq=false;relayWrite(false);faultMsg="датчик (обрыв/КЗ)";if(state==RUN)state=IDLE;return;}
  if(curTemp>=HARD_MAX_C){heatReq=false;relayWrite(false);faultMsg="перегрев";if(state==RUN)state=IDLE;return;}
  if(menuActive&&state>=MENU_T&&state<=MENU_C&&millis()-menuInputMs>10000)exitMenu();
  if(state==RUN){
    float hy=cfg.hystX10/10.0;
    if(!runCooling){
      Stage&s=runSt[runIdx];
      if(!runHold){ heatReq=true; if(curTemp>=s.temp){runHold=true; holdEnd=millis()+(unsigned long)s.minutes*60000UL;} }
      else { if(curTemp<s.temp-hy)heatReq=true; else if(curTemp>s.temp+hy)heatReq=false;
        if((long)(holdEnd-millis())<=0){ runIdx++; if(runIdx>=runN){runCooling=true;heatReq=false;} else runHold=false; } }
    } else { heatReq=false; if(runCool<=0||curTemp<=runCool)state=ST_END; }
  } else heatReq=false;
  applyHeat(heatReq);
}
bool blinkOn(){return((millis()/500)&1);}
int holdRemainMin(){long ms=(long)(holdEnd-millis());if(ms<0)ms=0;return (int)ceil(ms/60000.0);}

void updateDisplay(){
  if(faultMsg.length()){showErr();setLeds(0);return;}
  uint8_t leds=0;
  switch(state){
    case IDLE: showInt((int)lround(curTemp)); leds=LED_DEG; break;
    case MENU_T: showInt(cfg.sterilTemp); leds=LED_HEAT|LED_DEG; break;
    case MENU_M: showInt(cfg.sterilMin);  leds=LED_STER|LED_MIN; break;
    case MENU_C: showInt(cfg.coolTemp);   leds=LED_COOL|LED_DEG; break;
    case ST_END: showEnd(); leds=0; break;
    case RUN:{
      // P1..P6: стабильно первые 3с после старта, затем ~1.2с каждые 4с
      bool label = (runPreset>0) && ( (millis()-runStartMs<3000) || ((millis()%4000)<1200) );
      if(runCooling) leds=LED_DEG|(blinkOn()?LED_COOL:0);
      else if(!runHold) leds=LED_DEG|(blinkOn()?LED_HEAT:0);
      else leds=LED_MIN|(blinkOn()?LED_STER:0);
      if(label) showSeg(SEG_BLANK,SEG_P,FONT[runPreset%10]);
      else if(runCooling||!runHold) showInt((int)lround(curTemp));
      else showInt(holdRemainMin());
    } break;
  }
  setLeds(leds);
}

// ---------- веб ----------
ESP8266WebServer server(80); ESP8266HTTPUpdateServer httpUpdater;
const char PAGE[] PROGMEM = R"HTML(
<!DOCTYPE html><html lang=ru><head><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1">
<title>FANSEL</title><style>
body{font-family:system-ui,Arial;margin:0;background:#0f1525;color:#e6edf6}
header{background:#16325c;padding:13px 16px;font-size:19px;font-weight:700}
.tabs{display:flex;flex-wrap:wrap;background:#13284a}.tabs button{flex:1 1 30%;min-width:0;background:none;border:0;color:#cfe0ff;padding:11px 4px;font-size:13px;cursor:pointer}
.tabs button.act{background:#1d4a87;color:#fff;font-weight:700}.card{background:#16203a;margin:12px;padding:16px;border-radius:12px}
.big{font-size:44px;font-weight:800;text-align:center}.stt{text-align:center;font-size:17px;color:#9fd0ff}
.row{display:flex;justify-content:space-between;align-items:center;padding:6px 0;border-bottom:1px solid #243a63}
button.b{background:#1d6fe0;border:0;color:#fff;padding:11px 14px;border-radius:10px;font-size:14px;cursor:pointer;margin:3px 2px}
button.danger{background:#c0392b}button.ok{background:#1e9e5a}button.grey{background:#3a4258;color:#8a93a6;cursor:not-allowed}
input{background:#0e1830;border:1px solid #2a4a7a;color:#fff;padding:8px;border-radius:8px;width:74px;font-size:14px}
input.nm{width:130px;max-width:60%}
.srow{display:flex;align-items:center;gap:6px;padding:5px 0;border-bottom:1px solid #243a63;flex-wrap:wrap}.ti{width:58px}.lbl{min-width:46px;color:#9fb3d4;font-size:13px}
.row span:last-child{text-align:right}*{box-sizing:border-box}
section{display:none}section.act{display:block}small{color:#9fb3d4}.warn{color:#ff8a8a;font-weight:700}.led{color:#5bd68a}h3{margin:8px 0 6px}
</style></head><body>
<header>🔧 <span id=dn>FANSEL</span> <small id=ver></small></header>
<div class=tabs>
 <button class=act onclick="tab(0,this)">Статус</button><button onclick="tab(1,this)">Программы</button>
 <button onclick="tab(2,this)">Пульт</button>
 <button onclick="tab(3,this)">Инструкция</button><button onclick="tab(4,this)">Система</button>
</div>
<section class=act><div class=card>
 <div class=big><span id=temp>--</span>°C</div><div class=stt id=state>—</div>
 <div class=row><span>Нагрев (реле)</span><b id=relay>—</b></div>
 <div class=row><span>Программа</span><b id=prog>—</b></div>
 <div class=row><span>Авария</span><b id=fault class=led>нет</b></div>
 <button id=stopBtn class="b grey" style="width:100%;margin-top:8px" disabled onclick="post('/api/stop')">СТОП</button>
</div></section>
<section><div class=card><h3>Программы (пресеты)</h3>
 <small>Кривая: этапы «темп + выдержка», затем охлаждение. Прогрев банок: 70°/10мин → 120°/30мин.</small><div id=plist></div></div></section>
<section><div class=card><h3>Пульт (простой режим)</h3>
 <div class=row><span>t стерилизации °C</span><input id=st type=number></div>
 <div class=row><span>Время, мин</span><input id=sm type=number></div>
 <div class=row><span>t охлаждения °C</span><input id=ct type=number></div>
 <button class="b ok" onclick="saveSet()">Сохранить</button>
 <button class="b ok" onclick="post('/api/start')">СТАРТ</button></div></section>
<section><div class=card id=manual><h3>Инструкция</h3>…</div></section>
<section><div class=card><h3>Система</h3>
 <div class=row><span>Имя</span><input id=nm class=nm><button class=b onclick="setName()">Задать</button></div>
 <small><b id=mdns>fansel</b>.local</small>
 <h3>Гистерезис (общий)</h3>
 <div class=row><span>Гистерезис °C (0.5–5)</span><input id=hy type=number step=0.1><button class=b onclick="saveHy()">OK</button></div>
 <small>Применяется ко всем режимам: реле включается ниже уставки на эту величину и выключается выше — чтобы не щёлкать часто (плюс пауза 5с между включениями).</small>
 <h3>Калибровка датчика</h3>
 <small>A0=<b id=cadc>—</b>. Введи фактическую T и нажми точку.</small>
 <div class=row><span>Точка 1</span><input id=cp1 type=number value=27><button class=b onclick="cal(1)">Зафикс.</button></div>
 <div class=row><span>Точка 2 (кипяток)</span><input id=cp2 type=number value=100><button class=b onclick="cal(2)">Зафикс.</button></div>
 <div class=row><span>В памяти</span><b id=calinfo>—</b></div>
 <h3>Обслуживание</h3>
 <button class=b onclick="location.href='/update'">Обновить прошивку (OTA)</button><br>
 <button class="b danger" onclick="if(confirm('Сбросить WiFi?'))post('/api/wifireset')">Сбросить WiFi</button>
 <button class="b danger" onclick="if(confirm('Сброс настроек?'))post('/api/factory')">Сброс</button>
 <button class=b onclick="if(confirm('Перезагрузить?'))post('/api/reboot')">Reboot</button>
 <div class=row><span>IP</span><b id=ip>—</b></div><div class=row><span>Версия</span><b id=ver2>—</b></div></div></section>
<script>
function tab(i,b){document.querySelectorAll('section').forEach((s,k)=>s.classList.toggle('act',k==i));
 document.querySelectorAll('.tabs button').forEach(x=>x.classList.remove('act'));b.classList.add('act');if(i==1)loadP();if(i==3)loadMan();}
function post(u){fetch(u,{method:'POST'}).then(()=>setTimeout(upd,300));}
function upd(){fetch('/api/status').then(r=>r.json()).then(s=>{temp.textContent=s.temp.toFixed(1);state.textContent=s.state;
 relay.textContent=s.relay?'ВКЛ':'выкл';relay.className=s.relay?'led':'';prog.textContent=s.prog;fault.textContent=s.fault||'нет';
 fault.className=s.fault?'warn':'led';calinfo.textContent=s.calinfo;cadc.textContent=s.adc;ip.textContent=s.ip;
 ver.textContent='v'+s.ver;ver2.textContent=s.ver;dn.textContent=s.name;mdns.textContent=s.name;
 stopBtn.disabled=!s.active;stopBtn.className=s.active?'b danger':'b grey';
 if(document.activeElement!=st){st.value=s.st;sm.value=s.sm;ct.value=s.ct;}
 if(document.activeElement!=hy){hy.value=(s.hy/10).toFixed(1);}if(!nm.value)nm.value=s.name;});}
function saveSet(){fetch('/api/set?st='+st.value+'&sm='+sm.value+'&ct='+ct.value,{method:'POST'}).then(upd);}
function saveHy(){fetch('/api/set?hy='+Math.round(hy.value*10),{method:'POST'}).then(upd);}
function cal(n){let v=(n==1?cp1:cp2).value;fetch('/api/cal?p='+n+'&t='+v,{method:'POST'}).then(upd);}
function setName(){if(confirm('Сменить имя и перезагрузить?'))fetch('/api/name?n='+encodeURIComponent(nm.value),{method:'POST'});}
function loadMan(){fetch('/manual').then(r=>r.text()).then(t=>manual.innerHTML='<h3>Инструкция</h3>'+t);}
function loadP(){fetch('/api/presets').then(r=>r.json()).then(ps=>{let h='';ps.forEach((p,i)=>{
 h+='<div class=card style="background:#101a30"><div class=row><b>P'+(i+1)+'.</b> <input class=nm id="pn'+i+'" value="'+p.name+'"></div>';
 for(let j=0;j<4;j++){let s=p.stages[j]||{t:0,m:0};
  h+='<div class=srow><span class=lbl>этап '+(j+1)+'</span><input class=ti id="pt'+i+'_'+j+'" type=number value="'+s.t+'">°C<input class=ti id="pm'+i+'_'+j+'" type=number value="'+s.m+'">мин</div>';}
 h+='<div class=row><span>охлаждение до</span><input id="pc'+i+'" type=number value="'+p.cool+'"> °C</div>';
 h+='<button class="b ok" onclick="saveP('+i+')">Сохранить</button> <button class="b" onclick="startP('+i+')">▶ СТАРТ</button>';
 h+='<small> (0 в темпе = этап выкл; 0 в охл = без охлаждения)</small></div>';});plist.innerHTML=h;});}
function saveP(i){let q='/api/savepreset?i='+i+'&name='+encodeURIComponent(document.getElementById('pn'+i).value)+'&cool='+document.getElementById('pc'+i).value;
 for(let j=0;j<4;j++){q+='&t'+j+'='+document.getElementById('pt'+i+'_'+j).value+'&m'+j+'='+document.getElementById('pm'+i+'_'+j).value;}
 fetch(q,{method:'POST'}).then(()=>{alert('Сохранено');loadP();});}
function startP(i){if(confirm('Запустить? На реальном питании включит ТЭН!'))fetch('/api/startpreset?i='+i,{method:'POST'}).then(()=>{tab(0,document.querySelectorAll('.tabs button')[0]);upd();});}
setInterval(upd,1200);upd();
</script></body></html>
)HTML";
const char MANUAL[] PROGMEM = R"HTML(
<p><b>Назначение.</b> Блок управления автоклавом FANSEL: нагрев и поддержание температуры нужное время для стерилизации.</p>
<h3>Пульт</h3><p><b>Меню</b>: 1 — t стерилизации (LED «Нагрев»,30–125°C), 2 — время (LED «Стерилизация»,«мин»,1–999), 3 — t охлаждения (LED «Охлаждение»,30–60). 4 — выход (или 10с/«Старт»). «Вверх»/«Вниз» — значение (удержание ускоряет).<br><b>Старт</b> — простой цикл: нагрев→выдержка→охлаждение→End.</p>
<h3>Программы (веб)</h3><p>Пресеты с кривой: до 4 этапов «температура + время», затем охлаждение. Во время работы на индикаторе мигает метка <b>P1…P6</b> и температура/таймер. Примеры: Йогурт 40°/8ч; Молоко 72°/2мин; Мясо 115°/60мин; Стерилизация 120°/30мин; «Банки+прогрев» 70°/10мин→120°/30мин.</p>
<h3>Гистерезис</h3><p>Реле включается, когда T ниже уставки на величину гистерезиса, и выключается выше — чтобы не щёлкать часто. Плюс минимальная пауза 5с между включениями.</p>
<h3>Безопасность</h3><p>Жидкость должна покрывать ТЭН. Не оставлять без присмотра. Перегрев/неисправность датчика отключают нагрев.</p>
)HTML";

String progStr(){ if(state!=RUN)return "—"; String ph=runCooling?"охлаждение":(runHold?"выдержка":"нагрев");
  String lbl=runPreset>0?("P"+String(runPreset)+" "):""; return lbl+runName+" — "+ph+", этап "+String(runIdx+1)+"/"+String(runN); }
const char* stateName(){switch(state){case IDLE:return "ожидание";case MENU_T:return "меню: t стер.";case MENU_M:return "меню: время";
  case MENU_C:return "меню: t охл.";case RUN:return runHold?"выдержка":(runCooling?"охлаждение":"нагрев");case ST_END:return "готово (End)";}return "";}
String statusJson(){String s="{";
  bool active=(state==RUN)||relayOn||faultMsg.length()>0;
  s+="\"temp\":"+String(curTemp,1)+",\"adc\":"+String(curAdc)+",\"relay\":"+String(relayOn?1:0)+",\"active\":"+String(active?1:0)+",";
  s+="\"state\":\""+String(stateName())+"\",\"prog\":\""+progStr()+"\",\"fault\":\""+faultMsg+"\",";
  s+="\"calinfo\":\""+String(cfg.adc1)+"->"+String(cfg.t1,0)+", "+String(cfg.adc2)+"->"+String(cfg.t2,0)+"\",";
  s+="\"st\":"+String(cfg.sterilTemp)+",\"sm\":"+String(cfg.sterilMin)+",\"ct\":"+String(cfg.coolTemp)+",\"hy\":"+String(cfg.hystX10)+",";
  s+="\"name\":\""+String(cfg.name)+"\",\"ip\":\""+WiFi.localIP().toString()+"\",\"ver\":\""+String(FW_VERSION)+"\"}";return s;}
String presetsJson(){String s="[";for(int i=0;i<NPRESET;i++){Preset&p=cfg.preset[i];if(i)s+=",";
  s+="{\"name\":\""+String(p.name)+"\",\"cool\":"+String(p.cool)+",\"stages\":[";
  for(int j=0;j<MAXST;j++){if(j)s+=",";s+="{\"t\":"+String(p.st[j].temp)+",\"m\":"+String(p.st[j].minutes)+"}";}s+="]}";}s+="]";return s;}

void webSetup(){
  server.on("/",[](){server.send_P(200,"text/html",PAGE);});
  server.on("/manual",[](){server.send_P(200,"text/html",MANUAL);});
  server.on("/api/status",[](){server.send(200,"application/json",statusJson());});
  server.on("/api/presets",[](){server.send(200,"application/json",presetsJson());});
  server.on("/api/start",[](){startSimple();server.send(200,"text/plain","ok");});
  server.on("/api/startpreset",[](){startPreset(server.arg("i").toInt());server.send(200,"text/plain","ok");});
  server.on("/api/stop",[](){stopCycle();faultMsg="";server.send(200,"text/plain","ok");});
  server.on("/api/savepreset",[](){int i=server.arg("i").toInt();
    if(i>=0&&i<NPRESET){Preset&p=cfg.preset[i];memset(&p,0,sizeof(p));p.used=true;
      String nm=server.arg("name");nm.trim();if(nm.length()==0)nm="P"+String(i+1);nm.toCharArray(p.name,16);
      p.cool=constrain((int)server.arg("cool").toInt(),0,99);int n=0;
      for(int j=0;j<MAXST;j++){int t=server.arg("t"+String(j)).toInt();int m=server.arg("m"+String(j)).toInt();
        if(t>0&&m>0){p.st[n].temp=constrain(t,20,125);p.st[n].minutes=constrain(m,1,999);n++;}}
      p.nStages=n<1?1:n;if(n<1)p.st[0]={60,30};cfgSave();}
    server.send(200,"text/plain","ok");});
  server.on("/api/set",[](){if(server.hasArg("st"))cfg.sterilTemp=constrain(server.arg("st").toInt(),30,125);
    if(server.hasArg("sm"))cfg.sterilMin=constrain(server.arg("sm").toInt(),1,999);
    if(server.hasArg("ct"))cfg.coolTemp=constrain(server.arg("ct").toInt(),30,60);
    if(server.hasArg("hy"))cfg.hystX10=constrain(server.arg("hy").toInt(),5,50);cfgSave();server.send(200,"text/plain","ok");});
  server.on("/api/cal",[](){int p=server.arg("p").toInt();float t=server.arg("t").toFloat();
    if(p==1){cfg.adc1=curAdc;cfg.t1=t;}if(p==2){cfg.adc2=curAdc;cfg.t2=t;}if(cfg.adc1!=cfg.adc2)cfg.calibrated=true;cfgSave();server.send(200,"text/plain","ok");});
  server.on("/api/name",[](){String n=server.arg("n");n.trim();if(n.length()>0&&n.length()<23){n.toCharArray(cfg.name,24);cfgSave();}server.send(200,"text/plain","ok");delay(200);ESP.restart();});
  server.on("/api/wifireset",[](){server.send(200,"text/plain","ok");delay(200);WiFiManager wm;wm.resetSettings();ESP.restart();});
  server.on("/api/factory",[](){cfgDefaults();cfgSave();server.send(200,"text/plain","ok");});
  server.on("/api/reboot",[](){server.send(200,"text/plain","ok");delay(200);ESP.restart();});
  httpUpdater.setup(&server,"/update"); server.begin();
}

// ---------- кнопки с ускорением ----------
uint8_t getKey(){ static uint8_t cand=0,cnt=0,stable=0; uint8_t k=tKeyRaw();
  if(k!=K_MENU&&k!=K_DOWN&&k!=K_START&&k!=K_UP)k=0;
  if(k==cand){if(cnt<5)cnt++;}else{cand=k;cnt=1;} if(cnt>=3)stable=cand; return stable; }

uint8_t prevKey=0; unsigned long keyDownMs=0,nextRepeat=0;
void handleKeys(){
  uint8_t key=getKey(); unsigned long now=millis();
  if(key!=prevKey){ if(key)onKeyDown(key); prevKey=key; keyDownMs=now; nextRepeat=now+450; }
  else if(key && (key==K_UP||key==K_DOWN) && state>=MENU_T && state<=MENU_C && now>=nextRepeat){
    unsigned long held=now-keyDownMs;
    int step = held<2000?1 : held<4000?2 : held<7000?5 : 10;
    int iv   = held<2000?170 : held<4000?110 : 80;
    adjust(key,step); menuInputMs=now; nextRepeat=now+iv;
  }
}

unsigned long tSensor=0,tDisp=0;
void setup(){
  Serial.begin(115200); pinMode(PIN_RELAY,OUTPUT); relayWrite(false); cfgLoad();
  dioH();clkH();delay(2);tCtrl(0x01);showSeg(SEG_BLANK,SEG_BLANK,SEG_DASH);
  WiFi.hostname(cfg.name);
  WiFiManager wm; wm.setConfigPortalTimeout(180); wm.autoConnect("Fansel-Setup");
  ArduinoOTA.setHostname(cfg.name); ArduinoOTA.onStart([](){relayWrite(false);state=IDLE;}); ArduinoOTA.begin();
  MDNS.begin(cfg.name); webSetup(); MDNS.addService("http","tcp",80);
}
void loop(){
  ArduinoOTA.handle(); server.handleClient(); MDNS.update();
  unsigned long now=millis();
  if(now-tSensor>250){tSensor=now;curAdc=readADC();curTemp=adcToTemp(curAdc);runTick();}
  if(now-tDisp>200){tDisp=now;updateDisplay();}
  handleKeys();
}
