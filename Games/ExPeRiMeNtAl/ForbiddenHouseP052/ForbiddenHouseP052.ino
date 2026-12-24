
#include <Arduino.h>
#include <LiquidCrystal.h>
#include <avr/pgmspace.h>
#include <util/atomic.h>
#include <avr/interrupt.h>

#define BAUD 250000UL // Alternatives: 400000UL or 500000UL; match browser.
#define SIZE 12
#define CELL 512
#define MAX_RAYS 48
#define HEADER 118
#define SHORT_HEADER 92
uint16_t compressionProfile=0, compressionSaving=0;
uint8_t portalDepth=0, portalSamples=0, portalRequested=6;
uint16_t primaryProfile=0, portalProfile=0, txProfile=0, minFrameRAM=2048;
uint32_t txStarted=0;
uint16_t peakPrimary=0, peakPortal=0, peakTx=0;
uint16_t portalCost=220; // conservative initial microseconds per ray
const uint8_t fogLUT[256] PROGMEM={0,31,55,75,91,104,115,125,134,141,148,154,159,164,168,172,175,179,182,184,187,189,192,194,196,197,199,201,202,204,205,206,208,209,210,211,212,213,214,215,216,216,217,218,219,219,220,221,221,222,222,223,223,224,225,225,225,226,226,227,227,228,228,228,229,229,229,230,230,230,231,231,231,232,232,232,232,233,233,233,233,234,234,234,234,235,235,235,235,235,236,236,236,236,236,237,237,237,237,237,237,238,238,238,238,238,238,238,239,239,239,239,239,239,239,239,240,240,240,240,240,240,240,240,241,241,241,241,241,241,241,241,241,241,241,242,242,242,242,242,242,242,242,242,242,242,243,243,243,243,243,243,243,243,243,243,243,243,243,243,244,244,244,244,244,244,244,244,244,244,244,244,244,244,244,244,244,245,245,245,245,245,245,245,245,245,245,245,245,245,245,245,245,245,245,245,245,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,246,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247,247};
uint8_t renderOptions=7;
#define MAX_PACKET 600

#define RED 9
#define GREEN 10
#define BLUE 3
#define BUZZER A2
#define IR A3

enum {
  MENU, INTRO, DAY, PLAY,
  CAUGHT, WIN, LOSE, SETTINGS, CREDITS
};

enum {
  PATROL, INVESTIGATE, CHASE, SEARCH
};

LiquidCrystal lcd(12,11,5,4,13,2);

// Four compact floors.
// 0 = empty, 1-4 = walls,
// 7 = interactive door.

const char maps[5][12][13] PROGMEM = {
  {
    "111111111111",
    "100501060001",
    "100001006601",
    "100507000001",
    "100001000061",
    "110111110111",
    "100000000001",
    "105005000001",
    "100510050061",
    "100010000001",
    "100000000001",
    "111111111111"
  },
  {
    "222222222222",
    "200602000002",
    "200002056602",
    "200507000002",
    "200002000062",
    "220222220222",
    "200000000002",
    "205000500002",
    "200502050062",
    "200007000002",
    "200002000002",
    "222222222222"
  },
  {
    "333333333333",
    "300603060003",
    "300003000053",
    "300507005503",
    "300503000003",
    "330333330333",
    "300000000003",
    "305060000053",
    "300003060003",
    "300007000003",
    "306003000003",
    "333333333733"
  },
  {
    "444444444444",
    "400500000004",
    "400000066004",
    "400540040004",
    "400000000054",
    "440444440444",
    "400000000004",
    "406004005004",
    "400507050604",
    "400004000004",
    "400000000064",
    "444444444444"
  },
  {
    "666666666666",
    "600000000006",
    "600000000006",
    "600000000006",
    "600000000006",
    "600000000006",
    "600000000006",
    "600000000006",
    "600000000006",
    "600000000006",
    "600000000006",
    "666666666666"
  }
};

const char courtyard[4][13] PROGMEM={
  "250000000002",
  "200000000602",
  "200050000002",
  "222222222822"
};

struct Door {
  uint8_t floor,x,y,key;
};

const Door doors[] PROGMEM = {
  {0,5,3,0},
  {1,5,3,0},
  {1,5,9,1},
  {2,5,3,0},
  {2,5,9,0},
  {3,5,8,2},
  {2,9,11,0}
};

#define DOORS 7
uint8_t doorState[DOORS];

struct Item {
  uint8_t floor,x,y,type;
};

const Item items[] PROGMEM = {
  {0,3,3,1},
  {2,8,3,2},
  {3,7,8,3},
  {0,8,2,4},
  {1,8,2,4},
  {1,9,2,4},
  {2,3,1,4},
  {2,3,3,4},
  {3,9,8,4},
  {0,7,8,5}, // fuse
  {2,7,8,6}, // crowbar
  {1,3,7,7}, // rope
  {3,3,7,8} // shovel
};

#define ITEMS 13

const uint16_t sineTable[17] PROGMEM = {
  0,401,799,1189,1567,1931,
  2276,2598,2896,3166,3406,
  3612,3784,3920,4017,4076,4096
};



uint8_t packet[MAX_PACKET];
uint8_t rx[10];

uint8_t navQueue[144];
uint8_t navVisited[24];

uint8_t rxPos=0;
uint16_t txPos=0,txLength=0;
uint16_t sequence=0;
uint8_t txCRC[2];
uint8_t framesSinceFull=10;

uint16_t inputErrors=0;
uint16_t inputGaps=0;
uint16_t missedTicks=0;
uint16_t simTicks=0, aiMicros=0;
uint16_t playerStep=0;

uint8_t inputSequence=0;
bool firstInput=true;

uint8_t state=MENU;
uint8_t floorID=2;
uint8_t enemyFloor=1;
uint8_t enemyMode=PATROL;
// Each flight joins the same XY corridor on two consecutive floors.
// Progress is measured in world units, 0..1536, from lower to upper landing.
#define STAIR_RUN 1536
int8_t playerStair=-1, enemyStair=-1;
int8_t playerStairDir=0, enemyStairDir=0;
int16_t playerStairPos=0, enemyStairPos=0;
void stairPoint(uint8_t lower,int16_t progress,int16_t &x,int16_t &y){
  if(lower&1){x=4864-progress;y=4864;}
  else{x=768;y=768+progress;}
}
void stairLanding(uint8_t floor,bool up,int16_t &x,int16_t &y){
  stairPoint(up?floor:floor-1,up?0:STAIR_RUN,x,y);
}


uint8_t dayNumber=1;
uint8_t inventory=0;
uint8_t digProgress=0;
uint8_t selected=0;
uint8_t menuSelection=0;

uint8_t inputMask=0;
uint8_t rays=MAX_RAYS;
uint8_t brightness=150;
uint8_t sensitivity=100;

uint8_t message=0;
uint8_t soundEvent=0;
uint8_t soundSequence=0;

bool connected=false;
bool hidden=false;
bool flashlight=true;
uint8_t stamina=100, battery=100, stones=3, noiseLevel=0;
uint8_t staminaTick=0, batteryTick=0;
bool exhausted=false, sprinting=false;
bool actionPending=false;
bool sceneDirty=true;
bool spritesDirty=true;
bool introImpact=false;
bool hideRisk=false, irStable=false, irRaw=false;
uint8_t qHits=0,qMiss=0;
uint32_t qStart=0,irChanged=0;
bool qAttempt=false,qActive=false;
bool qIR=false, lockActive=false;
uint8_t lockTarget=0, lockPos=0;
uint32_t lockClick=0;
// Gate stage two: interrupt-timed echo, no pulseIn or waiting for echo.
bool sonarActive=false;
uint8_t sonarCM=255, sonarProgress=0, sonarPhase=0;
uint32_t sonarStart=0, sonarPing=0, sonarHold=0;
uint8_t sonarRaw=255, sonarPrev=255, sonarOlder=255, sonarInvalid=0;
uint16_t sonarAccum=0;
volatile uint32_t echoRise=0;
volatile uint16_t echoWidth=0;
volatile uint8_t echoState=0;
ISR(PCINT1_vect){
  if(PINC & _BV(PC4)) { if(echoState==1){echoRise=micros();echoState=2;} }
  else if(echoState==2){uint32_t w=micros()-echoRise;echoWidth=w<=25000UL?w:0;echoState=3;}
}
void serviceSonar(){
  if(!sonarActive)return;
  uint32_t t=micros();
  uint16_t width=0; bool got=false;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE){if(echoState==3){width=echoWidth;echoState=0;got=true;}}
  if(got){
    sonarRaw=width>=116?min(254U,(unsigned)(width/58)):255;
    if(sonarRaw!=255){
      if(sonarPrev==255)sonarPrev=sonarOlder=sonarRaw;
      sonarCM=max(min(sonarRaw,sonarPrev),min(max(sonarRaw,sonarPrev),sonarOlder));
      sonarOlder=sonarPrev;sonarPrev=sonarRaw;sonarInvalid=0;
    }else if(sonarInvalid<255)sonarInvalid++;
  }
  if(t-sonarPing>=60000UL){
    if(!got && echoState!=0){sonarRaw=255;if(sonarInvalid<255)sonarInvalid++;}
    if(sonarInvalid>=3){sonarCM=255;sonarPrev=sonarOlder=255;}
    sonarPing=t;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE){echoState=1;}
    digitalWrite(A1,HIGH);delayMicroseconds(12);digitalWrite(A1,LOW);
  }
}


int16_t px=1280,py=1280;
int16_t ex=4864,ey=4864;

int16_t dirX=4096,dirY=0;
int16_t mouseDelta=0;
int8_t pitch=0;
uint16_t angle=0;

int16_t goalX=4864,goalY=4864;
int16_t waypointX=4864,waypointY=4864;

uint8_t goalFloor=1;
uint8_t patrolIndex=0;

uint32_t stateStart=0;
uint32_t simClock=0;
uint32_t lastInput=0;
uint32_t previousFrame=0;
uint32_t rayTime=0;
uint32_t graceUntil=0;
uint32_t lastSeen=0;
uint32_t lastPerception=0;
uint32_t lastPath=0;
uint32_t lastBreak=0;
uint32_t lastLCD=0;
uint32_t lastButton=0;
// Audio uses Timer2 on ATmega328P; D3 blue LED is digital-only.
struct Note { uint16_t hz, ms; };
struct ScoreEvent { uint8_t note, ticks; };
const ScoreEvent scoreTitle[] PROGMEM={{38,112},{0,4},{41,54},{0,4},{40,54},{0,4},{38,54},{0,4},{33,54},{0,4},{36,112},{0,4},{34,112},{0,4},{38,54},{0,4},{41,54},{0,4},{40,54},{0,4},{37,54},{0,4},{33,112},{0,4},{38,54},{0,4},{41,54},{0,4},{45,54},{0,4},{43,54},{0,4},{41,112},{0,4},{40,54},{0,4},{38,54},{0,4},{34,54},{0,4},{36,54},{0,4},{37,112},{0,4},{38,170},{0,4},{0,58},{0,116},{255,0}};
const ScoreEvent scoreExplore[] PROGMEM={{0,100},{38,78},{0,24},{33,39},{0,39},{36,39},{37,39},{0,78},{38,117},{0,117},{41,39},{0,39},{40,39},{38,78},{0,100},{31,78},{0,39},{34,39},{33,78},{0,117},{36,39},{37,39},{38,117},{0,156},{255,0}};
const ScoreEvent scoreChase[] PROGMEM={{38,21},{0,3},{38,9},{0,3},{41,21},{0,3},{38,9},{0,3},{36,21},{0,3},{38,9},{0,3},{33,21},{0,3},{36,9},{0,3},{38,21},{0,3},{38,9},{0,3},{41,21},{0,3},{43,9},{0,3},{41,21},{0,3},{40,9},{0,3},{38,21},{0,3},{33,9},{0,3},{34,21},{0,3},{34,9},{0,3},{38,21},{0,3},{34,9},{0,3},{36,21},{0,3},{36,9},{0,3},{37,21},{0,3},{33,9},{0,3},{38,21},{0,3},{41,9},{0,3},{38,21},{0,3},{36,9},{0,3},{38,21},{0,3},{40,9},{0,3},{37,21},{0,3},{38,9},{0,3},{255,0}};
const uint16_t scoreHz[] PROGMEM={196,208,220,233,247,262,277,294,311,330,349,370,392,415,440};
uint16_t scoreLastHz=0;
const Note keyMusic[] PROGMEM={{420,35},{620,55}};
const Note doorMusic[] PROGMEM={{180,35},{105,45}};
const Note lockedMusic[] PROGMEM={{95,55},{0,35},{80,45}};
const Note caughtMusic[] PROGMEM={{310,65},{180,90},{90,150}};
const Note winMusic[] PROGMEM={{220,100},{330,150},{440,220}};
const Note loseMusic[] PROGMEM={{150,100},{95,220}};
uint8_t audioTrack=255, audioStep=0, audioEffect=0;
uint32_t audioNext=0;

uint32_t messageUntil=0;

uint8_t oldButtons=0;

void processInput();
void handleCommand(uint8_t c,uint8_t value);

uint16_t crc16(const uint8_t* p,uint16_t n){
  uint16_t c=0xFFFF;

  while(n--){
    uint8_t x=(uint8_t)(c>>8)^*p++;
    x^=x>>4;
    c=(uint16_t)((c<<8)^((uint16_t)x<<12)^((uint16_t)x<<5)^x);
  }

  return c;
}

int16_t fastSin(uint16_t a){
  uint8_t q=a>>14;
  uint16_t p=a&16383;

  if(q&1)p=16384-p;

  uint8_t i=p>>10;
  uint16_t frac=p&1023;

  int16_t v=pgm_read_word(&sineTable[i]);

  if(i<16){
    int16_t next=pgm_read_word(
      &sineTable[i+1]);

    v+=((int32_t)(next-v)*frac)>>10;
  }

  return q>=2?-v:v;
}

int16_t fastCos(uint16_t a){
  return fastSin(a+16384);
}

int freeRAM(){
  extern int __heap_start;
  extern int *__brkval;

  int v;

  return (int)&v-
    (__brkval?(int)__brkval:(int)&__heap_start);
}

void put16(uint16_t p,uint16_t v){
  packet[p]=v;
  packet[p+1]=v>>8;
}

void put32(uint16_t p,uint32_t v){
  packet[p]=v;
  packet[p+1]=v>>8;
  packet[p+2]=v>>16;
  packet[p+3]=v>>24;
}

uint16_t dist(
  int16_t x,int16_t y,
  int16_t a,int16_t b
){
  uint16_t dx=abs(x-a);
  uint16_t dy=abs(y-b);

  return max(dx,dy)+(min(dx,dy)>>1);
}

int8_t doorAt(uint8_t f,uint8_t x,uint8_t y){
  for(uint8_t i=0;i<DOORS;i++){
    if(pgm_read_byte(&doors[i].floor)==f &&
       pgm_read_byte(&doors[i].x)==x &&
       pgm_read_byte(&doors[i].y)==y)
      return i;
  }

  return -1;
}

inline __attribute__((always_inline))
uint8_t fastTile(
  const char* map,uint8_t f,
  uint8_t x,uint8_t y
){
  uint8_t t=pgm_read_byte(y>=12 ? &courtyard[y-12][x] : map+(uint16_t)y*13+x)-'0';
  if(t==8)return 7;

  if(t!=7)return t;

  int8_t d=doorAt(f,x,y);

  return d>=0&&doorState[d]?0:4;
}

uint8_t tile(uint8_t f,int16_t x,int16_t y){
  if(x<0||y<0||x>=SIZE||y>=(f==2?16:SIZE))
    return 1;

  return fastTile(&maps[f][0][0],f,x,y);
}

bool blocked(uint8_t f,int16_t x,int16_t y){
  const int16_t r=85;

  return tile(f,(x-r)>>9,(y-r)>>9)||
         tile(f,(x+r)>>9,(y-r)>>9)||
         tile(f,(x-r)>>9,(y+r)>>9)||
         tile(f,(x+r)>>9,(y+r)>>9);
}

// Stair footprint is solid to walking players except at their valid landing.
bool stairBlocked(uint8_t f,int16_t x,int16_t y,int16_t oldX,int16_t oldY){
  for(uint8_t i=0;i<2;i++){
    if((i==0&&f==4)||(i==1&&f==0))continue;
    uint8_t flight=i?f-1:f;
    int16_t ax,ay;stairPoint(flight,0,ax,ay);
    int16_t along=(flight&1)?ax-x:y-ay;
    int16_t cross=(flight&1)?y-ay:x-ax;
    int16_t oldAlong=(flight&1)?ax-oldX:oldY-ay;
    int16_t oldCross=(flight&1)?oldY-ay:oldX-ax;
    if(along>0&&along<STAIR_RUN&&abs(cross)<331){
      if(oldAlong>0&&oldAlong<STAIR_RUN&&abs(oldCross)<331&&abs(cross)>abs(oldCross))continue;
      return true;
    }
  }
  return false;
}

bool clearSight(
  uint8_t f,int16_t x,int16_t y,
  int16_t tx,int16_t ty
){
  int16_t dx=tx-x,dy=ty-y;

  uint8_t steps=max(abs(dx),abs(dy))/128+1;

  int32_t xx=(int32_t)x*256;
  int32_t yy=(int32_t)y*256;

  int32_t sx=(int32_t)dx*256/steps;
  int32_t sy=(int32_t)dy*256/steps;

  for(uint8_t i=1;i<steps;i++){
    xx+=sx;
    yy+=sy;

    if(tile(f,xx>>17,yy>>17))
      return false;
  }

  return true;
}

// Fixed Timer0 phase: start at compare A, end at compare B.
// Timer0 fast PWM TOP remains 255; core overflow timekeeping is unchanged.
volatile uint8_t blueLevel=0;
ISR(TIMER0_COMPA_vect){
  uint8_t d=blueLevel;
  if(d<16){PORTD|=_BV(PD3);TIMSK0&=~_BV(OCIE0B);}
  else if(d>239){PORTD&=~_BV(PD3);TIMSK0&=~_BV(OCIE0B);}
  else {OCR0B=d;TIFR0=_BV(OCF0B);PORTD&=~_BV(PD3);TIMSK0|=_BV(OCIE0B);}
}
ISR(TIMER0_COMPB_vect){PORTD|=_BV(PD3);TIMSK0&=~_BV(OCIE0B);}
void rgb(uint8_t r,uint8_t g,uint8_t b){
  static uint8_t pr=255,pg=255;
  if(r!=pr){analogWrite(RED,255-r);pr=r;}
  if(g!=pg){analogWrite(GREEN,255-g);pg=g;}
  blueLevel=b;
}

// Dedicated Timer2 CTC driver: fixed A2 (PC2), no generic pin/timer dispatch.
// A finite note stops in the ISR even while the renderer is busy.
volatile uint16_t audioEdges=0;
volatile bool audioFinite=false;
ISR(TIMER2_COMPA_vect){
  PINC=_BV(PC2);
  if(audioFinite && --audioEdges==0){
    TIMSK2=0; TCCR2B=0; PORTC &= ~_BV(PC2);
  }
}
static void buzzerStop(){
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE){
    TIMSK2=0; TCCR2B=0; PORTC &= ~_BV(PC2);
  }
}
static void buzzerPlay(uint16_t hz,uint16_t ms=0){
  // All current score/effect frequencies are 80..620 Hz.
  uint8_t clock=hz>=245?5:hz>=123?6:7;
  uint16_t base=clock==5?62500U:clock==6?31250U:7812U;
  uint16_t counts=(base+hz/2)/hz;
  uint16_t edges=ms?(uint32_t)hz*ms/500U:0;
  if(ms&&!edges)edges=1;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE){
    TIMSK2=0; TCCR2B=0; TCCR2A=_BV(WGM21);
    TCNT2=0; OCR2A=counts-1; TIFR2=_BV(OCF2A);
    audioEdges=edges; audioFinite=ms!=0;
    PORTC &= ~_BV(PC2);
    TIMSK2=_BV(OCIE2A); TCCR2B=clock;
  }
}

void sound(uint8_t id,uint16_t duration=0){
  soundEvent=id;
  soundSequence++;
  (void)duration;
  if(id==2||id==3||id==4||id==6||id==7){
    audioEffect=id;
    audioTrack=255;
  }
}

// Compact monophonic score: one update per event, no modulation.
void updateScore(uint8_t wanted,uint32_t now){
  if((int32_t)(now-audioNext)<0)return;
  const ScoreEvent *track=wanted==1?scoreTitle:wanted==13?scoreExplore:scoreChase;
  ScoreEvent e; memcpy_P(&e,track+audioStep,sizeof(e));
  if(e.note==255){audioStep=0;memcpy_P(&e,track,sizeof(e));}
  ++audioStep;
  audioNext=now+(uint16_t)e.ticks*16U;
  uint16_t hz=e.note?pgm_read_word(scoreHz+e.note-31):0;
  if(wanted==13){
    // Shorter exploration notes reduce sound exposure, not peak amplitude.
    if(hz)buzzerPlay(hz,(uint16_t)e.ticks*8U);else buzzerStop();
    scoreLastHz=hz;
  }else if(hz!=scoreLastHz){
    if(hz)buzzerPlay(hz);else buzzerStop();
    scoreLastHz=hz;
  }
}

void updateAudio(uint32_t now){
  uint8_t wanted=0;
  uint16_t heartbeatPeriod=0;
  if(state==MENU||state==SETTINGS||state==CREDITS)wanted=1;
  else if(state==WIN)wanted=6;
  else if(state==LOSE)wanted=8;
  else if(state==CAUGHT)wanted=7;
  else if(state==PLAY){
    if(qActive || enemyMode==CHASE){wanted=14;}
    else if(enemyFloor==floorID){
      uint16_t d=dist(px,py,ex,ey);
      wanted=d<1200?9:13;heartbeatPeriod=400+(d>>2);
    }else{wanted=13;}
  }
  if(audioEffect)wanted=audioEffect==2?10:audioEffect==3?11:audioEffect==4?12:audioEffect==6?6:7;
  if(wanted!=audioTrack){
    buzzerStop();audioTrack=wanted;audioStep=0;audioNext=now;scoreLastHz=0;
  }
  if(wanted==1||wanted==13||wanted==14){updateScore(wanted,now);return;}
  if(!wanted||(int32_t)(now-audioNext)<0)return;
  if(wanted==9){
    // Short lub-dub pulses, followed by a distance-dependent pause.
    uint16_t hz=audioStep==0?460:audioStep==1?320:audioStep==3?390:audioStep==4?260:0;
    uint16_t ms=audioStep==0?14:audioStep==1?20:audioStep==2?65:audioStep==3?12:audioStep==4?18:max(60,(int)heartbeatPeriod-129);
    if(hz)buzzerPlay(hz,ms);else buzzerStop();
    if(++audioStep>=6)audioStep=0;audioNext=now+ms;return;
  }
  const Note *notes=nullptr;uint8_t count=0;
  #define TRACK(a) notes=a;count=sizeof(a)/sizeof(Note)
  switch(wanted){
    case 6: TRACK(winMusic);break;
    case 7: TRACK(caughtMusic);break;
    case 8: TRACK(loseMusic);break;
    case 10: TRACK(doorMusic);break;
    case 11: TRACK(keyMusic);break;
    case 12: TRACK(lockedMusic);break;
  }
  #undef TRACK
  if(audioStep>=count){
    if(audioEffect){audioEffect=0;if(wanted!=6&&!(wanted==7&&state==CAUGHT))audioTrack=255;}
    return;
  }
  uint16_t hz=pgm_read_word(&notes[audioStep].hz),ms=pgm_read_word(&notes[audioStep].ms);
  if(hz)buzzerPlay(hz,ms>15?ms-15:ms);else buzzerStop();
  audioStep++;audioNext=now+ms;
}

void notify(uint8_t id){
  message=id;
  messageUntil=millis()+2200;
}

void setState(uint8_t s){
  audioEffect=0;audioTrack=255;
  state=s;
  lockActive=false; qActive=false; sonarActive=false;
  stateStart=millis();

  inputMask=0;
  mouseDelta=0;
  actionPending=false;
  sceneDirty=true;
}

void spawnDay(){
  stamina=100; battery=100; exhausted=false; sprinting=false; noiseLevel=0; staminaTick=batteryTick=0; flashlight=true;
  playerStair=enemyStair=-1;
  playerStairPos=enemyStairPos=0;
  floorID=2;
  px=1280;
  py=1280;

  angle=0;
  pitch=0;
  dirX=4096;
  dirY=0;

  enemyFloor=1;
  ex=4864;
  ey=4864;

  goalFloor=1;
  goalX=1280;
  goalY=1280;
  patrolIndex=2;

  waypointX=ex;
  waypointY=ey;

  enemyMode=PATROL;
  hidden=false; hideRisk=false; qActive=false;
  lastPath=0;

  setState(DAY);
}

void startGame(){
  inventory=0;
  digProgress=0;
  selected=0;
  stones=3;
  dayNumber=1;
  introImpact=false;
  flashlight=true;
  hidden=false;

  for(uint8_t i=0;i<DOORS;i++)
    doorState[i]=0;

  setState(INTRO);
  sound(1);
}

// NAVIGATION

bool navWalkable(uint8_t f,int8_t x,int8_t y){
  if(x<=0||y<=0||x>=11||y>=(f==2?15:11))
    return false;

  return !tile(f,x,y)||doorAt(f,x,y)>=0;
}

bool navSeen(uint8_t n){
  return navVisited[n>>3]&(1<<(n&7));
}

void navMark(uint8_t n){
  navVisited[n>>3]|=1<<(n&7);
}

// Reverse BFS. Only the next waypoint is needed.
// No parent table or heap allocation.

bool findWaypoint(
  uint8_t f,int16_t tx,int16_t ty,
  int16_t &wx,int16_t &wy
){
  uint8_t sx=ex>>9,sy=ey>>9;
  uint8_t gx=tx>>9,gy=ty>>9;

  if(!navWalkable(f,gx,gy))
    return false;

  uint8_t start=sy*12+sx;
  uint8_t goal=gy*12+gx;

  if(start==goal){
    wx=tx;
    wy=ty;
    return true;
  }

  memset(navVisited,0,sizeof(navVisited));

  uint8_t head=0,tail=0;

  navQueue[tail++]=goal;
  navMark(goal);

  while(head<tail){
    uint8_t c=navQueue[head++];

    int8_t x=c%12;
    int8_t y=c/12;

    for(uint8_t d=0;d<4;d++){
      int8_t nx=x+(d==0?1:d==1?-1:0);
      int8_t ny=y+(d==2?1:d==3?-1:0);

      if(!navWalkable(f,nx,ny))
        continue;

      uint8_t n=ny*12+nx;

      if(navSeen(n))continue;

      if(n==start){
        wx=x*CELL+256;
        wy=y*CELL+256;
        return true;
      }

      navMark(n);
      navQueue[tail++]=n;
    }
  }

  return false;
}

bool nearEscape(uint16_t range){
  return (floorID==0||floorID==2||floorID==4)&&
    dist(px,py,4864,floorID==2?7424:4864)<range;
}

void noiseAtPlayer(){
  if(enemyMode==CHASE)return;

  goalX=px;
  goalY=py;
  goalFloor=floorID;

  enemyMode=INVESTIGATE;
  lastSeen=millis();
  lastPath=0;
}

static uint8_t itemMask(uint8_t t){return 1<<(t<=3?t-1:t-2);}
static uint8_t escapeReq(uint8_t f){return f==4?32:f==2?25:64;}

void interact(){
  if(hidden){
    if(qActive)return;
    hidden=false; hideRisk=false;
    notify(7);
    return;
  }

  if(playerStair>=0)return;

  if(nearEscape(500)){
    uint8_t required=escapeReq(floorID);
    if((inventory&required)!=required){notify(floorID==4?26:floorID==2?4:27);return;}
    if(floorID==0&&++digProgress<8){noiseAtPlayer();notify(28);sound(2,50);return;}
    if(floorID==2){if(!lockActive&&!sonarActive){lockActive=true;lockPos=analogRead(A0)>>2;lockTarget=24+(micros()%208);lockClick=millis();}return;}
    setState(WIN);sound(6,100);return;
  }

  for(uint8_t i=0;i<ITEMS;i++){
    uint8_t f=pgm_read_byte(&items[i].floor);

    if(f!=floorID)continue;

    uint8_t x=pgm_read_byte(&items[i].x);
    uint8_t y=pgm_read_byte(&items[i].y);
    uint8_t t=pgm_read_byte(&items[i].type);

    int16_t xx=x*CELL+256;
    int16_t yy=y*CELL+256;

    if(dist(px,py,xx,yy)>720||
       !clearSight(f,px,py,(px+xx)/2,(py+yy)/2))
      continue;

    if(t!=4){
      uint8_t bit=itemMask(t);

      if(inventory&bit)continue;

      inventory|=bit;
      if(t<=3)selected=t-1;
      notify(t==5?20:t==6?21:t==7?24:t==8?25:10);
      noiseAtPlayer();
      sound(3,50);
      sceneDirty=true;

    }else{
      hideRisk=enemyFloor==floorID&&(enemyMode==CHASE||(enemyMode==SEARCH&&millis()-lastSeen<2500))&&dist(px,py,ex,ey)<3000;
      if(hideRisk){goalX=px;goalY=py;goalFloor=floorID;lastPath=0;lastSeen=millis();}
      hidden=true; qActive=false;
      notify(8);
    }

    return;
  }

  int8_t best=-1;
  uint16_t bestDist=600;

  for(uint8_t i=0;i<DOORS;i++){
    if(pgm_read_byte(&doors[i].floor)!=floorID||
       doorState[i]==2)
      continue;

    uint16_t d=dist(
      px,py,
      pgm_read_byte(&doors[i].x)*CELL+256,
      pgm_read_byte(&doors[i].y)*CELL+256);

    if(d<bestDist){
      bestDist=d;
      best=i;
    }
  }

  if(best<0)return;

  if(pgm_read_byte(&doors[best].key)&&
     !(inventory&(1<<(pgm_read_byte(&doors[best].key)-1)))){
    notify(2);
    sound(4,30);
    return;
  }

  if(doorState[best]&&bestDist<330)
    return;

  doorState[best]=!doorState[best];

  sceneDirty=true;
  notify(3);
  sound(2,30);

  if(enemyFloor==floorID&&
     dist(px,py,ex,ey)<2200)
    noiseAtPlayer();
}

void nextPatrol(){
  if(++patrolIndex>=10)patrolIndex=0;

  goalFloor=patrolIndex>>1;

  goalX=(patrolIndex&1)?4864:1280;
  goalY=(patrolIndex&1)?768:1280;

  lastPath=0;
}

void updateEnemy(uint32_t now){
  if((int32_t)(now-graceUntil)<0)return;

  if(enemyStair>=0){
    int16_t speed=enemyMode==CHASE?21:enemyMode==PATROL?9:14;
    enemyStairPos=constrain(enemyStairPos+enemyStairDir*speed,0,STAIR_RUN);
    stairPoint(enemyStair,enemyStairPos,ex,ey);
    enemyFloor=enemyStair+(enemyStairPos>=STAIR_RUN/2);
    spritesDirty=true;
    if(playerStair==enemyStair && !hidden && abs(playerStairPos-enemyStairPos)<180){
      setState(CAUGHT);sound(7,120);return;
    }
    if((enemyStairDir>0&&enemyStairPos==STAIR_RUN)||(enemyStairDir<0&&enemyStairPos==0)){
      enemyStair=-1;lastPath=0;waypointX=ex;waypointY=ey;
    }
    return;
  }
  uint16_t d=dist(px,py,ex,ey);
  if(hidden&&hideRisk&&enemyFloor==floorID&&d<850&&!qActive){
    qActive=true; qHits=qMiss=0; qStart=now; qAttempt=false;
    qIR=micros()&1; irRaw=irStable=!(digitalRead(qIR?IR:7)); irChanged=now;
  }
  if(qActive){
    uint32_t elapsed=now-qStart;
    bool raw=!digitalRead(qIR?IR:7);
    if(raw!=irRaw){irRaw=raw;irChanged=now;}
    bool edge=false;
    if(raw!=irStable && now-irChanged>=15){irStable=raw;edge=raw;}
    if(!raw&&!irStable)qAttempt=true;
    if(elapsed>=3000 && ((edge&&qAttempt) || elapsed>=5000)){
      if(edge && qAttempt && elapsed<5000)qHits++;else qMiss++;
      if(qMiss>=3){setState(CAUGHT);sound(7,120);}
      else if(qHits>=5){qActive=false;hideRisk=false;enemyMode=PATROL;nextPatrol();}
      else {qStart=now;qAttempt=false;qIR=(micros()>>2)&1;irRaw=irStable=!digitalRead(qIR?IR:7);irChanged=now;}
    }
    return;
  }

  if(now-lastPerception>=100){
    lastPerception=now;

    bool sameFloor=enemyFloor==floorID&&playerStair<0;

    bool visible=sameFloor&&!hidden&&
      d<(flashlight?2800:1600)&&clearSight(
        floorID,ex,ey,px,py);

    // Sprinting is much louder.
    bool moving=playerStep>0;

    uint16_t hearing=
      sprinting?2400:
      inputMask&32?250:700;

    bool heard=sameFloor&&!hidden&&
      moving&&d<max(hearing,(uint16_t)(noiseLevel==3?2800:0));

    if(visible){
      if(enemyMode!=CHASE)sound(5);

      enemyMode=CHASE;
      goalFloor=floorID;
      goalX=px;
      goalY=py;
      lastSeen=now;

    }else if(heard){
      goalFloor=floorID;
      goalX=px;
      goalY=py;
      lastSeen=now;

      if(enemyMode!=CHASE)
        enemyMode=INVESTIGATE;

    }else if(enemyMode==CHASE&&
             now-lastSeen>1200){
      enemyMode=SEARCH;

    }else if(enemyMode!=PATROL&&
             now-lastSeen>7000){
      enemyMode=PATROL;
      nextPatrol();
    }
  }

  if(enemyFloor==floorID&&playerStair<0&&!hidden&&
     d<200&&clearSight(floorID,ex,ey,px,py)){
    setState(CAUGHT);
    sound(7,120);
    return;
  }

  if(playerStair>=0&&enemyMode==CHASE){
    goalFloor=playerStair+(playerStairDir>0);
    lastSeen=now;
    stairPoint(playerStair,playerStairDir>0?STAIR_RUN:0,goalX,goalY);
  }
  int16_t tx=goalX,ty=goalY;

  if(enemyFloor!=goalFloor){
    bool up=enemyFloor<goalFloor;

    stairLanding(enemyFloor,up,tx,ty);
    if(dist(ex,ey,tx,ty)<20){
      enemyStair=up?enemyFloor:enemyFloor-1;
      enemyStairDir=up?1:-1;
      enemyStairPos=up?0:STAIR_RUN;
      ex=tx;ey=ty;
      lastPath=0;spritesDirty=true;
      return;
    }

  }else if(dist(ex,ey,tx,ty)<20){

    if(enemyMode==PATROL){
      nextPatrol();

    }else if(enemyMode!=CHASE){
      enemyMode=SEARCH;
    }
  }

  if(!lastPath||
     (dist(ex,ey,waypointX,waypointY)==0 &&
      (uint32_t)(now-lastPath)>=20)){

    lastPath=now;

    if(!findWaypoint(enemyFloor,tx,ty,waypointX,waypointY)){
      waypointX=ex; waypointY=ey;
      if(enemyMode==PATROL)nextPatrol();
      return;
    }
  }

  int8_t door=doorAt(
    enemyFloor,
    waypointX>>9,
    waypointY>>9);

  if(door>=0&&!doorState[door]&&
     dist(ex,ey,waypointX,waypointY)<500){

    if(now-lastBreak>900){
      lastBreak=now;

      doorState[door]=
        pgm_read_byte(&doors[door].key)?2:1;

      sceneDirty=true;
      notify(9);
      sound(7,70);
    }

    return;
  }

  int16_t dx=waypointX-ex;
  int16_t dy=waypointY-ey;

  uint16_t length=max(abs(dx),abs(dy));

  if(!length)return;

  int16_t speed=
    enemyMode==CHASE?21:
    enemyMode==PATROL?9:14;

  speed=min((uint16_t)speed,length);

  int16_t mx=(int32_t)dx*speed/length;
  int16_t my=(int32_t)dy*speed/length;

  int16_t ox=ex,oy=ey;

  if(mx&&!blocked(enemyFloor,ex+mx,ey))
    ex+=mx;

  if(my&&!blocked(enemyFloor,ex,ey+my))
    ey+=my;

  if(enemyFloor==floorID&&(ex!=ox||ey!=oy))
    spritesDirty=true;
}

void simulate(uint32_t now){
  // Simulation clock can trail the real input timestamp.
  if((int32_t)(now-lastInput)>400){
    inputMask=0;
    mouseDelta=0;
  }

  uint32_t elapsed=now-stateStart;

  if(state==INTRO){
    if(elapsed>=8500){
      spawnDay();
      return;
    }

    if(elapsed>=5900&&!introImpact){
      introImpact=true;
      sound(7,120);
    }

    sceneDirty=true;
    return;
  }

  if(state==DAY){
    if(elapsed>=3000){
      graceUntil=now+7000;
      setState(PLAY);
    }
    return;
  }

  if(state==CAUGHT){
    if(elapsed>=3000){
      if(dayNumber>=5)setState(LOSE);
      else{
        dayNumber++;
        spawnDay();
      }
    }
    return;
  }

  if(state!=PLAY)return;

  if(mouseDelta){
    angle+=(int32_t)mouseDelta*
      sensitivity*24/100;

    mouseDelta=0;
    dirX=fastCos(angle);
    dirY=fastSin(angle);
    sceneDirty=true;
  }

  if(actionPending){
    actionPending=false;
    interact();
  }

  if(state!=PLAY)return;

  if(sonarActive){
    uint32_t t=millis();
    if(floorID!=2||playerStair>=0||!nearEscape(720))sonarActive=false;
    else if(t-sonarStart<3000){sonarPhase=3-(t-sonarStart)/1000;}
    else if(sonarRaw<7 && sonarCM<7){
      if(sonarPhase!=5){noiseAtPlayer();sound(2,30);}
      sonarPhase=5;sonarHold=0;sonarAccum=0;sonarProgress=0;
    }else if(sonarRaw!=255 && sonarCM>= (sonarPhase==4?8:10) && sonarCM<= (sonarPhase==4?32:30)){
      if(sonarPhase!=4)sound(2,30);
      sonarPhase=4;sonarHold=t;sonarAccum+=20;sonarProgress=min(100U,sonarAccum/30U);
      if(sonarProgress>=100){setState(WIN);sound(6,100);return;}
    }else{sonarPhase=6;if(t-sonarHold>500){sonarAccum=0;sonarProgress=0;}}
  }
  if(lockActive){
    if(floorID!=2||playerStair>=0||!nearEscape(720))lockActive=false;
    else {lockPos=analogRead(A0)>>2;uint8_t error=abs((int)lockPos-lockTarget);
      if(now-lockClick>=80U+error*5U){lockClick=now;sound(2,30);}
    }
  }
  playerStep=0;
  noiseLevel=0;
  sprinting=!hidden&&!exhausted&&stamina>0&&(inputMask&16)&&!(inputMask&32)&&(inputMask&15);
  if(++staminaTick>=5){
    staminaTick=0;
    if(sprinting){stamina=stamina>2?stamina-2:0;if(!stamina)exhausted=true;}
    else if(stamina<100)stamina++;
    if(stamina>=25)exhausted=false;
  }
  if(flashlight&&++batteryTick>=100){batteryTick=0;if(battery)battery--;if(!battery){flashlight=false;notify(19);}}
  if(!hidden&&(inputMask&15)){
    int8_t f=!!(inputMask&1)-!!(inputMask&2);
    int8_t s=!!(inputMask&8)-!!(inputMask&4);
    int16_t speed=sprinting?36:inputMask&32?10:20;
    if(f&&s)speed=(speed*181)>>8;
    int16_t dx=((int32_t)dirX*f*speed-(int32_t)dirY*s*speed)>>12;
    int16_t dy=((int32_t)dirY*f*speed+(int32_t)dirX*s*speed)>>12;
    int16_t ox=px,oy=py;
    if(playerStair<0){
      for(uint8_t i=0;i<2;i++){
        bool up=i==0;
        if((up&&floorID==4)||(!up&&floorID==0))continue;
        uint8_t flight=up?floorID:floorID-1;
        int16_t ax,ay; stairPoint(flight,0,ax,ay);
        int16_t along=(flight&1)?ax-px:py-ay;
        int16_t cross=(flight&1)?py-ay:px-ax;
        int16_t advance=(flight&1)?-dx:dy;
        int16_t next=along+advance;
        int16_t nextCross=cross+((flight&1)?dy:dx);
        if(abs(nextCross)<=245 && ((up&&along<=0&&next>0)||(!up&&along>=STAIR_RUN&&next<STAIR_RUN))){
          playerStair=flight;playerStairDir=up?1:-1;
          playerStairPos=up?0:STAIR_RUN;break;
        }
      }
    }
    if(playerStair>=0){
      int16_t ax,ay;stairPoint(playerStair,0,ax,ay);
      int16_t advance=(playerStair&1)?-dx:dy;
      int16_t cross=(playerStair&1)?py-ay:px-ax;
      cross=constrain(cross+((playerStair&1)?dy:dx),-155,155);
      int16_t next=playerStairPos+advance;
      playerStairPos=constrain(next,0,STAIR_RUN);
      stairPoint(playerStair,playerStairPos,px,py);
      if(playerStair&1)py+=cross;else px+=cross;
      floorID=playerStair+(playerStairPos>=STAIR_RUN/2);
      if(next<0||next>STAIR_RUN){
        notify(next>STAIR_RUN?5:6);playerStair=-1;
      }
    }else{
      if(dx&&!blocked(floorID,px+dx,py)&&!stairBlocked(floorID,px+dx,py,px,py))px+=dx;
      if(dy&&!blocked(floorID,px,py+dy)&&!stairBlocked(floorID,px,py+dy,px,py))py+=dy;
    }
    playerStep=dist(px,py,ox,oy);
    if(playerStep){
      noiseLevel=sprinting?2:(inputMask&32?0:1);
      if(playerStair<0&&((px>>9)!=(ox>>9)||(py>>9)!=(oy>>9))&&(((px>>9)*3+(py>>9)*5+floorID)%7==0)){
        noiseLevel=3;notify(17);
        if(enemyFloor==floorID&&dist(px,py,ex,ey)<2800)noiseAtPlayer();
      }
    }
    if(px!=ox||py!=oy)sceneDirty=true;
  }

  uint32_t aiStart=micros();
  updateEnemy(now);
  aiMicros=min(65535UL,micros()-aiStart);
}

void handleCommand(uint8_t c,uint8_t value){
  if(c==1){
    if(state==MENU){
      if(menuSelection==0)startGame();
      else setState(
        menuSelection==1?SETTINGS:CREDITS);

    }else if(state==PLAY)actionPending=true;
    else if(state==INTRO)spawnDay();
  }

  if(c==2){
    if(state==MENU)
      menuSelection=(menuSelection+2)%3;
    else if(state==PLAY){
      if(lockActive||sonarActive){lockActive=false;sonarActive=false;actionPending=false;}
      else selected=(selected+2)%3;
    }
  }

  if(c==3){
    if(state==MENU)
      menuSelection=(menuSelection+1)%3;
    else if(state==PLAY)
      selected=(selected+1)%3;
  }

  if(c==4&&state==PLAY){flashlight=battery&&!flashlight;if(!battery)notify(19);}
  if(c==12&&state==PLAY&&!hidden&&playerStair<0&&stones){
    int16_t x=px,y=py;
    for(uint8_t i=0;i<12;i++){
      int16_t nx=x+(dirX>>4),ny=y+(dirY>>4);
      if(blocked(floorID,nx,ny)||stairBlocked(floorID,nx,ny,x,y))break;
      x=nx;y=ny;
    }
    if(dist(px,py,x,y)>256){stones--;notify(18);sound(2,30);
      if(enemyMode!=CHASE&&enemyFloor==floorID&&dist(ex,ey,x,y)<3200){goalX=x;goalY=y;goalFloor=floorID;enemyMode=INVESTIGATE;lastSeen=millis();lastPath=0;}
    }
  }
  if(c==15){framesSinceFull=10;}
  if(c==14){portalRequested=(value==0||value==3||value==6||value==12||value==24||value==48)?value:6;sceneDirty=true;}
  if(c==13){renderOptions=value&31;sceneDirty=true;}
  if(c==5)setState(MENU);
  if(c==6&&state==MENU)startGame();
  if(c==7&&state==MENU)setState(SETTINGS);
  if(c==8&&state==MENU)setState(CREDITS);

  if(state==SETTINGS){
    if(c==9)brightness=constrain(value,50,250);
    if(c==10)sensitivity=constrain(value,20,200);

    if(c==11){
      rays=MAX_RAYS;
      sceneDirty=true;
    }
  }
}

void processInput(){
  while(Serial.available()){
    uint8_t b=Serial.read();

    if(!rxPos&&b!=0xA5)continue;

    rx[rxPos++]=b;

    if(rxPos<10)continue;

    uint16_t expected=rx[8]|
      ((uint16_t)rx[9]<<8);

    if(crc16(rx,8)!=expected){
      inputErrors++;

      uint8_t next=1;

      while(next<10&&rx[next]!=0xA5)
        next++;

      rxPos=10-next;

      if(rxPos)
        memmove(rx,rx+next,rxPos);

      continue;
    }

    rxPos=0;

    if(!firstInput && rx[7]!=inputSequence)
      inputGaps+=(uint8_t)(
        rx[7]-inputSequence-1);

    firstInput=false;
    inputSequence=rx[7];

    connected=true;
    lastInput=millis();
    inputMask=rx[1];

    int16_t dx=(int16_t)(
      rx[2]|((uint16_t)rx[3]<<8));

    mouseDelta=constrain(
      (int32_t)mouseDelta+dx,-2000,2000);

    if(state==PLAY)
      pitch=constrain((int8_t)rx[4],-40,40);

    handleCommand(rx[5],rx[6]);
  }
}

// FIXED-POINT RAYCASTER

// Experimental table: five axis-aligned boxes, evaluated on AVR.
// Low-layer material 7 reserves its nibble for far/near height ratio;
// byte 7 carries the nearest leg height. No extra packet storage.
static bool tableSlab(int16_t origin,int16_t direction,int16_t lo,int16_t hi,int32_t &nearT,int32_t &farT){
  if(!direction)return origin>=lo&&origin<=hi;
  int32_t a=(int32_t)(lo-origin)*4096L/direction;
  int32_t b=(int32_t)(hi-origin)*4096L/direction;
  if(a>b){int32_t t=a;a=b;b=t;}
  if(a>nearT)nearT=a;if(b<farT)farT=b;
  return nearT<=farT;
}
static bool tableBox(int16_t cx,int16_t cy,int16_t rx,int16_t ry,int16_t x,int16_t y,int16_t size,int32_t &n,int32_t &f){
  n=1;f=32767;
  return tableSlab(cx,rx,x,x+size,n,f)&&tableSlab(cy,ry,y,y+size,n,f);
}
static uint8_t tableHeight(int32_t d){return (uint8_t)min(255L,40960L/d);}
static void tableRay(uint8_t* out,int16_t cx,int16_t cy,int16_t rx,int16_t ry){
  int32_t n,f;
  if(!tableBox(cx,cy,rx,ry,1600,576,384,n,f))return;
  uint8_t h=tableHeight(n);if(!h)return;
  out[2]=h;out[3]=112| (uint8_t)max(1L,min(15L,(n*15L+f/2)/f));
  uint8_t leg=0;
  for(uint8_t i=0;i<4;i++){
    if(tableBox(cx,cy,rx,ry,1632+(i&1?256:0),608+(i&2?256:0),64,n,f))
      leg=max(leg,tableHeight(n));
  }
  out[4]=leg;
}

void castRay(
  uint8_t* out,const char* map,
  uint8_t f,int16_t cx,int16_t cy,
  int16_t rxDir,int16_t ryDir,bool detailed
){
  uint8_t mx=cx>>9,my=cy>>9;
  const uint8_t mapHeight=f==2?16:SIZE;

  uint16_t ax=abs(rxDir);
  uint16_t ay=abs(ryDir);

  int8_t sx=rxDir<0?-1:1;
  int8_t sy=ryDir<0?-1:1;

  uint16_t dx=rxDir<0?
    cx&511:512-(cx&511);

  uint16_t dy=ryDir<0?
    cy&511:512-(cy&511);

  int32_t error=!ax?1:!ay?-1:
    (int32_t)dx*ay-(int32_t)dy*ax;

  int32_t incX=(int32_t)ay<<9;
  int32_t incY=(int32_t)ax<<9;

  memset(out,0,6);
  for(uint8_t i=0;i<24;i++){
    uint16_t distance;
    bool side;
    if(!ay||(ax&&error<0)){
      distance=dx; dx+=512; error+=incX; mx+=sx; side=true;
    }else{
      distance=dy; dy+=512; error-=incY; my+=sy; side=false;
    }
    uint8_t material=(mx>=SIZE||my>=mapHeight)?1:fastTile(map,f,mx,my);
    if(!material)continue;
    if(detailed&&f==2&&mx==3&&my==1){if(!out[2])tableRay(out,cx,cy,rxDir,ryDir);continue;}
    // South-facing house facade, encoded in existing material field.
    if(f==2 && my==11 && !side && sy<0 && material==3)material=1;
    uint16_t component=side?ax:ay;
    int16_t other=side?ryDir:rxDir;
    int32_t tangent=component?(int32_t)other*distance/component:0;
    int32_t coordinate=(side?cy:cx)+tangent;
    const uint32_t quotient=(uint32_t)component*10U/(distance?distance:1);
    uint8_t height=quotient>255?255:quotient?quotient:1;
    uint8_t surface=(material<<4)|((coordinate&511)>>5)|(side?128:0);
    if(material==5||material==6){
      if(!out[2]){out[2]=height;out[3]=surface;}
      if(f==4)break;
      continue;
    }
    out[0]=height;out[1]=surface;break;
  }
}

void projectSprite(
  int16_t ox,int16_t oy,
  uint8_t type,uint8_t scale
){
  int32_t dx=(int32_t)ox-px;
  int32_t dy=(int32_t)oy-py;

  int32_t depth=(dx*dirX+dy*dirY)>>12;

  if(depth<100||depth>7000)return;

  int32_t lateral=
    (-dx*dirY+dy*dirX)>>12;

  int16_t center=
    rays/2+lateral*rays/(depth*2);

  uint16_t h=min(255L,
    40960L*scale/(depth*100));

  int16_t width=max(1L,
    (int32_t)h*rays/180);

  uint16_t equivalent=40960L/depth;

  for(int16_t x=center-width/2;
      x<=center+width/2;x++){

    if(x<0||x>=rays)continue;

    uint16_t p=HEADER+x*8;

    if(equivalent<packet[p])continue;
    if(equivalent<=packet[p+4])continue;

    packet[p+4]=min((uint16_t)255,equivalent);

    uint8_t tex=constrain(
      width==1?8:(x-center+width/2)*15/width,0,15);

    packet[p+5]=(type<<4)|tex;
  }
}

void renderWorld(bool recast){
  if(recast){
  uint32_t portalStart=micros();
  portalDepth=0; portalSamples=0;
  const char* map=&maps[floorID][0][0];

  int32_t sx=-(int32_t)dirY*512/rays;
  int32_t sy=(int32_t)dirX*512/rays;

  int32_t rxDir=(int32_t)(dirX+dirY)*256+sx/2;
  int32_t ryDir=(int32_t)(dirY-dirX)*256+sy/2;

  uint8_t* out=packet+HEADER;

  for(uint8_t i=0;i<rays;i++){
    castRay(out,map,floorID,px,py,
      rxDir>>8,ryDir>>8,true);

    // Q8 fog and side shading for both surface layers.
    for(uint8_t layer=0;layer<2;layer++){
      uint8_t height=out[layer*2];
      uint16_t light=(renderOptions&4)&&height?pgm_read_byte(&fogLUT[height]):0;
      if(out[layer*2+1]&128)light=(light*3)>>2;
      out[6+layer]=light;
    }
    if((out[3]&112)==112){out[7]=out[4];out[4]=0;}
    out+=8;


    rxDir+=sx;
    ryDir+=sy;
  }
  primaryProfile=min(65535UL,micros()-portalStart);
  peakPrimary=max(peakPrimary,primaryProfile);
  portalProfile=0;
  if((renderOptions&16)&&playerStair>=0&&portalRequested){
    uint8_t f=(floorID==playerStair)?playerStair+1:playerStair;
    uint8_t count=portalRequested;
    // Discount only 75% of the last measured lossless saving; retain a margin.
    const uint16_t estimatedSaving=compressionSaving-(compressionSaving>>2);
    while(count && (uint32_t)primaryProfile+(uint32_t)portalCost*count+((uint32_t)HEADER+rays*8+2+count*2-estimatedSaving)*(10000000UL/BAUD)+compressionProfile+4000>40000UL)
      count=count>3?count/2:0;
    if(count){
      uint32_t started=micros();
      uint8_t sample[6]; uint16_t total=0;
      const char* portalMap=&maps[f][0][0];
      // Exact quotient/remainder stepping: same sample directions, no per-ray division.
      const uint16_t step=8192U/count;
      const uint8_t remainder=8192U%count;
      uint8_t error=4096U%count;
      int16_t t=(int16_t)(4096U/count)-4096;
      for(uint8_t i=0;i<count;i++){
        castRay(sample,portalMap,f,px,py,
          dirX-((int32_t)dirY*t>>12),dirY+((int32_t)dirX*t>>12),false);
        uint16_t off=HEADER+rays*8+i*2;
        packet[off]=sample[0]; packet[off+1]=sample[1];
        total+=sample[0];
        t+=step;
        error+=remainder;
        if(error>=count){error-=count;t++;}
      }
      portalSamples=count; portalDepth=total/count;
      portalProfile=min(65535UL,micros()-started);
      peakPortal=max(peakPortal,portalProfile);
      uint16_t measured=(portalProfile+count-1UL)/count;
      // Fast increase, slow decrease; retain a safety margin.
      portalCost=max((uint16_t)160,(uint16_t)max(measured+20UL,((uint32_t)portalCost*7)>>3));
    }
  }

  }
  // Recast already clears sprite bytes in castRay; cached walls need a fresh sprite layer.
  if(!recast)for(uint8_t i=0;i<rays;i++){packet[HEADER+i*8+4]=0;packet[HEADER+i*8+5]=0;}
  if(enemyFloor==floorID||(playerStair>=0&&enemyStair==playerStair))
    projectSprite(ex,ey,1,100);

  for(uint8_t i=0;i<ITEMS;i++){
    if(pgm_read_byte(&items[i].floor)!=floorID)
      continue;

    uint8_t t=pgm_read_byte(&items[i].type);

    if(t!=4&&(inventory&(itemMask(t))))
      continue;

    uint8_t x=pgm_read_byte(&items[i].x);
    uint8_t y=pgm_read_byte(&items[i].y);

    // Furniture itself is rendered by DDA. Items are inside it.
    if(!tile(floorID,x,y))
      projectSprite(x*CELL+256,y*CELL+256,t==4?3:2,t==4?90:25);
  }


  if(floorID==0||floorID==2||floorID==4)
    projectSprite(4864,floorID==2?7424:4864,floorID==4?7:6,floorID==4?35:100);
}

// ARDUINO EXTERIOR POLYGON ENGINE
//
// Coordinates are projected on Arduino.
// Browser receives only colored polygons.
//
// Polygon record:
// vertex count, palette index,
// signed 16-bit screen X/Y pairs.

uint16_t polygonPos=HEADER;
uint8_t polygonCount=0;

int16_t cameraX=0;
int16_t cameraZ=0;
int16_t cameraY=0;

int16_t exteriorPitch=0;
int16_t cameraCenter=160;
int16_t introSin=0,introCos=4096;

bool projectPoint(
  int16_t x,int16_t y,int16_t z,
  int16_t &sx,int16_t &sy
){
  int32_t dx=(int32_t)x-cameraX,dz=(int32_t)z-cameraZ;
  int16_t depth=(dx*introSin+dz*introCos)>>12;
  int16_t lateral=(dx*introCos-dz*introSin)>>12;

  if(depth<40)return false;

  sx=cameraCenter+
    (int32_t)lateral*160/depth;

  sy=90+exteriorPitch-
    (int32_t)(y-cameraY)*160/depth;

  return true;
}

void polygon(
  uint8_t color,uint8_t count,
  const int16_t* vertices
){
  if(polygonPos+2+count*4>MAX_PACKET-2)
    return;

  int16_t points[8];

  for(uint8_t i=0;i<count;i++){
    if(!projectPoint(
      vertices[i*3],
      vertices[i*3+1],
      vertices[i*3+2],
      points[i*2],points[i*2+1]))
      return;
  }

  packet[polygonPos++]=count;
  packet[polygonPos++]=color;

  for(uint8_t i=0;i<count*2;i++){
    put16(polygonPos,points[i]);
    polygonPos+=2;
  }

  polygonCount++;
}

void quad(
  uint8_t color,
  int16_t x1,int16_t y1,int16_t z1,
  int16_t x2,int16_t y2,int16_t z2,
  int16_t x3,int16_t y3,int16_t z3,
  int16_t x4,int16_t y4,int16_t z4
){
  int16_t v[]={
    x1,y1,z1,x2,y2,z2,
    x3,y3,z3,x4,y4,z4
  };

  polygon(color,4,v);
}

void triangle(
  uint8_t color,
  int16_t x1,int16_t y1,int16_t z1,
  int16_t x2,int16_t y2,int16_t z2,
  int16_t x3,int16_t y3,int16_t z3
){
  int16_t v[]={
    x1,y1,z1,x2,y2,z2,x3,y3,z3
  };

  polygon(color,3,v);
}

void tree(int16_t x,int16_t z,int16_t h){
  quad(5,
    x-12,0,z,x+12,0,z,
    x+12,h/2,z,x-12,h/2,z);

  triangle(6,
    x-h/3,h/4,z,
    x+h/3,h/4,z,
    x,h,z);

  triangle(7,
    x-h/4,h/2,z,
    x+h/4,h/2,z,
    x,h+20,z);
}

void windowAt(int16_t x,int16_t y){
  quad(8,
    x,y,698,x+55,y,698,
    x+55,y+65,698,x,y+65,698);

  quad(9,
    x+5,y+5,697,x+50,y+5,697,
    x+50,y+60,697,x+5,y+60,697);

  quad(8,
    x+25,y,696,x+30,y,696,
    x+30,y+65,696,x+25,y+65,696);
}

void renderExterior(uint32_t elapsed){
  polygonPos=HEADER;
  polygonCount=0;

  cameraX=-220;
  cameraY=130;
  cameraZ=0;
  cameraCenter=160;
  exteriorPitch=0;
  introSin=0;introCos=4096;

  if(state==INTRO){
    cameraX=0;
    cameraZ=min(260UL,elapsed/12);
    uint16_t turn=elapsed<3000?0:elapsed>=4600?32768UL:(elapsed-3000)*32768UL/1600;
    introSin=fastSin(turn);introCos=fastCos(turn);

    if(elapsed>5900){
      cameraY=max(20L,
        130L-(long)(elapsed-5900)/8);

      exteriorPitch=min(
        80UL,(elapsed-5900)/14);
    }
  }

  // Ground and path.

  // Ground plane extends to the near clip in every camera direction.
  packet[polygonPos++]=4;packet[polygonPos++]=1;
  int16_t ground[8]={-320,90+exteriorPitch,640,90+exteriorPitch,640,360,-320,360};
  for(uint8_t i=0;i<8;i++){put16(polygonPos,ground[i]);polygonPos+=2;}
  polygonCount++;

  if(state!=INTRO||elapsed<3800)quad(2,
    -55,0,700,55,0,700,
    110,0,state==INTRO?cameraZ+45:80,-110,0,state==INTRO?cameraZ+45:80);

  // Background forest.

  if(state!=INTRO)tree(-650,1100,420);
  if(state!=INTRO)tree(600,1050,450);
  tree(-390,950,370);
  tree(420,980,400);

  // House side.

  quad(3,
    230,0,1000,230,0,700,
    230,280,700,230,280,1000);

  // Sloped roof.

  quad(4,
    0,430,1000,250,280,1000,
    250,280,690,0,430,690);

  // Front facade.

  quad(10,
    -230,0,700,230,0,700,
    230,280,700,-230,280,700);

  triangle(4,
    -250,280,690,
    250,280,690,
    0,430,690);

  windowAt(-175,175);
  windowAt(120,175);
  windowAt(-175,45);
  windowAt(120,45);

  quad(8,
    -45,0,697,45,0,697,
    45,125,697,-45,125,697);

  // Foreground trees.

  if(state!=INTRO)tree(-390,460,350);
  if(state!=INTRO)tree(420,480,380);

  // Visible cinematic antagonist.
  // Geometry and approach controlled here.

  if(state==INTRO&&elapsed>3000&&elapsed<7400){
    int16_t z=cameraZ-max(90L,420L-(long)(elapsed-3000)/9);
    int16_t x=0;

    quad(11,
      x-42,0,z,x+42,0,z,
      x+22,135,z,x-22,135,z);

    quad(12,
      x-22,135,z+1,x+22,135,z+1,
      x+22,185,z+1,x-22,185,z+1);

    quad(8,
      x-15,158,z+2,x-5,158,z+2,
      x-5,165,z+2,x-15,165,z+2);

    quad(8,
      x+5,158,z+2,x+15,158,z+2,
      x+15,165,z+2,x+5,165,z+2);

    int16_t batX=elapsed<5500?110:-30;
    int16_t batY=elapsed<5500?235:130;

    quad(13,
      x+20,100,z+4,x+30,100,z+4,
      batX+10,batY,z+4,batX,batY,z+4);
  }
}

// Lossless zero-pair packing; shared geometry restored after UART enqueue.
#define RAY_MASK_BYTES ((MAX_RAYS+7)/8)
#define GEOMETRY_BYTES (MAX_RAYS*8)
static_assert(HEADER+GEOMETRY_BYTES+MAX_RAYS*2+2<=MAX_PACKET,"Ray packet capacity");
uint16_t packGeometry(uint16_t length){
  if(length>MAX_PACKET || length!=HEADER+GEOMETRY_BYTES+packet[94]*2+2 || packet[94]>MAX_RAYS)return length;
  uint8_t masks[2*RAY_MASK_BYTES]={0}; uint16_t saved=0;
  for(uint8_t i=0;i<MAX_RAYS;i++){
    uint8_t* r=packet+HEADER+i*8;
    if(!r[2]&&!r[3]&&!r[7]){masks[i/8]|=1<<(i%8);saved+=3;}
    if(!r[4]&&!r[5]){masks[RAY_MASK_BYTES+i/8]|=1<<(i%8);saved+=2;}
  }
  if(saved<=2*RAY_MASK_BYTES)return length;
  uint16_t w=HEADER;
  for(uint8_t i=0;i<MAX_RAYS;i++){
    uint8_t* r=packet+HEADER+i*8;
    uint8_t m=1<<(i%8); bool t=masks[i/8]&m,s=masks[RAY_MASK_BYTES+i/8]&m;
    packet[w++]=r[0];packet[w++]=r[1];
    if(!t){packet[w++]=r[2];packet[w++]=r[3];}
    if(!s){packet[w++]=r[4];packet[w++]=r[5];}
    packet[w++]=r[6];if(!t)packet[w++]=r[7];
  }
  uint8_t n=packet[94]*2;
  memmove(packet+w,packet+HEADER+GEOMETRY_BYTES,n);w+=n;
  memcpy(packet+w,masks,2*RAY_MASK_BYTES);w+=2*RAY_MASK_BYTES;
  packet[13]|=32;
  return w+2;
}
void restoreGeometry(){
  if(!(packet[13]&32))return;
  uint8_t masks[2*RAY_MASK_BYTES];memcpy(masks,packet+txLength-2-2*RAY_MASK_BYTES,12);
  uint8_t n=packet[94]*2;
  uint16_t r=txLength-2-2*RAY_MASK_BYTES-n;
  memmove(packet+HEADER+GEOMETRY_BYTES,packet+r,n);
  for(int8_t i=MAX_RAYS-1;i>=0;i--){
    uint8_t m=1<<(i%8);bool t=masks[i/8]&m,s=masks[RAY_MASK_BYTES+i/8]&m;
    uint8_t* out=packet+HEADER+i*8;
    out[7]=t?0:packet[--r];out[6]=packet[--r];
    out[5]=s?0:packet[--r];out[4]=s?0:packet[--r];
    out[3]=t?0:packet[--r];out[2]=t?0:packet[--r];
    out[1]=packet[--r];out[0]=packet[--r];
  }
  packet[13]&=~32;
}

void buildFrame(){
  uint32_t start=micros();

  uint32_t elapsed=millis()-stateStart;

  bool exterior=state==MENU||
    state==INTRO||state==SETTINGS||
    state==CREDITS;

  bool cached=!sceneDirty&&state!=INTRO&&!(state==PLAY&&spritesDirty);

  uint16_t length;

  if(exterior){
    if(!cached)renderExterior(elapsed);

    length=polygonPos+2;

  }else{
    if(!cached){
      if(state==PLAY)renderWorld(sceneDirty);
      else {memset(packet+HEADER,0,rays*8);portalSamples=0;}
    }

    length=HEADER+rays*8+2+((state==PLAY)?portalSamples*2:0);
  }

  // Keep geometry in the shared buffer; send only the header on cache hits.
  bool shortFrame=cached&&framesSinceFull<9;
  if(shortFrame){length=SHORT_HEADER+2;framesSinceFull++;}
  else framesSinceFull=0;
  rayTime=cached?0:micros()-start;
  bool didRecast=state==PLAY&&sceneDirty&&!cached;
  sceneDirty=false;
  spritesDirty=false;

  packet[0]=0xFE;
  packet[1]=0x48;
  packet[2]=49;

  put16(3,length);
  put16(5,sequence++);

  packet[7]=state;
  packet[8]=floorID;
  packet[9]=dayNumber;
  packet[10]=inventory;
  packet[11]=menuSelection;
  packet[12]=enemyMode;

  packet[13]=(flashlight?1:0)|
    (hidden?2:0)|
    (!digitalRead(7)?4:0)|
    (cached?8:0)|(shortFrame?16:0)|(didRecast?128:0)|((floorID==4||(floorID==2&&py>=6144))?64:0);

  packet[14]=message;
  if(state==PLAY&&!message&&!hidden){
    if(playerStair>=0)packet[14]=16;
    else if(nearEscape(720)){
      uint8_t required=escapeReq(floorID);
      packet[14]=(inventory&required)==required?(floorID==4?31:floorID==2?32:28):(floorID==4?26:floorID==2?4:27);
    }
    
    
    else for(uint8_t i=0;i<ITEMS;i++){
      if(pgm_read_byte(&items[i].floor)!=floorID)continue;
      uint8_t t=pgm_read_byte(&items[i].type);
      if(t!=4&&(inventory&(itemMask(t))))continue;
      if(dist(px,py,pgm_read_byte(&items[i].x)*CELL+256,pgm_read_byte(&items[i].y)*CELL+256)<720){packet[14]=t==4?14:t==5?22:t==6?23:t==7?29:t==8?30:13;break;}
    }
  }
  packet[15]=soundEvent;
  packet[16]=soundSequence;
  packet[17]=pitch;
  packet[18]=brightness;
  packet[19]=rays;

  put32(20,elapsed);
  put32(24,rayTime);

  put16(28,px);
  put16(30,py);
  put16(32,dirX);
  put16(34,dirY);

  uint16_t frameRAM=max(0,freeRAM());
  put16(36,frameRAM);
  put16(38,inputErrors);
  put16(40,inputGaps);
  put16(42,missedTicks);

  packet[44]=exterior?1:0;
  packet[45]=exterior?polygonCount:0;
  packet[46]=sensitivity;
  packet[47]=qActive?(128|qHits|(qMiss<<3)):selected;
  if(qActive){uint32_t e=millis()-qStart;packet[14]=15;packet[47]|=qIR?32:0;packet[46]=e<3000?3-e/1000:4+min(96UL,(e-3000)*96/2000);}
  else if(sonarActive){packet[14]=35;packet[47]=96|sonarPhase;packet[46]=sonarProgress;}
  else if(lockActive){packet[14]=33;packet[47]=64;packet[46]=lockPos;packet[15]=soundEvent;packet[14]=abs((int)lockPos-lockTarget)<=8?34:33;packet[47]|=min(31,abs((int)lockPos-lockTarget)>>3);}

  put16(48,simTicks);
  put16(50,aiMicros);
  put16(52,min(65535UL,millis()-lastInput));
  put16(54,playerStep);
  packet[56]=playerStair+1;
  packet[57]=(playerStairDir>0?1:0)|((inputMask&63)<<1);
  int16_t ax=0,ay=0,bx=0,by=0;
  int8_t first=playerStair>=0?playerStair:(floorID<4?floorID:floorID-1);
  int8_t second=-1;
  if(floorID<4&&floorID!=first)second=floorID;
  if(floorID>0&&floorID-1!=first)second=floorID-1;
  stairPoint(first,0,ax,ay);stairPoint(first,STAIR_RUN,bx,by);
  put16(58,ax);put16(60,ay);put16(62,bx);put16(64,by);
  put16(66,playerStair>=0?playerStairPos:0);
  put16(68,enemyStair>=0?enemyStair*512+(int32_t)enemyStairPos*512/STAIR_RUN:enemyFloor*512);
  packet[70]=first+1;packet[71]=second+1;
  if(second>=0){stairPoint(second,0,ax,ay);stairPoint(second,STAIR_RUN,bx,by);}
  put16(72,ax);put16(74,ay);put16(76,bx);put16(78,by);
  packet[80]=0;
  for(uint8_t i=0;i<DOORS;i++)if(doorState[i])packet[80]|=1<<i;
  packet[81]=enemyFloor;put16(82,ex);put16(84,ey);
  packet[86]=stamina;packet[87]=battery;packet[88]=stones;packet[89]=noiseLevel;
  // Roof geometry flags: southern extension open, or entire terrace open.
  packet[90]=renderOptions|(floorID==2?64:floorID==4?128:0);
  packet[91]=90-2*pitch;
  packet[92]=flashlight?brightness:0;
  packet[93]=(renderOptions&8)?(battery<20?12+battery*6/20:18):18;
  packet[94]=(state==PLAY&&(renderOptions&16)&&playerStair>=0)?portalSamples:0;
  packet[95]=portalRequested;
  minFrameRAM=min(minFrameRAM,frameRAM);
  put16(96,primaryProfile); put16(98,portalProfile);
  put16(100,txProfile); put16(102,minFrameRAM);
  put16(104,peakPrimary); put16(106,peakPortal); put16(108,peakTx);
  if(!exterior&&!shortFrame){
    uint16_t rawLength=length;
    uint32_t packStart=micros();
    length=packGeometry(length);
    compressionProfile=min(65535UL,micros()-packStart);
    compressionSaving=rawLength-length;
  }
  put16(110,compressionProfile); put16(112,compressionSaving);
  packet[114]=sonarRaw;packet[115]=sonarCM;packet[116]=sonarInvalid;
  packet[117]=(hideRisk?1:0)|(qActive?2:0)|(qAttempt?4:0)|(irStable?8:0)|(sonarActive?16:0)|(lockActive?32:0)|(!digitalRead(IR)?64:0);
  put16(3,length);
  // Cached rayTime is always zero; omit its four bytes on the wire.
  if(shortFrame)memmove(packet+24,packet+28,68);
  uint16_t checksum=crc16(packet+2,length-4);
  txCRC[0]=checksum;
  txCRC[1]=checksum>>8;

  txLength=length;
  txPos=0;
  txStarted=micros();
}

void pumpSerial(){
  if(txPos>=txLength)return;

  uint16_t payloadEnd=txLength-2;
  uint16_t available=Serial.availableForWrite();
  if(!available)return;
  if(txPos<payloadEnd){
    uint16_t count=min(available,(uint16_t)(payloadEnd-txPos));
    txPos+=Serial.write(packet+txPos,count);
  }else{
    uint16_t count=min(available,(uint16_t)(txLength-txPos));
    txPos+=Serial.write(txCRC+txPos-payloadEnd,count);
    if(txPos==txLength){txProfile=min(65535UL,micros()-txStarted);peakTx=max(peakTx,txProfile);restoreGeometry();}
  }
}

// Append into a zero-terminated 16-character LCD row.
static void lcdText(char* dst, PGM_P src){
  uint8_t n=strlen(dst); char c;
  while(n<16 && (c=pgm_read_byte(src++))) dst[n++]=c;
  dst[n]=0;
}
static void lcdNumber(char* dst, int value){
  char digits[7]; itoa(value,digits,10);
  uint8_t n=strlen(dst),i=0;
  while(n<16 && digits[i]) dst[n++]=digits[i++];
  dst[n]=0;
}

void hardware(uint32_t now){
  updateAudio(now);

  if(message&&
     (int32_t)(now-messageUntil)>=0)
    message=0;

  if(now-lastButton>=25){
    lastButton=now;

    uint8_t b=(!digitalRead(6)?1:0)|
      (!digitalRead(7)?2:0)|
      (!digitalRead(8)?4:0);

    uint8_t pressed=b&~oldButtons;
    oldButtons=b;

    if(pressed&1)handleCommand(2,0);
    if((pressed&2)&&!qActive){
      if(lockActive){
        if(floorID!=2||playerStair>=0||!nearEscape(720))lockActive=false;
        else {lockPos=analogRead(A0)>>2;if(abs((int)lockPos-lockTarget)<=8){lockActive=false;sonarActive=true;sonarStart=millis();sonarPhase=3;sonarProgress=0;sonarCM=sonarRaw=sonarPrev=sonarOlder=255;sonarInvalid=0;sonarAccum=0;sonarHold=0;sonarPing=micros()-60000UL;echoState=0;sound(2,30);}else sound(2,30);}
      }
      else if(!sonarActive)handleCommand(1,0);
    }
    if(pressed&4)handleCommand(3,0);
  }

  static uint8_t previousMode=PATROL;
  static uint32_t alertStart=0;
  static bool alert=false;
  if(state==PLAY){
    if(enemyMode!=previousMode&&(enemyMode==CHASE||enemyMode==INVESTIGATE)){alertStart=now;alert=true;}
    previousMode=enemyMode;
    uint32_t elapsed=now-alertStart;
    if(elapsed>=480)alert=false;
    if(qActive){bool hit=now-qStart>=3000;rgb(hit?0:100,hit?255:0,0);}
    else if(sonarActive)rgb(sonarPhase==5?255:0,0,sonarPhase==4?255:0);
    else if(alert&&((elapsed/120)&1)==0)rgb(0,0,0);
    else {
      uint16_t d=enemyFloor==floorID?dist(px,py,ex,ey):4096;
      // 8 tiles to 1 tile; blue -> amber -> red, independent of AI mode.
      uint8_t t=d>=4096?0:d<=512?255:(uint8_t)(((4096-d)*73UL)>>10);
      if(t<128)rgb(t<<1,t,255-(t<<1));
      else rgb(255,255-t,0);
    }

  }else if(state==WIN)rgb(0,255,0);
  else if(state==LOSE||state==CAUGHT)
    rgb(255,0,0);
  else rgb(35,0,10);

  if(state!=PLAY){previousMode=PATROL;alert=false;}
  if(now-lastLCD<300)return;

  lastLCD=now;

  char a[17]={0},b[17]={0};

  if(state==PLAY){
    lcdText(a,PSTR("DAY ")); lcdNumber(a,dayNumber);
    lcdText(a,PSTR(" FLOOR ")); lcdNumber(a,floorID);

    lcdText(b,PSTR("KEY ")); lcdNumber(b,selected+1);
    lcdText(b,inventory&(1<<selected)?PSTR(" OWNED"):PSTR(" MISSING"));

  }else if(state==MENU){
    strcpy_P(a,PSTR("FORBIDDEN HOUSE"));

    strcpy_P(b,menuSelection==0?PSTR("> START"):
      menuSelection==1?PSTR("> SETTINGS"):PSTR("> CREDITS"));

  }else if(state==DAY){
    lcdText(a,PSTR("DAY ")); lcdNumber(a,dayNumber);
    strcpy_P(b,PSTR("WAKE UP..."));

  }else if(state==CAUGHT){
    strcpy_P(a,PSTR("SHE FOUND YOU"));

  }else if(state==WIN){
    strcpy_P(a,PSTR("YOU ESCAPED"));

  }else if(state==LOSE){
    strcpy_P(a,PSTR("GAME OVER"));

  }else{
    strcpy_P(a,PSTR("DUINOEMBER V0.46"));
    lcdText(b,PSTR("RAM ")); lcdNumber(b,freeRAM()); lcdText(b,PSTR(" B"));
  }

  if(qActive){strcpy_P(a,PSTR("HOLD YOUR BREATH"));b[0]=0; lcdText(b,qIR?PSTR("IR "):PSTR("BTN ")); lcdNumber(b,qHits); lcdText(b,PSTR("/5 MISS ")); lcdNumber(b,qMiss);}
  if(sonarActive){strcpy_P(a,PSTR("SECURITY SENSOR"));b[0]=0;if(sonarPhase<=3){lcdText(b,PSTR("READY IN "));lcdNumber(b,sonarPhase);}else if(sonarPhase==4){lcdText(b,PSTR("HOLD "));lcdNumber(b,sonarProgress);lcdText(b,PSTR("%"));}else strcpy_P(b,sonarPhase==5?PSTR("TOO CLOSE!"):PSTR("HAND 10-30 CM"));}
  if(lockActive){strcpy_P(a,PSTR("PICK GATE LOCK"));strcpy_P(b,abs((int)lockPos-lockTarget)<=8?PSTR("PRESS MIDDLE"):PSTR("TURN KNOB"));}
  for(uint8_t i=strlen(a);i<16;i++)a[i]=' ';
  for(uint8_t i=strlen(b);i<16;i++)b[i]=' ';

  static char oldA[17]={0},oldB[17]={0};

  // Update only changed runs; service serial between LCD characters.
  for(uint8_t row=0;row<2;row++){
    char* next=row?b:a;
    char* old=row?oldB:oldA;
    bool positioned=false;
    for(uint8_t i=0;i<16;i++){
      if(next[i]==old[i]){positioned=false;continue;}
      if(!positioned){lcd.setCursor(i,row);positioned=true;}
      lcd.write((uint8_t)next[i]);
      old[i]=next[i];
      pumpSerial();
    }
  }
}

void setup(){
  Serial.begin(BAUD);

  pinMode(6,INPUT_PULLUP);
  pinMode(7,INPUT_PULLUP);
  pinMode(8,INPUT_PULLUP);
  pinMode(IR,INPUT_PULLUP);
  pinMode(A1,OUTPUT);digitalWrite(A1,LOW);pinMode(A4,INPUT);
  PCMSK1 |= _BV(PCINT12); PCIFR = _BV(PCIF1); PCICR |= _BV(PCIE1);

  pinMode(RED,OUTPUT);
  pinMode(GREEN,OUTPUT);
  pinMode(BLUE,OUTPUT);
  digitalWrite(RED,HIGH); digitalWrite(GREEN,HIGH); digitalWrite(BLUE,HIGH);
  OCR0A=0; TIFR0=_BV(OCF0A)|_BV(OCF0B);
  TIMSK0|=_BV(OCIE0A);
  pinMode(BUZZER,OUTPUT);

  digitalWrite(BUZZER,LOW);

  lcd.begin(16,2);
  lcd.print(F("DUINOEMBER P052"));

  stateStart=millis();
  simClock=millis();
}

void loop(){
  serviceSonar();
  processInput();
  pumpSerial();

  uint32_t now=millis();

  uint32_t due=(now-simClock)/20;

  if(due>4){
    missedTicks+=due-4;
    simClock+=(due-4)*20;
    due=4;
  }

  while(due--){
    simClock+=20;
    simTicks++;
    simulate(simClock);
    serviceSonar();
    processInput();
    pumpSerial();
  }

  now=millis();
  pumpSerial();
  hardware(now);
  pumpSerial();

  if(connected&&now-lastInput>3000){
    connected=false;
    firstInput=true;
    inputMask=0;
  }

  if(connected&&txPos>=txLength&&
     micros()-previousFrame>=40000UL){

    previousFrame=micros();
    buildFrame();
    pumpSerial();
  }
}
