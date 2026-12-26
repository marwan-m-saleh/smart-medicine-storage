// Smart Medicine Storage Monitoring System | ESP32 DevKit v1
// Simulation only. Educational thresholds, no medical certification.
// The same control and formatting code runs in tests/native.cpp.
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#ifndef HOST_TEST
#include <Arduino.h>
#include <Wire.h>
#include <DHT.h>
#include <LiquidCrystal_I2C.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <esp_http_client.h>
#include <esp_crt_bundle.h>
#include <time.h>
#endif

constexpr char NODE[] = "fridge-36a47638";
constexpr uint8_t DHT_PIN=27, DOOR_PIN=4, GREEN_PIN=25, RED_PIN=26,
                  YELLOW_PIN=32, BUZZER_PIN=23, RELAY_PIN=13;
constexpr uint32_t SAMPLE_MS=2000, CLOUD_MS=20000, DOOR_MS=10000, DEBOUNCE_MS=40;
constexpr float LOW_C=2, HIGH_C=8, STOP_C=5;
enum Alarm : uint8_t { COLD=1, HOT=2, DOOR=4, FAULT=8 };

struct Window {
  uint16_t n=0;
  float sum=0, lo=0, hi=0;
  uint8_t seen=0;
  bool doorSeen=false;
  void add(float t) {
    if (!n || t<lo) lo=t;
    if (!n || t>hi) hi=t;
    sum+=t;
    ++n;
  }
  float mean() const { return n ? sum/n : NAN; }
};

struct Door {
  bool open=false, candidate=false;
  uint32_t changed=0, opened=0;
  void scan(bool raw, uint32_t now) {
    if (raw!=candidate) { candidate=raw; changed=now; }
    if (open!=candidate && now-changed>=DEBOUNCE_MS) {
      open=candidate;
      if (open) opened=now;
    }
  }
  bool late(uint32_t now) const { return open && now-opened>DOOR_MS; }
};

// Snapshots cross task boundaries by value. No pointers to mutable buffers.
struct Frame {
  uint32_t ms=0;
  float raw=NAN, t=NAN, rh=NAN, smooth=NAN, eta=NAN;
  bool model=false, valid=false, open=false, cooling=false, warming=false;
  uint8_t alarms=0;
  Window window;
  const char* mode() const { return model ? "model" : "manual"; }
  const char* advice() const {
    if (alarms & FAULT) return "check_sensor";
    if (alarms & COLD) return "check_low_temperature";
    if (open && ((alarms & DOOR) || (alarms & HOT))) return "close_door";
    if (warming) return "inspect_cooling";
    if (alarms & HOT) return "watch_cooling";
    return "monitor";
  }
  const char* diagnosis() const {
    if (alarms & FAULT) return "invalid_sensor_pair";
    if (alarms & COLD) return "below_range";
    if (open && (alarms & HOT)) return "possible_warm_air";
    if (warming) return "rising_despite_cooling";
    if (alarms & DOOR) return "door_timeout";
    return "none";
  }
  // Always emit JSON numbers or null, never bare NaN.
  static const char* number(float x, char* buf) {
    if (!isfinite(x)) return "null";
    snprintf(buf,20,"%.2f",x);
    return buf;
  }
  bool json(char* buf,size_t cap,unsigned seconds) const {
    char v[8][20];
    int size=snprintf(buf,cap,
      "{\"id\":\"%s\",\"ms\":%lu,\"mode\":\"%s\",\"valid\":%d,"
      "\"rawC\":%s,\"tempC\":%s,\"rh\":%s,\"filteredC\":%s,"
      "\"door\":%d,\"cool\":%d,\"mask\":%u,\"seen\":%u,\"doorSeen\":%d,"
      "\"n\":%u,\"avg\":%s,\"min\":%s,\"max\":%s,\"etaSec\":%s,"
      "\"diagnosis\":\"%s\",\"advice\":\"%s\",\"interval\":%u}",
      NODE,(unsigned long)ms,mode(),valid,number(raw,v[0]),number(t,v[1]),
      number(rh,v[2]),number(smooth,v[3]),open,cooling,unsigned(alarms),
      unsigned(window.seen),window.doorSeen,unsigned(window.n),
      number(window.mean(),v[4]),number(window.n?window.lo:NAN,v[5]),
      number(window.n?window.hi:NAN,v[6]),number(eta,v[7]),diagnosis(),advice(),seconds);
    return size>0 && size<(int)cap;
  }
  bool cloudForm(char* out,size_t cap) const {
    char current[64]="", stats[96]="", sensor[20];
    if (valid) snprintf(current,sizeof current,"field1=%.2f&field2=%.2f&",t,rh);
    if (window.n) snprintf(stats,sizeof stats,"&field6=%.2f&field7=%.2f&field8=%.2f",
                          window.mean(),window.lo,window.hi);
    int size=snprintf(out,cap,
      "%sfield3=%d&field4=%d&field5=%u%s&status=mode_%s_raw%s_now%u_n%u_doorSeen%d_ms%lu",
      current,open,cooling,unsigned(window.seen|alarms),stats,mode(),number(raw,sensor),
      unsigned(alarms),unsigned(window.n),window.doorSeen,(unsigned long)ms);
    return size>0 && size<(int)cap;
  }
  void display(char* top,char* bottom) const {
    if (valid) snprintf(top,17,"%c%5.1fC RH%3.0f%%",model?'A':'M',t,rh);
    else snprintf(top,17,"%c SENSOR FAULT",model?'A':'M');
    const char* state=(alarms&FAULT)?"FAULT":(alarms&COLD)?"LOW":(alarms&HOT)?"HIGH":"OK";
    const char* door=(alarms&DOOR)?"DOOR!":open?"OPEN":"SHUT";
    snprintf(bottom,17,"%-5s %s C:%d",state,door,cooling);
  }
};

struct Controller {
  Door door;
  Frame f;
  Window report,cloud;
  uint32_t sampleTime=0,reportTime=0,cloudTime=0;
  bool haveModel=false;
  float modeled=9.5f;
  float history[4]={};
  uint32_t stamps[4]={};
  unsigned count=0;

  void track(uint32_t now) {
    f.ms=now;
    f.open=door.open;
    f.alarms=!f.valid ? FAULT : f.t<LOW_C ? COLD : f.t>HIGH_C ? HOT : 0;
    if (door.late(now)) f.alarms |= DOOR;
    report.seen|=f.alarms;
    cloud.seen|=f.alarms;
    report.doorSeen|=f.open;
    cloud.doorSeen|=f.open;
  }
  void scan(bool rawOpen,uint32_t now) {
    door.scan(rawOpen,now);
    track(now);
  }
  void trend(uint32_t now,bool previouslyCooling) {
    f.eta=NAN;
    f.warming=false;
    if (!f.valid || previouslyCooling!=f.cooling || now-sampleTime>2*SAMPLE_MS) count=0;
    if (!f.valid) return;
    if (count==4) {
      for(int i=0;i<3;i++) { history[i]=history[i+1]; stamps[i]=stamps[i+1]; }
      count=3;
    }
    history[count]=f.t;
    stamps[count++]=now;
    if (count<4 || stamps[3]==stamps[0]) return;
    for (int i=1;i<4;i++) if (history[i]<=history[i-1]) return;
    float slope=(history[3]-history[0])*1000.0f/(stamps[3]-stamps[0]);
    if (slope<0.01f) return;
    f.warming=f.cooling;
    if (!f.cooling && f.t>=LOW_C && f.t<HIGH_C) f.eta=(HIGH_C-f.t)/slope;
  }
  void sample(float raw,float rh,uint32_t now,bool model) {
    bool wasCooling=f.cooling;
    if (model!=f.model) {
      // Never put modeled and manual temperatures into one summary.
      report=Window{}; cloud=Window{};
      reportTime=cloudTime=now;
      f.model=model; f.cooling=false; f.smooth=NAN;
      count=0; haveModel=false;
    }
    bool valid=isfinite(raw) && raw>=-40 && raw<=80 && isfinite(rh) && rh>=0 && rh<=100;
    if (!valid) {
      f.raw=f.rh=f.t=f.smooth=NAN;
      f.cooling=false;
    } else {
      f.raw=raw; f.rh=rh;
      if (model) {
        if (!haveModel) { modeled=9.5f; haveModel=true; }
        else if (f.valid) {
          // Classroom speed, in degrees C per second. No DHT slider is modified.
          float dt=fminf((now-sampleTime)/1000.0f,4.0f);
          float rate=f.cooling ? -0.25f : (door.open ? 0.30f : 0.125f);
          modeled=fmaxf(3.0f,fminf(22.0f,modeled+dt*rate));
        }
      }
      f.t=model ? modeled : raw;
      if (f.t>HIGH_C) f.cooling=true;
      if (f.t<=STOP_C) f.cooling=false;
      // EMA is for display/telemetry only. Extremes go straight to the controller.
      f.smooth=isfinite(f.smooth) ? 0.75f*f.smooth+0.25f*f.t : f.t;
      cloud.add(f.t); report.add(f.t);
    }
    f.valid=valid;
    trend(now,wasCooling);
    sampleTime=now;
    track(now);
  }
  Frame take(bool forCloud,uint32_t now) {
    Frame result=f;
    Window& w=forCloud?cloud:report;
    result.window=w;
    w=Window{};
    (forCloud?cloudTime:reportTime)=now;
    return result;
  }
  Frame latest() const { Frame x=f; x.window=report; return x; }
  unsigned toneHz(uint32_t now) const {
    if (f.alarms&FAULT) return now%600<300 ? 950:0;
    if (f.alarms&(COLD|HOT)) return now%1000<250 ? 1750:0;
    if (f.alarms&DOOR) return now%1500<130 ? 2400:0;
    return 0;
  }
};

// Accept only a single field with a status request or canonical unsigned seconds.
// Return -1 for invalid, 0 for a status request, otherwise the interval.
int parseRequest(const uint8_t* data,size_t len) {
  char s[64]; size_t j=0;
  if (!len || len>=sizeof s) return -1;
  for (size_t i=0;i<len;i++) {
    char c=data[i];
    if (c==' ' || c=='\t' || c=='\r' || c=='\n') continue;
    if (c<33 || c>126) return -1;
    if (i && c>='0' && c<='9' && j && s[j-1]>='0' && s[j-1]<='9'
          && (data[i-1]<'0' || data[i-1]>'9')) return -1;
    s[j++]=c;
  }
  s[j]=0;
  // Quoted fields may not contain blanks.
  bool inString=false;
  for (size_t i=0;i<len;i++) {
    if (data[i]=='"') inString=!inString;
    if (inString && data[i]<=32) return -1;
  }
  if (!strcmp(s,"{\"get\":\"status\"}")) return 0;
  const char prefix[]="{\"interval\":";
  size_t start=sizeof(prefix)-1;
  if (j<start+2 || j>start+4 || strncmp(s,prefix,start) || s[j-1]!='}' || s[start]=='0') return -1;
  int n=0;
  for (size_t i=start;i<j-1;i++) {
    if (s[i]<'0'||s[i]>'9') return -1;
    n=n*10+s[i]-'0';
  }
  return n>=4 && n<=120 ? n:-1;
}

bool accepted(int httpCode,const char* body) {
  if (httpCode!=200 || *body<'1' || *body>'9') return false;
  while (*body>='0' && *body<='9') ++body;
  while (*body=='\r' || *body=='\n') ++body;
  return !*body;
}

#ifndef HOST_TEST
#include <atomic>
DHT sensor(DHT_PIN,DHT22);
LiquidCrystal_I2C lcd(0x27,16,2);
Controller controller;
QueueHandle_t snapshots,events,summaries,uploads,newKey;
std::atomic<bool> probeRequested{false};
std::atomic<unsigned> intervalSec{10};
std::atomic<bool> wifiEnabled{true}, mqttEnabled{true}, brokerUp{false}, cloudReady{false};
bool autoMode=false, injectFault=false;
const char* ROOT="medicine-storage/fridge-36a47638/";
WiFiClient socketClient;
PubSubClient mqtt(socketClient);
char commandTopic[96],statusTopic[96];

bool publishFrame(const char* name, const Frame& f, bool retained) {
  char topic[96], json[580];
  snprintf(topic,sizeof topic,"%s%s",ROOT,name);
  if (!f.json(json,sizeof json,intervalSec.load())) return false;
  bool ok=mqtt.publish(topic,json,retained);
  Serial.printf("[MQTT %s] %s %s\n",ok?"sent":"failed",name,json);
  return ok;
}

void onCommand(char* topic,byte* payload,unsigned int length) {
  if (strcmp(topic,commandTopic)) return;
  int cmd=parseRequest(payload,length);
  if (cmd>0) intervalSec.store((unsigned)cmd);
  char ack[96], target[96];
  snprintf(target,sizeof target,"%sack",ROOT);
  snprintf(ack,sizeof ack,"{\"ok\":%s,\"interval\":%u,\"action\":\"%s\"}",
           cmd<0?"false":"true",intervalSec.load(),cmd<0?"rejected":cmd?"configured":"status");
  bool ok=mqtt.publish(target,ack);
  Serial.printf("[ACK %s] %s\n",ok?"sent":"failed",ack);
  Frame f;
  if (cmd>=0 && xQueuePeek(snapshots,&f,0)==pdTRUE) publishFrame("status",f,true);
}

void mqttWorker(void*) {
  snprintf(commandTopic,sizeof commandTopic,"%scommands",ROOT);
  snprintf(statusTopic,sizeof statusTopic,"%sstatus",ROOT);
  mqtt.setServer("broker.hivemq.com",1883);
  mqtt.setCallback(onCommand);
  mqtt.setSocketTimeout(3);
  mqtt.setKeepAlive(25);
  if (!mqtt.setBufferSize(768)) Serial.println("[MQTT] buffer allocation failed");
  uint32_t lastTry=millis()-5000;
  bool online=false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(20));
    if (WiFi.status()!=WL_CONNECTED || !mqttEnabled.load()) {
      if (online) {
        if (WiFi.status()==WL_CONNECTED) {
          mqtt.publish(statusTopic,"{\"online\":false}",true);
          mqtt.disconnect();
        } else socketClient.stop();
        online=false;
        Serial.println("[MQTT] paused");
      }
      brokerUp=false;
      continue;
    }
    Frame f;
    if (!mqtt.connected()) {
      if (online) Serial.println("[MQTT] connection lost");
      online=false; brokerUp=false;
      if (millis()-lastTry<5000) continue;
      lastTry=millis();
      if (!mqtt.connect(NODE,statusTopic,0,true,"{\"online\":false}")) {
        Serial.printf("[MQTT] connect failed rc=%d\n",mqtt.state());
        continue;
      }
      if (!mqtt.subscribe(commandTopic)) { mqtt.disconnect(); continue; }
      online=true; brokerUp=true;
      Serial.printf("[MQTT] connected and subscribed %s\n",commandTopic);
      if (xQueuePeek(snapshots,&f,0)==pdTRUE) publishFrame("status",f,true);
    }
    if (!mqtt.loop()) { brokerUp=false; continue; }
    if (xQueuePeek(events,&f,0)==pdTRUE) {
      if (!publishFrame("alerts",f,false)) { socketClient.stop(); continue; }
      xQueueReceive(events,&f,0);
      if (xQueuePeek(snapshots,&f,0)==pdTRUE) publishFrame("status",f,true);
    }
    if (xQueueReceive(summaries,&f,0)==pdTRUE) publishFrame("telemetry",f,false);
  }
}

// A valid ThingSpeak /update body is a positive entry number. Never log the key.
struct Reply { char body[32]={}; size_t used=0; bool tooLong=false; };
esp_err_t collectReply(esp_http_client_event_t* e) {
  if (e->event_id==HTTP_EVENT_ON_DATA && e->data_len>0) {
    Reply* r=(Reply*)e->user_data;
    if (r->used+e->data_len>=sizeof r->body) r->tooLong=true;
    else {
      memcpy(r->body+r->used,e->data,e->data_len);
      r->used+=e->data_len;
      r->body[r->used]=0;
    }
  }
  return ESP_OK;
}

bool postWindow(const Frame& f,const char* key,bool probe) {
#if defined(CONFIG_MBEDTLS_CERTIFICATE_BUNDLE) && CONFIG_MBEDTLS_CERTIFICATE_BUNDLE
  char body[320];
  if (!f.cloudForm(body,sizeof body)) return false;
  Reply reply;
  esp_http_client_config_t cfg={};
  cfg.url=probe?"https://api.thingspeak.com/channels/9/fields/1/last.txt":"https://api.thingspeak.com/update";
  cfg.method=probe?HTTP_METHOD_GET:HTTP_METHOD_POST;
  cfg.timeout_ms=6500;
  cfg.disable_auto_redirect=true;
  cfg.crt_bundle_attach=esp_crt_bundle_attach;
  cfg.user_data=&reply;
  cfg.event_handler=collectReply;
  esp_http_client_handle_t http=esp_http_client_init(&cfg);
  if (!http) { Serial.println("[TS] HTTPS init failed"); return false; }
  if (!probe) {
    esp_http_client_set_header(http,"Content-Type","application/x-www-form-urlencoded");
    esp_http_client_set_header(http,"THINGSPEAKAPIKEY",key);
    esp_http_client_set_post_field(http,body,strlen(body));
  }
  esp_err_t result=esp_http_client_perform(http);
  int code=esp_http_client_get_status_code(http);
  bool ok=result==ESP_OK && !reply.tooLong && accepted(code,reply.body);
  if (probe) {
    Serial.printf("[TS read only] HTTP=%d TLS transport=%s (no write)\n",code,esp_err_to_name(result));
    esp_http_client_cleanup(http);
    return result==ESP_OK && code==200;
  }
  Serial.printf("[TS] HTTP=%d result=%s entry=%s %s\n",code,esp_err_to_name(result),
                ok?reply.body:"REJECTED",body);
  esp_http_client_cleanup(http);
  return ok;
#else
  Serial.println("[TS] No trusted CA bundle in this ESP32 build. Upload blocked.");
  return false;
#endif
}

void cloudWorker(void*) {
  char key[33]={};
  uint32_t lastAttempt=millis()-CLOUD_MS;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(100));
    if (xQueueReceive(newKey,key,0)==pdTRUE) {
      cloudReady=key[0]!=0;
      Serial.println(key[0]?"[TS] key in RAM":"[TS] key cleared");
    }
    if (probeRequested.load() && WiFi.status()==WL_CONNECTED) {
      probeRequested=false;
      if (time(nullptr)<1700000000) Serial.println("[TS] time not synced yet, retry probe");
      else postWindow(Frame{},nullptr,true);
    }
    if (!key[0] || WiFi.status()!=WL_CONNECTED || millis()-lastAttempt<CLOUD_MS) continue;
    Frame f;
    if (xQueuePeek(uploads,&f,0)!=pdTRUE) continue;
    if (time(nullptr)<1700000000) {
      Serial.println("[TS] waiting for network time for TLS");
      lastAttempt=millis();
      continue;
    }
    if (xQueueReceive(uploads,&f,0)==pdTRUE) {
      lastAttempt=millis();
      if (!postWindow(f,key,false)) Serial.println("[TS] failed, will send next available window");
    }
  }
}

void manageWiFi(uint32_t now) {
  static bool up=false, enabled=false;
  static uint32_t tried=0;
  if (!wifiEnabled.load()) {
    if (enabled) { WiFi.disconnect(); Serial.println("[WiFi] paused by demo"); }
    enabled=false; up=false;
    return;
  }
  bool connected=WiFi.status()==WL_CONNECTED;
  if (connected!=up) {
    up=connected;
    Serial.println(up?"[WiFi] connected":"[WiFi] link lost");
    if (up) configTime(0,0,"pool.ntp.org","time.google.com");
  }
  if (!connected && (!enabled || now-tried>=15000)) {
    tried=now; enabled=true;
    Serial.println("[WiFi] connecting");
    WiFi.begin("Wokwi-GUEST","",6);
  }
}

void wifiWorker(void*) {
  for (;;) {
    manageWiFi(millis());
    vTaskDelay(pdMS_TO_TICKS(200));
  }
}

void consoleLine(const char* line) {
  if (!strcmp(line,"auto")) autoMode=true;
  else if (!strcmp(line,"manual")) autoMode=false;
  else if (!strcmp(line,"fault")) injectFault=true;
  else if (!strcmp(line,"recover")) injectFault=false;
  else if (!strcmp(line,"offline")) wifiEnabled=false;
  else if (!strcmp(line,"online")) wifiEnabled=true;
  else if (!strcmp(line,"probe")) probeRequested=true;
  else if (!strcmp(line,"pause")) mqttEnabled=false;
  else if (!strcmp(line,"resume")) mqttEnabled=true;
  else if (!strncmp(line,"key ",4) || !strcmp(line,"clear")) {
    char k[33]={};
    if (line[0]=='k') {
      size_t n=strlen(line+4);
      if (n<12 || n>32 || strspn(line+4,"0123456789abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ")!=n) {
        Serial.println("[TS] invalid key format"); return;
      }
      memcpy(k,line+4,n);
    }
    xQueueOverwrite(newKey,k);
    memset(k,0,sizeof k);
    return;
  } else if (strcmp(line,"status")) {
    Serial.println("Use manual/auto, fault/recover, offline/online, pause/resume, status, probe, key <write key>, clear");
    return;
  }
  Serial.printf("[local] requested=%s faultTest=%d wifi=%d mqtt=%d keySet=%d interval=%us\n",
    autoMode?"model":"manual",injectFault,WiFi.status()==WL_CONNECTED,brokerUp.load(),cloudReady.load(),intervalSec.load());
}

void consoleInput() {
  static char line[48]={};
  static size_t n=0;
  static bool overflow=false;
  for (int budget=48;budget>0 && Serial.available();--budget) {
    char c=Serial.read();
    if (c=='\n' || c=='\r') {
      if (n && !overflow) consoleLine(line);
      memset(line,0,sizeof line); n=0; overflow=false;
    } else if (n<sizeof(line)-1 && c>=32 && c<=126) line[n++]=c;
    else overflow=true;
  }
}

void indicators(uint32_t now) {
  static unsigned lastTone=0;
  static uint32_t refreshed=0;
  const Frame& f=controller.f;
  digitalWrite(GREEN_PIN,f.valid && !f.alarms);
  digitalWrite(RED_PIN,(f.alarms&(HOT|COLD|FAULT))!=0);
  digitalWrite(YELLOW_PIN,(f.alarms&DOOR)!=0);
  digitalWrite(RELAY_PIN,f.cooling?HIGH:LOW);
  unsigned hz=controller.toneHz(now);
  if (hz!=lastTone) {
    if (hz) tone(BUZZER_PIN,hz); else noTone(BUZZER_PIN);
    lastTone=hz;
  }
  if (now-refreshed>=250) {
    refreshed=now;
    char a[17],b[17];
    f.display(a,b);
    char row[17];
    snprintf(row,sizeof row,"%-16s",a); lcd.setCursor(0,0); lcd.print(row);
    snprintf(row,sizeof row,"%-16s",b); lcd.setCursor(0,1); lcd.print(row);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(DOOR_PIN,INPUT_PULLUP);
  pinMode(RELAY_PIN,OUTPUT); digitalWrite(RELAY_PIN,LOW);
  pinMode(GREEN_PIN,OUTPUT); pinMode(RED_PIN,OUTPUT); pinMode(YELLOW_PIN,OUTPUT);
  pinMode(BUZZER_PIN,OUTPUT);
  Wire.begin(21,22); lcd.init(); lcd.backlight(); lcd.print("Reading DHT22");
  sensor.begin();
  snapshots=xQueueCreate(1,sizeof(Frame)); events=xQueueCreate(12,sizeof(Frame));
  summaries=xQueueCreate(1,sizeof(Frame)); uploads=xQueueCreate(1,sizeof(Frame));
  newKey=xQueueCreate(1,33);
  WiFi.mode(WIFI_STA); WiFi.setAutoReconnect(false);
  Serial.printf("Ready: %s# | 115200 baud | type help\n",ROOT);
  controller.sampleTime=millis()-SAMPLE_MS;
  controller.reportTime=controller.cloudTime=millis()-SAMPLE_MS/2;
  if (xTaskCreate(wifiWorker,"wifi",4096,nullptr,1,nullptr)!=pdPASS) Serial.println("[WiFi] task failed");
  if (xTaskCreate(mqttWorker,"mqtt",6144,nullptr,1,nullptr)!=pdPASS) Serial.println("[MQTT] task failed");
  if (xTaskCreate(cloudWorker,"https",12288,nullptr,1,nullptr)!=pdPASS) Serial.println("[TS] task failed");
}

void loop() {
  static uint8_t previous=0;
  static bool previousDoor=false;
  static uint32_t lastLoop=0, worstGap=0;
  consoleInput();
  uint32_t now=millis();
  if (lastLoop && now-lastLoop>worstGap) worstGap=now-lastLoop;
  lastLoop=now;
  controller.door.scan(digitalRead(DOOR_PIN)==HIGH,now);
  bool due=now-controller.sampleTime>=SAMPLE_MS;
  if (due) {
    float t=sensor.readTemperature(), rh=sensor.readHumidity();
    controller.sample(injectFault?NAN:t,rh,now,autoMode);
  } else controller.track(now);
  indicators(now);
  Frame f=controller.latest();
  if (due || previous!=f.alarms || previousDoor!=f.open) {
    xQueueOverwrite(snapshots,&f);
    Serial.printf("[%lu] %s raw=%.1f effective=%.2f RH=%.1f door=%d cool=%d mask=%u maxGapMs=%lu\n",
      (unsigned long)now,f.mode(),f.raw,f.t,f.rh,f.open,f.cooling,unsigned(f.alarms),(unsigned long)worstGap);
    previousDoor=f.open;
  }
  if (previous!=f.alarms) {
    if (xQueueSend(events,&f,0)!=pdTRUE) Serial.println("[MQTT] alert buffer full, check status");
    previous=f.alarms;
  }
  if (now-controller.reportTime>=1000UL*intervalSec.load()) {
    Frame msg=controller.take(false,now);
    xQueueOverwrite(summaries,&msg);
  }
  if (now-controller.cloudTime>=CLOUD_MS) {
    Frame msg=controller.take(true,now);
    xQueueOverwrite(uploads,&msg);
    Serial.printf("[window] %s n=%u mean=%.2f min=%.2f max=%.2f seen=%u\n",msg.mode(),
       unsigned(msg.window.n),msg.window.mean(),msg.window.n?msg.window.lo:NAN,
       msg.window.n?msg.window.hi:NAN,unsigned(msg.window.seen));
  }
  delay(5); // yield to system tasks between switch scans
}
#endif
