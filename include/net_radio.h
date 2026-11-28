#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <AudioGeneratorMP3.h>
#include <AudioFileSourceICYStream.h>
#include <AudioFileSourceBuffer.h>
#include <AudioOutputI2S.h>
#include <atomic>
#include <new>
// All streaming resources are owned by one task. UI only reads atomic status.
namespace NetRadio {
  enum State { IDLE, CONNECTING, OPENING, PLAYING, FAILED, STOPPING };
  static std::atomic<int> state{IDLE}, gain{25};
  static std::atomic<bool> busy{false}, stop{false};
  static String ssid, password, url;
  static const char* status() {
    switch(state.load()) {
      case CONNECTING:return "Connecting WiFi"; case OPENING:return "Opening MP3 stream";
      case PLAYING:return "Playing internet radio"; case FAILED:return "Stream/WiFi error";
      case STOPPING:return "Stopping..."; default:return "Stopped";
    }
  }
  static void task(void*) {
    AudioFileSourceICYStream *source=nullptr; AudioFileSourceBuffer *buffer=nullptr;
    AudioGeneratorMP3 *mp3=nullptr; AudioOutputI2S *out=nullptr;
    bool ok=false, failure=false;
    WiFi.persistent(false); WiFi.mode(WIFI_STA);
    if(WiFi.status()!=WL_CONNECTED || WiFi.SSID()!=ssid) WiFi.begin(ssid.c_str(),password.c_str());
    uint32_t start=millis();
    while(!stop.load()&&WiFi.status()!=WL_CONNECTED&&millis()-start<20000) vTaskDelay(pdMS_TO_TICKS(50));
    if(!stop.load()&&WiFi.status()==WL_CONNECTED) {
      state.store(OPENING); Serial.printf("NET IP %s free heap %u\n",WiFi.localIP().toString().c_str(),ESP.getFreeHeap());
      source=new(std::nothrow) AudioFileSourceICYStream();
      if(source&&source->open(url.c_str())&&!stop.load()) {
        buffer=new(std::nothrow) AudioFileSourceBuffer(source,8192);
        mp3=new(std::nothrow) AudioGeneratorMP3();
        out=new(std::nothrow) AudioOutputI2S(0,AudioOutputI2S::EXTERNAL_I2S,6);
        if(out&&buffer&&mp3) {
          out->SetPinout(16,17,22); out->SetOutputModeMono(true); out->SetGain(gain.load()/100.0f);
          ok=mp3->begin(buffer,out);
        }
      }
      if(ok&&!stop.load()) {
        state.store(PLAYING);
        while(!stop.load()&&WiFi.status()==WL_CONNECTED&&mp3->isRunning()) {
          out->SetGain(gain.load()/100.0f);
          if(!mp3->loop()) break;
          vTaskDelay(1);
        }
      }
      failure=!stop.load();
    } else failure=!stop.load();
    if(mp3&&mp3->isRunning()) mp3->stop();
    delete mp3; if(out){out->stop();delete out;} delete buffer; delete source;
    for(int p:{16,17,22}) {pinMode(p,OUTPUT); digitalWrite(p,LOW); pinMode(p,INPUT);}
    WiFi.disconnect(false); WiFi.mode(WIFI_OFF);
    state.store(failure?FAILED:IDLE); busy.store(false); vTaskDelete(nullptr);
  }
  static bool start() {
    if(busy.load()||!ssid.length()||!url.startsWith("http://"))return false;
    stop.store(false); state.store(CONNECTING); busy.store(true);
    if(xTaskCreatePinnedToCore(task,"netradio",8192,nullptr,1,nullptr,0)!=pdPASS) {
      busy.store(false);state.store(FAILED);return false;
    }
    return true;
  }
  static void requestStop() {if(busy.load()){stop.store(true);state.store(STOPPING);}}
}
