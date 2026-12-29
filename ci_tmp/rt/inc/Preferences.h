#pragma once
#include <cstdio>
#include <cstdlib>
struct Preferences{ void begin(const char*,bool){} // flash = a file, so that a restarted ESP32 finds its last pose
 size_t getBytes(const char*,void*b,size_t n){ const char*f=getenv("NVS"); FILE*h=f?fopen(f,"rb"):0; if(!h) return 0; size_t k=fread(b,1,n,h); fclose(h); return k;} void putBytes(const char*,const void*b,size_t n){ const char*f=getenv("NVS"); FILE*h=f?fopen(f,"wb"):0; if(h){ fwrite(b,1,n,h); fclose(h);} } };
