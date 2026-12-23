// SPDX-License-Identifier: GPL-3.0-or-later
// The receiver's settings menu on the radio (the ELRS Lua script, "Other devices"), CRSF parameter protocol as in ExpressLRS' CRSFEndpoint.cpp.
// Everything here runs in the serial task (serial_port.h). Also builds on a PC (tests/), with menu_get() and menu_set() replaced.
#pragma once
#include <stdint.h>
#include <string.h>
#include "crsf_frame.h"
enum { M_PROTO=1, M_FAILSAFE, M_TARGET, M_SOURCE, M_TEAM, M_TEAM_CH, M_TEAM_POS, M_OUT, M_OUT_N, M_OUT_PAD, M_OUT_CH, M_OUT_INV, M_OUT_ARM, M_OUT_FS, M_OUT_POS, M_STORE, M_BIND, M_MODEL, M_VERSION, M_END };
enum { T_U8=0, T_U16=2, T_SELECT=9, T_FOLDER=11, T_INFO=12, T_COMMAND=13 };
static const struct { uint8_t type, parent; uint16_t lo, hi; const char *name, *opts; } menu[M_END] = {
    [0]={T_FOLDER,0,0,0,"",""},
    [M_PROTO]={T_SELECT,0,0,10,"Protocol","CRSF;Inverted CRSF;SBUS;Inverted SBUS;SUMD;DJI RS Pro;HoTT Telemetry;MAVLink;DisplayPort;GPS;Off"},
    [M_FAILSAFE]={T_SELECT,0,0,1,"SBUS failsafe","No Pulses;Last Pos"},
    [M_TARGET]={T_U8,0,1,255,"Target SysID",""}, [M_SOURCE]={T_U8,0,1,255,"Source SysID",""},
    [M_TEAM]={T_FOLDER,0,0,0,"Team Race",""},
    [M_TEAM_CH]={T_SELECT,M_TEAM,0,10,"Channel","AUX2;AUX3;AUX4;AUX5;AUX6;AUX7;AUX8;AUX9;AUX10;AUX11;AUX12"},
    [M_TEAM_POS]={T_SELECT,M_TEAM,0,7,"Position","Disabled;1/Low;2;3;Mid;4;5;6/High"},
    [M_OUT]={T_FOLDER,0,0,0,"Outputs",""},
    [M_OUT_N]={T_U8,M_OUT,1,4,"Output",""},
    [M_OUT_PAD]={T_SELECT,M_OUT,0,9,"Pad","Off;D0;D1;D2;D3;D4;D5;D8;D9;D10"},
    [M_OUT_CH]={T_U8,M_OUT,1,16,"Input Ch",""},
    [M_OUT_INV]={T_SELECT,M_OUT,0,1,"Invert","Off;On"},
    [M_OUT_ARM]={T_SELECT,M_OUT,0,1,"Only armed","Off;On"},
    [M_OUT_FS]={T_SELECT,M_OUT,0,1,"Failsafe","No Pulses;Set Position"},
    [M_OUT_POS]={T_U16,M_OUT,880,2120,"Failsafe Pos",""},
    [M_STORE]={T_SELECT,0,0,3,"Bind Storage","Persistent;Volatile;Returnable;Administered"},
    [M_BIND]={T_COMMAND,0,0,6,"Enter Bind Mode",""},
    [M_MODEL]={T_INFO,0,0,0,"Model Id",""},
    [M_VERSION]={T_INFO,0,0,0,"ESP32 SDR receiver","GPL-3.0"},
};
static int menu_get(int id);                    // present value
static bool menu_hidden(int id);
static bool menu_set(int id, int v);            // checked against lo and hi already
static void menu_send(const uint8_t *f, int n); // to whoever asked
static uint8_t menu_step;                       // 0 idle, 2 busy (3 would ask the user to confirm)
static uint8_t *menu_text(uint8_t *to, const char *s) { const size_t n=strlen(s)+1; memcpy(to,s,n); return to+n; }
static void menu_frame(uint8_t type, uint8_t to, const uint8_t *body, int n) {
    uint8_t f[64]; f[0]=0xC8; f[1]=(uint8_t)(n+4); f[2]=type; f[3]=to; f[4]=0xEC; memcpy(f+5,body,(size_t)n); f[5+n]=crsf_crc8(f+2,(unsigned)n+3); menu_send(f,n+6);
}
static void menu_entry(uint8_t to, int id, unsigned part) {       // one setting, in parts of 56 bytes
    static uint8_t b[200]; uint8_t *p=b+2; const int v=menu_get(id), type=menu[id].type;
    b[0]=menu[id].parent; b[1]=(uint8_t)(type | (menu_hidden(id) ? 128 : 0)); p=menu_text(p,id==M_BIND && v==2 ? "Return Model" : menu[id].name);
    if (type==T_SELECT) { p=menu_text(p,menu[id].opts); *p++=(uint8_t)v; *p++=0; *p++=(uint8_t)menu[id].hi; *p++=0; p=menu_text(p,""); }
    else if (type==T_U8) { *p++=(uint8_t)v; *p++=(uint8_t)menu[id].lo; *p++=(uint8_t)menu[id].hi; *p++=0; p=menu_text(p,""); }
    else if (type==T_U16) { const int w[4]={v,menu[id].lo,menu[id].hi,0}; for (int k=0; k<4; k++) { *p++=(uint8_t)(w[k]>>8); *p++=(uint8_t)w[k]; } p=menu_text(p,"us"); }
    else if (type==T_FOLDER) { for (int k=1; k<M_END; k++) if (menu[k].parent==id) *p++=(uint8_t)k; *p++=0xFF; }
    else if (type==T_COMMAND) { *p++=menu_step; *p++=200; p=menu_text(p,menu_step ? "Entering..." : ""); }
    else if (id==M_MODEL && v!=255) { char s[4]; int n=0; if (v>9) s[n++]=(char)('0'+v/10); s[n++]=(char)('0'+v%10); s[n]=0; p=menu_text(p,s); }
    else p=menu_text(p,id==M_MODEL ? "Off" : menu[id].opts);
    const unsigned size=(unsigned)(p-b), parts=(size+55)/56; if (part>=parts) return;
    const unsigned n=size-part*56<56 ? size-part*56 : 56; uint8_t f[58]={(uint8_t)id,(uint8_t)(parts-1-part)}; memcpy(f+2,b+part*56,n); menu_frame(0x2B,to,f,(int)n+2);
}
static void menu_message(const uint8_t *m, int len) {             // a checked frame, len bytes: 0xC8 length type to from ... checksum
    const uint8_t type=m[2], from=m[4]; const int n=len-6;        // n bytes of contents
    if (type==0x28) {                                             // who is there?
        static const char name[]="ESP32 SDR RX"; uint8_t b[40]; memcpy(b,name,sizeof name); uint8_t *p=b+sizeof name;
        const uint8_t info[14]={'E','L','R','S',0,0,0,0,0,4,0,0,M_END-1,0}; memcpy(p,info,sizeof info); menu_frame(0x29,from,b,(int)(sizeof name+sizeof info)); return;
    }
    if (type==0x2C && n>=2 && m[5]<M_END) { if (m[5]==M_BIND && !m[6]) menu_step=0; menu_entry(from,m[5],m[6]); return; }
    if (type==0x2D && n>=2 && m[5] && m[5]<M_END) {
        const int id=m[5], t=menu[id].type; int v=m[6];
        if (t==T_FOLDER || t==T_INFO || (t==T_U16 && n<3)) return;
        if (t==T_U16) v=v<<8|m[7];
        if (v<menu[id].lo || v>menu[id].hi) return;
        if (t!=T_COMMAND) { menu_set(id,v); return; }
        // Command: the radio sends 1 (start), then asks (6) for the result. The work begins at the first question, because the link goes away.
        const bool ok=menu_set(id,v); menu_step=v<5 && ok ? 2 : 0; menu_entry(from,id,0);
    }
}
