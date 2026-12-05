#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    XIAOZHI_STATE_STARTING = 0,
    XIAOZHI_STATE_WIFI,
    XIAOZHI_STATE_ACTIVATION,
    XIAOZHI_STATE_ACTIVATING,
    XIAOZHI_STATE_CONNECTING,
    XIAOZHI_STATE_READY,
    XIAOZHI_STATE_LISTENING,
    XIAOZHI_STATE_ERROR
};

typedef struct {
    int state;
    bool connected;
    bool listening;
    char status[88];
    char code[24];
    char hint[160];
    char transcript[144];
} xiaozhi_info_t;

typedef struct {
    bool initialized;
    bool connected;
    bool configuring;
    char ssid[33];
    char ip[16];
    char ap_ssid[40];
    char ap_url[64];
} xiaozhi_wifi_info_t;

void xiaozhi_get_info(xiaozhi_info_t *out);
void xiaozhi_wifi_get_info(xiaozhi_wifi_info_t *out);
void xiaozhi_wifi_request_config(void);
bool xiaozhi_is_listening(void);
bool xiaozhi_has_audio(void);
bool xiaozhi_audio_pop(int16_t *out, int samples);
void xiaozhi_mic_feed(const int16_t *samples, int count);
void xiaozhi_start(void);
bool xiaozhi_audio_start(void);
void xiaozhi_toggle_listening(void);

#ifdef __cplusplus
}
#endif
