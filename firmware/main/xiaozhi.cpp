#include "xiaozhi.h"

#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <vector>

#include <arpa/inet.h>
#include <cJSON.h>
#include <esp_app_desc.h>
#include <esp_chip_info.h>
#include <esp_crt_bundle.h>
#include <esp_err.h>
#include <esp_flash.h>
#include <esp_heap_caps.h>
#include <esp_http_client.h>
#include <esp_log.h>
#include <esp_system.h>
#include <esp_mac.h>
#include <esp_opus_dec.h>
#include <esp_opus_enc.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_random.h>
#include <esp_timer.h>
#include <esp_websocket_client.h>
#include <nvs.h>
#include <wifi_manager.h>
#include <ssid_manager.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

static const char *TAG = "xiaozhi";
static constexpr const char *OTA_URL = "https://api.tenclass.net/xiaozhi/ota/";
static constexpr int INPUT_RATE = 16000;
static constexpr int OPUS_FRAME_MS = 60;
static constexpr int OPUS_SAMPLES = INPUT_RATE * OPUS_FRAME_MS / 1000;
static constexpr int PCM_CHUNK_SAMPLES = INPUT_RATE / 50; // 20 ms for Pip's I2S task

struct MicFrame {
    int16_t samples[OPUS_SAMPLES];
};
struct PcmFrame {
    int16_t samples[PCM_CHUNK_SAMPLES];
};

static QueueHandle_t mic_queue;
static QueueHandle_t speaker_queue;
static portMUX_TYPE info_mux = portMUX_INITIALIZER_UNLOCKED;
static xiaozhi_info_t info = {
    .state = XIAOZHI_STATE_STARTING,
    .connected = false,
    .listening = false,
    .status = "Запуск XiaoZhi…",
    .code = "",
    .hint = "Пип готовится подключиться к сервису",
    .transcript = ""
};
static std::atomic<bool> listening{false};
static std::atomic<bool> remote_speaking{false};
static std::atomic<bool> ws_connected{false};
static std::atomic<esp_websocket_client_handle_t> ws_client{nullptr};
static std::mutex session_mutex;
static std::string session_id;
static std::string client_uuid;
static std::string device_mac;
static int ws_version = 1;
static int server_sample_rate = 24000;
static int server_frame_duration = OPUS_FRAME_MS;
static void *opus_decoder = nullptr;
static int decoder_sample_rate = 0;
static int decoder_frame_duration = 0;
static std::string ws_rx;
static uint8_t ws_rx_opcode = 0;
/* Audio work buffers are allocated from PSRAM only when the AI app is opened.
   Keeping them as global arrays consumed ~23 KB of scarce internal RAM at every boot. */
static int16_t *mic_accumulator = nullptr;
static MicFrame *mic_queue_scratch = nullptr;
static MicFrame *mic_tx_scratch = nullptr;
static MicFrame *mic_stale_scratch = nullptr;
static int16_t *decoder_pcm_scratch = nullptr;
static int16_t *speaker_rate_scratch = nullptr;

static void free_audio_scratch(void)
{
    heap_caps_free(mic_accumulator); mic_accumulator = nullptr;
    heap_caps_free(mic_queue_scratch); mic_queue_scratch = nullptr;
    heap_caps_free(mic_tx_scratch); mic_tx_scratch = nullptr;
    heap_caps_free(mic_stale_scratch); mic_stale_scratch = nullptr;
    heap_caps_free(decoder_pcm_scratch); decoder_pcm_scratch = nullptr;
    heap_caps_free(speaker_rate_scratch); speaker_rate_scratch = nullptr;
}

static bool alloc_audio_scratch(void)
{
    const uint32_t caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
    mic_accumulator = static_cast<int16_t *>(heap_caps_malloc(sizeof(int16_t) * OPUS_SAMPLES, caps));
    mic_queue_scratch = static_cast<MicFrame *>(heap_caps_malloc(sizeof(MicFrame), caps));
    mic_tx_scratch = static_cast<MicFrame *>(heap_caps_malloc(sizeof(MicFrame), caps));
    mic_stale_scratch = static_cast<MicFrame *>(heap_caps_malloc(sizeof(MicFrame), caps));
    decoder_pcm_scratch = static_cast<int16_t *>(heap_caps_malloc(sizeof(int16_t) * (48000 * 120 / 1000), caps));
    speaker_rate_scratch = static_cast<int16_t *>(heap_caps_malloc(sizeof(int16_t) * (INPUT_RATE * 120 / 1000), caps));
    if (!mic_accumulator || !mic_queue_scratch || !mic_tx_scratch || !mic_stale_scratch ||
        !decoder_pcm_scratch || !speaker_rate_scratch) {
        free_audio_scratch();
        return false;
    }
    return true;
}
static int mic_accumulator_count = 0;
static std::atomic<bool> started{false};
static std::atomic<bool> audio_started{false};
static std::atomic<bool> wifi_setup_requested{false};
/* Accessed only by the XiaoZhi network task. */
static bool wifi_station_started = false;
static bool wifi_was_config_mode = false;

/* The LVGL thread must never call WifiManager directly: its methods take an internal
   mutex, and Initialize() holds that mutex while bringing up the Wi-Fi driver.
   Keep a small, lock-free-to-read snapshot for the UI instead. */
static portMUX_TYPE wifi_info_mux = portMUX_INITIALIZER_UNLOCKED;
static xiaozhi_wifi_info_t wifi_info_cache = {};

static void copy_text(char *dst, size_t size, const char *src)
{
    if (!size) return;
    if (!src) src = "";
    snprintf(dst, size, "%s", src);
}

static void update_wifi_info(WifiManager &wifi)
{
    xiaozhi_wifi_info_t snapshot = {};
    snapshot.initialized = wifi.IsInitialized();
    if (snapshot.initialized) {
        snapshot.connected = wifi.IsConnected();
        snapshot.configuring = wifi.IsConfigMode();

        const std::string ssid = wifi.GetSsid();
        const std::string ip = wifi.GetIpAddress();
        const std::string ap_ssid = wifi.GetApSsid();
        const std::string ap_url = wifi.GetApWebUrl();
        copy_text(snapshot.ssid, sizeof(snapshot.ssid), ssid.c_str());
        copy_text(snapshot.ip, sizeof(snapshot.ip), ip.c_str());
        copy_text(snapshot.ap_ssid, sizeof(snapshot.ap_ssid), ap_ssid.c_str());
        copy_text(snapshot.ap_url, sizeof(snapshot.ap_url), ap_url.c_str());
    }

    portENTER_CRITICAL(&wifi_info_mux);
    memcpy(&wifi_info_cache, &snapshot, sizeof(snapshot));
    portEXIT_CRITICAL(&wifi_info_mux);
}

static void set_state(int state, const char *status)
{
    portENTER_CRITICAL(&info_mux);
    info.state = state;
    copy_text(info.status, sizeof(info.status), status);
    info.connected = ws_connected.load();
    info.listening = listening.load();
    portEXIT_CRITICAL(&info_mux);
}

static void set_activation(const char *code, const char *message)
{
    portENTER_CRITICAL(&info_mux);
    info.state = XIAOZHI_STATE_ACTIVATION;
    info.connected = false;
    info.listening = false;
    copy_text(info.status, sizeof(info.status), "Нужна активация устройства");
    copy_text(info.code, sizeof(info.code), code);
    copy_text(info.hint, sizeof(info.hint), message);
    portEXIT_CRITICAL(&info_mux);
}

static void set_hint(const char *message)
{
    portENTER_CRITICAL(&info_mux);
    copy_text(info.hint, sizeof(info.hint), message);
    portEXIT_CRITICAL(&info_mux);
}

static void set_transcript(const char *message)
{
    portENTER_CRITICAL(&info_mux);
    copy_text(info.transcript, sizeof(info.transcript), message);
    portEXIT_CRITICAL(&info_mux);
}

extern "C" void xiaozhi_get_info(xiaozhi_info_t *out)
{
    if (!out) return;
    portENTER_CRITICAL(&info_mux);
    memcpy(out, &info, sizeof(info));
    out->connected = ws_connected.load();
    out->listening = listening.load();
    portEXIT_CRITICAL(&info_mux);
}

extern "C" void xiaozhi_wifi_get_info(xiaozhi_wifi_info_t *out)
{
    if (!out) return;

    /* Only copy the cached snapshot here. In particular, do not call WifiManager:
       this function is called by the LVGL timer while the UI mutex is held. */
    portENTER_CRITICAL(&wifi_info_mux);
    memcpy(out, &wifi_info_cache, sizeof(*out));
    portEXIT_CRITICAL(&wifi_info_mux);
}

extern "C" void xiaozhi_wifi_request_config(void)
{
    wifi_setup_requested.store(true);
    if (!started.load()) xiaozhi_start();
}

extern "C" bool xiaozhi_is_listening(void)
{
    return listening.load();
}

extern "C" bool xiaozhi_has_audio(void)
{
    return remote_speaking.load() || (speaker_queue && uxQueueMessagesWaiting(speaker_queue) != 0);
}

extern "C" bool xiaozhi_audio_pop(int16_t *out, int samples)
{
    if (!out || samples != PCM_CHUNK_SAMPLES || !speaker_queue) return false;
    PcmFrame frame;
    if (xQueueReceive(speaker_queue, &frame, 0) != pdTRUE) return false;
    memcpy(out, frame.samples, sizeof(frame.samples));
    return true;
}

extern "C" void xiaozhi_mic_feed(const int16_t *samples, int count)
{
    if (!samples || count <= 0 || !mic_queue) return;
    if (!listening.load()) {
        mic_accumulator_count = 0;
        return;
    }

    for (int i = 0; i < count; ++i) {
        mic_accumulator[mic_accumulator_count++] = samples[i];
        if (mic_accumulator_count == OPUS_SAMPLES) {
            memcpy(mic_queue_scratch->samples, mic_accumulator, sizeof(mic_queue_scratch->samples));
            if (xQueueSend(mic_queue, mic_queue_scratch, 0) != pdTRUE) {
                (void)xQueueReceive(mic_queue, mic_stale_scratch, 0);
                (void)xQueueSend(mic_queue, mic_queue_scratch, 0);
            }
            mic_accumulator_count = 0;
        }
    }
}

static void set_listening(bool value)
{
    listening.store(value);
    mic_accumulator_count = 0;
    portENTER_CRITICAL(&info_mux);
    info.listening = value;
    if (value) {
        info.state = XIAOZHI_STATE_LISTENING;
        copy_text(info.status, sizeof(info.status), "Слушаю… говори");
    } else if (info.connected) {
        info.state = XIAOZHI_STATE_READY;
        copy_text(info.status, sizeof(info.status), "XiaoZhi подключён");
    }
    portEXIT_CRITICAL(&info_mux);
}

static esp_websocket_client_handle_t get_ws(void)
{
    return ws_client.load();
}

/* Called only by the network task (including the activation wait). */
static bool wifi_service(WifiManager &wifi)
{
    if (wifi_setup_requested.exchange(false)) {
        listening.store(false);
        remote_speaking.store(false);
        if (!wifi.IsConfigMode()) {
            wifi.StopStation();
            wifi_station_started = false;
            wifi.StartConfigAp();
        }
        wifi_was_config_mode = true;
    }

    if (wifi.IsConfigMode()) {
        wifi_was_config_mode = true;
        set_state(XIAOZHI_STATE_WIFI, "Настройка Wi-Fi");
        const std::string ap = wifi.GetApSsid();
        const std::string url = wifi.GetApWebUrl();
        char hint[160];
        if (!ap.empty() && !url.empty()) {
            snprintf(hint, sizeof(hint), "Подключи телефон к %s и открой %s.", ap.c_str(), url.c_str());
        } else {
            copy_text(hint, sizeof(hint), "Подключись телефоном к сети Pip-Xiaozhi и открой 192.168.4.1.");
        }
        set_hint(hint);
        return false;
    }

    /* The config portal stops itself after saving. Start station mode with the new credentials. */
    if (wifi_was_config_mode) {
        wifi_was_config_mode = false;
        if (SsidManager::GetInstance().GetSsidList().empty()) {
            wifi.StartConfigAp();
            wifi_was_config_mode = true;
            return false;
        }
        wifi.StartStation();
        wifi_station_started = true;
        set_state(XIAOZHI_STATE_WIFI, "Подключаюсь к Wi-Fi…");
        set_hint("Сеть сохранена. Подключаюсь к роутеру…");
        return false;
    }

    if (!wifi_station_started) {
        if (SsidManager::GetInstance().GetSsidList().empty()) {
            wifi.StartConfigAp();
            wifi_was_config_mode = true;
            return false;
        }
        wifi.StartStation();
        wifi_station_started = true;
        set_state(XIAOZHI_STATE_WIFI, "Подключаюсь к Wi-Fi…");
        return false;
    }

    if (!wifi.IsConnected()) {
        set_state(XIAOZHI_STATE_WIFI, "Ожидаю подключения к Wi-Fi…");
        set_hint("Проверяю сохранённую сеть. Для смены сети открой приложение Wi-Fi.");
        return false;
    }
    return true;
}

static bool ws_send_text(const std::string &text)
{
    auto client = get_ws();
    if (!client || !ws_connected.load()) return false;
    int sent = esp_websocket_client_send_text(client, text.c_str(), (int)text.size(), pdMS_TO_TICKS(1000));
    if (sent < 0) {
        ESP_LOGW(TAG, "WebSocket: не удалось отправить текст");
        return false;
    }
    return true;
}

static std::string make_json(cJSON *root)
{
    if (!root) return "{}";
    char *raw = cJSON_PrintUnformatted(root);
    std::string result = raw ? raw : "{}";
    if (raw) cJSON_free(raw);
    cJSON_Delete(root);
    return result;
}

static void send_hello(void)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "type", "hello");
    cJSON_AddNumberToObject(root, "version", ws_version);
    cJSON_AddStringToObject(root, "transport", "websocket");
    cJSON *audio = cJSON_CreateObject();
    cJSON_AddStringToObject(audio, "format", "opus");
    cJSON_AddNumberToObject(audio, "sample_rate", INPUT_RATE);
    cJSON_AddNumberToObject(audio, "channels", 1);
    cJSON_AddNumberToObject(audio, "frame_duration", OPUS_FRAME_MS);
    cJSON_AddItemToObject(root, "audio_params", audio);
    std::string payload = make_json(root);
    if (!ws_send_text(payload)) {
        ESP_LOGW(TAG, "Не удалось отправить hello");
    }
}

static bool post_json(const std::string &url, const std::string &body,
                      int *status_code, std::string *response)
{
    if (!status_code || !response) return false;
    response->clear();

    esp_http_client_config_t config = {};
    config.url = url.c_str();
    config.method = HTTP_METHOD_POST;
    config.timeout_ms = 20000;
    config.buffer_size = 2048;
    config.buffer_size_tx = 2048;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    config.disable_auto_redirect = false;
    config.event_handler = [](esp_http_client_event_t *event) -> esp_err_t {
        if (event && event->event_id == HTTP_EVENT_ON_DATA && event->user_data &&
            event->data && event->data_len > 0) {
            auto *out = static_cast<std::string *>(event->user_data);
            if (out->size() + (size_t)event->data_len <= 32768) {
                out->append(static_cast<const char *>(event->data), (size_t)event->data_len);
            }
        }
        return ESP_OK;
    };
    config.user_data = response;

    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) {
        ESP_LOGE(TAG, "Не удалось создать HTTP-клиент");
        return false;
    }

    esp_http_client_set_header(client, "Device-Id", device_mac.c_str());
    esp_http_client_set_header(client, "Client-Id", client_uuid.c_str());
    esp_http_client_set_header(client, "User-Agent", "Pip/1.1.0");
    esp_http_client_set_header(client, "Accept-Language", "ru-RU");
    esp_http_client_set_header(client, "Activation-Version", "1");
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_post_field(client, body.c_str(), (int)body.size());

    esp_err_t err = esp_http_client_perform(client);
    *status_code = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "HTTP-запрос не выполнен: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

static std::string make_uuid(void)
{
    uint8_t bytes[16];
    esp_fill_random(bytes, sizeof(bytes));
    bytes[6] = (bytes[6] & 0x0F) | 0x40;
    bytes[8] = (bytes[8] & 0x3F) | 0x80;
    char out[37];
    snprintf(out, sizeof(out),
             "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-%02x%02x%02x%02x%02x%02x",
             bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
             bytes[8], bytes[9], bytes[10], bytes[11], bytes[12], bytes[13], bytes[14], bytes[15]);
    return out;
}

static void load_identity(void)
{
    uint8_t mac[6] = {};
    ESP_ERROR_CHECK(esp_read_mac(mac, ESP_MAC_WIFI_STA));
    char mac_text[18];
    snprintf(mac_text, sizeof(mac_text), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    device_mac = mac_text;

    nvs_handle_t nvs;
    if (nvs_open("xiaozhi", NVS_READWRITE, &nvs) == ESP_OK) {
        char saved[37] = {};
        size_t length = sizeof(saved);
        if (nvs_get_str(nvs, "client_id", saved, &length) == ESP_OK && strlen(saved) == 36) {
            client_uuid = saved;
        } else {
            client_uuid = make_uuid();
            ESP_ERROR_CHECK(nvs_set_str(nvs, "client_id", client_uuid.c_str()));
            ESP_ERROR_CHECK(nvs_commit(nvs));
        }
        nvs_close(nvs);
    } else {
        client_uuid = make_uuid();
        ESP_LOGW(TAG, "Не удалось сохранить Client-Id в NVS");
    }
}

static cJSON *make_ota_request(void)
{
    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "version", 2);
    cJSON_AddStringToObject(root, "language", "ru-RU");
    cJSON_AddStringToObject(root, "mac_address", device_mac.c_str());
    cJSON_AddStringToObject(root, "uuid", client_uuid.c_str());
    cJSON_AddStringToObject(root, "chip_model_name", "esp32s3");

    uint32_t flash_size = 0;
    (void)esp_flash_get_size(nullptr, &flash_size);
    cJSON_AddNumberToObject(root, "flash_size", flash_size);

    char heap_text[24];
    snprintf(heap_text, sizeof(heap_text), "%u", (unsigned)esp_get_minimum_free_heap_size());
    cJSON_AddStringToObject(root, "minimum_free_heap_size", heap_text);

    esp_chip_info_t chip = {};
    esp_chip_info(&chip);
    cJSON *chip_json = cJSON_CreateObject();
    cJSON_AddNumberToObject(chip_json, "model", chip.model);
    cJSON_AddNumberToObject(chip_json, "cores", chip.cores);
    cJSON_AddNumberToObject(chip_json, "revision", chip.revision);
    cJSON_AddNumberToObject(chip_json, "features", chip.features);
    cJSON_AddItemToObject(root, "chip_info", chip_json);

    const esp_app_desc_t *app = esp_app_get_description();
    cJSON *application = cJSON_CreateObject();
    cJSON_AddStringToObject(application, "name", "Pip");
    cJSON_AddStringToObject(application, "version", app ? app->version : "1.1.0");
    cJSON_AddStringToObject(application, "compile_time", __DATE__ " " __TIME__);
    cJSON_AddStringToObject(application, "idf_version", esp_get_idf_version());
    cJSON_AddStringToObject(application, "elf_sha256", "");
    cJSON_AddItemToObject(root, "application", application);

    cJSON *partitions = cJSON_CreateArray();
    esp_partition_iterator_t iterator = esp_partition_find(ESP_PARTITION_TYPE_ANY,
                                                            ESP_PARTITION_SUBTYPE_ANY, nullptr);
    while (iterator) {
        const esp_partition_t *part = esp_partition_get(iterator);
        if (part) {
            cJSON *item = cJSON_CreateObject();
            cJSON_AddStringToObject(item, "label", part->label);
            cJSON_AddNumberToObject(item, "type", part->type);
            cJSON_AddNumberToObject(item, "subtype", part->subtype);
            cJSON_AddNumberToObject(item, "address", part->address);
            cJSON_AddNumberToObject(item, "size", part->size);
            cJSON_AddItemToArray(partitions, item);
        }
        iterator = esp_partition_next(iterator);
    }
    cJSON_AddItemToObject(root, "partition_table", partitions);

    const esp_partition_t *running = esp_ota_get_running_partition();
    cJSON *ota = cJSON_CreateObject();
    cJSON_AddStringToObject(ota, "label", running ? running->label : "ota_0");
    cJSON_AddItemToObject(root, "ota", ota);

    auto &wifi = WifiManager::GetInstance();
    cJSON *board = cJSON_CreateObject();
    cJSON_AddStringToObject(board, "type", "waveshare-esp32-s3-touch-amoled-1.75c");
    cJSON_AddStringToObject(board, "name", "Pip");
    cJSON_AddStringToObject(board, "manufacturer", "Waveshare");
    std::string ssid = wifi.GetSsid();
    std::string ip = wifi.GetIpAddress();
    if (!ssid.empty()) cJSON_AddStringToObject(board, "ssid", ssid.c_str());
    if (!ip.empty()) cJSON_AddStringToObject(board, "ip", ip.c_str());
    cJSON_AddNumberToObject(board, "rssi", wifi.GetRssi());
    cJSON_AddNumberToObject(board, "channel", wifi.GetChannel());
    cJSON_AddStringToObject(board, "mac", device_mac.c_str());
    cJSON_AddItemToObject(root, "board", board);

    cJSON *display = cJSON_CreateObject();
    cJSON_AddBoolToObject(display, "monochrome", false);
    cJSON_AddNumberToObject(display, "width", 466);
    cJSON_AddNumberToObject(display, "height", 466);
    cJSON_AddItemToObject(root, "display", display);

    cJSON *protocol = cJSON_CreateObject();
    cJSON *features = cJSON_CreateObject();
    cJSON_AddBoolToObject(features, "mcp", false);
    cJSON_AddBoolToObject(features, "mcp_20260728", false);
    cJSON_AddBoolToObject(features, "udp_probe", false);
    cJSON_AddBoolToObject(features, "aec", false);
    cJSON_AddBoolToObject(features, "glyph_push", false);
    cJSON_AddItemToObject(protocol, "features", features);
    cJSON_AddItemToObject(root, "protocol", protocol);
    return root;
}

static cJSON *query_service(void)
{
    std::string body = make_json(make_ota_request());
    std::string response;
    int status = 0;
    if (!post_json(OTA_URL, body, &status, &response) || status != 200) {
        ESP_LOGW(TAG, "OTA-служба вернула HTTP %d", status);
        return nullptr;
    }
    cJSON *root = cJSON_ParseWithLength(response.c_str(), response.size());
    if (!cJSON_IsObject(root)) {
        if (root) cJSON_Delete(root);
        ESP_LOGE(TAG, "OTA-служба вернула некорректный JSON");
        return nullptr;
    }
    return root;
}

static bool activate_until_bound(WifiManager &wifi, const std::string &challenge)
{
    (void)challenge; // v1 activation deliberately sends {}, as required by the service contract.
    std::string url = OTA_URL;
    url += "activate";

    for (;;) {
        while (!wifi_service(wifi)) vTaskDelay(pdMS_TO_TICKS(500));
        vTaskDelay(pdMS_TO_TICKS(6000));
        if (!wifi.IsConnected()) continue;

        int status = 0;
        std::string response;
        if (!post_json(url, "{}", &status, &response)) {
            set_hint("Не удалось связаться с сервером. Повторяю проверку…");
            continue;
        }
        if (status == 200) {
            set_state(XIAOZHI_STATE_ACTIVATING, "Устройство активировано. Обновляю настройки…");
            return true;
        }
        if (status == 202) {
            set_state(XIAOZHI_STATE_ACTIVATION, "Введи код на сайте XiaoZhi");
            continue;
        }
        ESP_LOGE(TAG, "Активация завершилась с HTTP %d: %s", status, response.c_str());
        set_state(XIAOZHI_STATE_ERROR, "Сервер отклонил активацию");
        set_hint("Проверь код и попробуй снова. Пип продолжит проверять сервер.");
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

static bool read_string(cJSON *object, const char *key, std::string *out)
{
    cJSON *value = cJSON_GetObjectItemCaseSensitive(object, key);
    if (!cJSON_IsString(value) || !value->valuestring || !value->valuestring[0]) return false;
    *out = value->valuestring;
    return true;
}

static bool configure_websocket(cJSON *root, std::string *url, std::string *token, int *version)
{
    cJSON *websocket = cJSON_GetObjectItemCaseSensitive(root, "websocket");
    if (!cJSON_IsObject(websocket)) return false;
    if (!read_string(websocket, "url", url)) return false;
    (void)read_string(websocket, "token", token);
    cJSON *v = cJSON_GetObjectItemCaseSensitive(websocket, "version");
    *version = cJSON_IsNumber(v) ? v->valueint : 1;
    if (*version < 1 || *version > 3) *version = 1;
    return true;
}

static esp_opus_dec_frame_duration_t decoder_duration_enum(int duration)
{
    switch (duration) {
    case 20: return ESP_OPUS_DEC_FRAME_DURATION_20_MS;
    case 40: return ESP_OPUS_DEC_FRAME_DURATION_40_MS;
    case 60: return ESP_OPUS_DEC_FRAME_DURATION_60_MS;
    case 80: return ESP_OPUS_DEC_FRAME_DURATION_80_MS;
    case 100: return ESP_OPUS_DEC_FRAME_DURATION_100_MS;
    case 120: return ESP_OPUS_DEC_FRAME_DURATION_120_MS;
    default: return ESP_OPUS_DEC_FRAME_DURATION_60_MS;
    }
}

static void init_decoder(int sample_rate, int duration)
{
    if (sample_rate < 8000 || sample_rate > 48000) sample_rate = 24000;
    if (duration != 20 && duration != 40 && duration != 60 &&
        duration != 80 && duration != 100 && duration != 120) duration = OPUS_FRAME_MS;

    if (opus_decoder && decoder_sample_rate == sample_rate && decoder_frame_duration == duration) return;
    if (opus_decoder) {
        esp_opus_dec_close(opus_decoder);
        opus_decoder = nullptr;
    }

    esp_opus_dec_cfg_t config = {
        .sample_rate = (uint32_t)sample_rate,
        .channel = ESP_AUDIO_MONO,
        .frame_duration = decoder_duration_enum(duration),
        .self_delimited = false
    };
    esp_err_t err = esp_opus_dec_open(&config, sizeof(config), &opus_decoder);
    if (err != ESP_AUDIO_ERR_OK || !opus_decoder) {
        ESP_LOGE(TAG, "Не удалось открыть Opus decoder: %d", (int)err);
        return;
    }
    decoder_sample_rate = sample_rate;
    decoder_frame_duration = duration;
}

static void enqueue_speaker_pcm(const int16_t *pcm, int samples)
{
    if (!pcm || samples <= 0 || !speaker_queue) return;
    const int target_samples = INPUT_RATE * server_frame_duration / 1000;
    int16_t *converted = speaker_rate_scratch;
    int target = std::min(target_samples, (int)(INPUT_RATE * 120 / 1000));

    if (server_sample_rate == INPUT_RATE && samples == target) {
        memcpy(converted, pcm, (size_t)target * sizeof(int16_t));
    } else {
        for (int i = 0; i < target; ++i) {
            float position = target > 1 ? (float)i * (samples - 1) / (target - 1) : 0;
            int left = (int)position;
            int right = std::min(left + 1, samples - 1);
            float fraction = position - left;
            converted[i] = (int16_t)(pcm[left] * (1.0f - fraction) + pcm[right] * fraction);
        }
    }

    for (int offset = 0; offset < target; offset += PCM_CHUNK_SAMPLES) {
        PcmFrame frame = {};
        int count = std::min(PCM_CHUNK_SAMPLES, target - offset);
        memcpy(frame.samples, converted + offset, (size_t)count * sizeof(int16_t));
        if (xQueueSend(speaker_queue, &frame, 0) != pdTRUE) {
            PcmFrame stale;
            (void)xQueueReceive(speaker_queue, &stale, 0);
            (void)xQueueSend(speaker_queue, &frame, 0);
        }
    }
}

static void decode_audio_payload(const uint8_t *payload, size_t length)
{
    if (!payload || !length || !opus_decoder) return;
    esp_audio_dec_in_raw_t raw = {
        .buffer = const_cast<uint8_t *>(payload),
        .len = (uint32_t)length,
        .consumed = 0,
        .frame_recover = ESP_AUDIO_DEC_RECOVERY_NONE
    };
    esp_audio_dec_out_frame_t out = {
        .buffer = reinterpret_cast<uint8_t *>(decoder_pcm_scratch),
        .len = sizeof(int16_t) * (48000 * 120 / 1000),
        .needed_size = 0,
        .decoded_size = 0
    };
    esp_audio_dec_info_t dec_info = {};
    esp_audio_err_t err = esp_opus_dec_decode(opus_decoder, &raw, &out, &dec_info);
    if (err != ESP_AUDIO_ERR_OK || !out.decoded_size) {
        ESP_LOGW(TAG, "Не удалось декодировать Opus-кадр: %d", (int)err);
        return;
    }
    int samples = (int)(out.decoded_size / sizeof(int16_t));
    enqueue_speaker_pcm(decoder_pcm_scratch, samples);
}

static void handle_binary_packet(const uint8_t *data, size_t length)
{
    if (!data || !length) return;
    const uint8_t *payload = data;
    size_t payload_size = length;

    if (ws_version == 2) {
        if (length < 16) return;
        uint16_t version = 0, type = 0;
        uint32_t size = 0;
        memcpy(&version, data, 2);
        memcpy(&type, data + 2, 2);
        memcpy(&size, data + 12, 4);
        version = ntohs(version);
        type = ntohs(type);
        size = ntohl(size);
        if (version != 2 || type != 0 || size > length - 16) return;
        payload = data + 16;
        payload_size = size;
    } else if (ws_version == 3) {
        if (length < 4 || data[0] != 0) return;
        uint16_t size = 0;
        memcpy(&size, data + 2, 2);
        size = ntohs(size);
        if (size > length - 4) return;
        payload = data + 4;
        payload_size = size;
    }
    decode_audio_payload(payload, payload_size);
}

static void handle_server_json(const char *data, size_t length)
{
    cJSON *root = cJSON_ParseWithLength(data, length);
    if (!cJSON_IsObject(root)) {
        if (root) cJSON_Delete(root);
        return;
    }

    cJSON *type = cJSON_GetObjectItemCaseSensitive(root, "type");
    if (!cJSON_IsString(type) || !type->valuestring) {
        cJSON_Delete(root);
        return;
    }

    if (strcmp(type->valuestring, "hello") == 0) {
        cJSON *transport = cJSON_GetObjectItemCaseSensitive(root, "transport");
        if (cJSON_IsString(transport) && strcmp(transport->valuestring, "websocket") == 0) {
            cJSON *sid = cJSON_GetObjectItemCaseSensitive(root, "session_id");
            if (cJSON_IsString(sid) && sid->valuestring) {
                std::lock_guard<std::mutex> lock(session_mutex);
                session_id = sid->valuestring;
            }
            cJSON *audio = cJSON_GetObjectItemCaseSensitive(root, "audio_params");
            if (cJSON_IsObject(audio)) {
                cJSON *rate = cJSON_GetObjectItemCaseSensitive(audio, "sample_rate");
                cJSON *duration = cJSON_GetObjectItemCaseSensitive(audio, "frame_duration");
                if (cJSON_IsNumber(rate)) server_sample_rate = rate->valueint;
                if (cJSON_IsNumber(duration)) server_frame_duration = duration->valueint;
            }
            init_decoder(server_sample_rate, server_frame_duration);
            set_state(XIAOZHI_STATE_READY, "XiaoZhi подключён");
            set_hint("Нажми кнопку «СТАРТ» и говори. Нажми ещё раз, чтобы закончить.");
            ESP_LOGI(TAG, "Канал XiaoZhi открыт, аудио %d Гц / %d мс",
                     server_sample_rate, server_frame_duration);
        }
    } else if (strcmp(type->valuestring, "tts") == 0) {
        cJSON *state = cJSON_GetObjectItemCaseSensitive(root, "state");
        if (cJSON_IsString(state)) {
            if (strcmp(state->valuestring, "start") == 0 ||
                strcmp(state->valuestring, "sentence_start") == 0) {
                remote_speaking.store(true);
                set_hint("XiaoZhi отвечает…");
            } else if (strcmp(state->valuestring, "stop") == 0) {
                remote_speaking.store(false);
                set_hint("Ответ завершён. Можно говорить снова.");
            }
        }
    } else if (strcmp(type->valuestring, "stt") == 0 ||
               strcmp(type->valuestring, "llm") == 0) {
        cJSON *text = cJSON_GetObjectItemCaseSensitive(root, "text");
        if (cJSON_IsString(text) && text->valuestring) {
            set_transcript(text->valuestring);
        }
    } else if (strcmp(type->valuestring, "alert") == 0) {
        cJSON *text = cJSON_GetObjectItemCaseSensitive(root, "text");
        if (cJSON_IsString(text) && text->valuestring) set_hint(text->valuestring);
    }

    cJSON_Delete(root);
}

static void websocket_event(void *arg, esp_event_base_t base, int32_t event_id, void *event_data)
{
    (void)arg;
    (void)base;

    if (event_id == WEBSOCKET_EVENT_CONNECTED) {
        ws_connected.store(true);
        set_state(XIAOZHI_STATE_CONNECTING, "Связь с сервером установлена…");
        send_hello();
        return;
    }

    if (event_id == WEBSOCKET_EVENT_DISCONNECTED || event_id == WEBSOCKET_EVENT_CLOSED) {
        ws_connected.store(false);
        listening.store(false);
        remote_speaking.store(false);
        set_state(XIAOZHI_STATE_CONNECTING, "Соединение потеряно, переподключаюсь…");
        return;
    }

    if (event_id != WEBSOCKET_EVENT_DATA || !event_data) return;
    auto *event = static_cast<esp_websocket_event_data_t *>(event_data);
    if (!event->data_ptr || event->data_len <= 0) return;

    if (event->payload_offset == 0 || ws_rx_opcode != event->op_code) {
        ws_rx.clear();
        ws_rx_opcode = event->op_code;
    }
    if (ws_rx.size() + (size_t)event->data_len > 8192) {
        ws_rx.clear();
        return;
    }
    ws_rx.append(event->data_ptr, (size_t)event->data_len);
    if (event->payload_offset + event->data_len < event->payload_len) return;

    if (ws_rx_opcode == 0x2) {
        handle_binary_packet(reinterpret_cast<const uint8_t *>(ws_rx.data()), ws_rx.size());
    } else if (ws_rx_opcode == 0x1) {
        handle_server_json(ws_rx.data(), ws_rx.size());
    }
    ws_rx.clear();
}

static void audio_tx_task(void *arg)
{
    (void)arg;
    esp_opus_enc_config_t config = {
        .sample_rate = INPUT_RATE,
        .channel = ESP_AUDIO_MONO,
        .bits_per_sample = ESP_AUDIO_BIT16,
        .bitrate = ESP_OPUS_BITRATE_AUTO,
        .frame_duration = ESP_OPUS_ENC_FRAME_DURATION_60_MS,
        .application_mode = ESP_OPUS_ENC_APPLICATION_AUDIO,
        .complexity = 0,
        .enable_fec = false,
        .enable_dtx = false,
        .enable_vbr = true
    };
    void *encoder = nullptr;
    esp_err_t err = esp_opus_enc_open(&config, sizeof(config), &encoder);
    if (err != ESP_AUDIO_ERR_OK || !encoder) {
        ESP_LOGE(TAG, "Не удалось открыть Opus encoder: %d", (int)err);
        audio_started.store(false);
        set_state(XIAOZHI_STATE_ERROR, "Не удалось запустить голосовой модуль");
        set_hint("Wi-Fi работает, но Opus-кодировщик не запустился. Можно повторить запуск приложения ИИ.");
        vTaskDelete(nullptr);
        return;
    }

    int input_bytes = 0, output_bytes = 0;
    err = esp_opus_enc_get_frame_size(encoder, &input_bytes, &output_bytes);
    if (err != ESP_AUDIO_ERR_OK || input_bytes != (int)sizeof(MicFrame::samples)) {
        ESP_LOGE(TAG, "Неожиданный размер кадра Opus: in=%d out=%d err=%d",
                 input_bytes, output_bytes, (int)err);
        esp_opus_enc_close(encoder);
        audio_started.store(false);
        set_state(XIAOZHI_STATE_ERROR, "Не удалось запустить голосовой модуль");
        set_hint("Размер аудиокадра не поддерживается. Можно повторить запуск приложения ИИ.");
        vTaskDelete(nullptr);
        return;
    }

    std::vector<uint8_t> encoded((size_t)std::max(output_bytes, 2048));
    // Reuse the packet buffer: allocating/freeing it every 60 ms fragments the small internal heap.
    std::vector<uint8_t> packet;
    packet.reserve((size_t)std::max(output_bytes, 2048) + 16);
    for (;;) {
        if (xQueueReceive(mic_queue, mic_tx_scratch, pdMS_TO_TICKS(500)) != pdTRUE) continue;
        if (!listening.load() || !ws_connected.load()) continue;

        esp_audio_enc_in_frame_t in = {
            .buffer = reinterpret_cast<uint8_t *>(mic_tx_scratch->samples),
            .len = (uint32_t)sizeof(mic_tx_scratch->samples)
        };
        esp_audio_enc_out_frame_t out = {
            .buffer = encoded.data(),
            .len = (uint32_t)encoded.size(),
            .encoded_bytes = 0,
            .pts = (uint64_t)(esp_timer_get_time() / 1000)
        };
        err = esp_opus_enc_process(encoder, &in, &out);
        if (err != ESP_AUDIO_ERR_OK || !out.encoded_bytes) {
            ESP_LOGW(TAG, "Ошибка кодирования Opus: %d", (int)err);
            continue;
        }

        auto client = get_ws();
        if (!client || !esp_websocket_client_is_connected(client)) continue;
        if (ws_version == 2) {
            packet.resize(16 + out.encoded_bytes);
            uint16_t v = htons(2), type = htons(0);
            uint32_t zero = 0, timestamp = htonl((uint32_t)(esp_timer_get_time() / 1000));
            uint32_t size = htonl(out.encoded_bytes);
            memcpy(packet.data(), &v, 2);
            memcpy(packet.data() + 2, &type, 2);
            memcpy(packet.data() + 4, &zero, 4);
            memcpy(packet.data() + 8, &timestamp, 4);
            memcpy(packet.data() + 12, &size, 4);
            memcpy(packet.data() + 16, encoded.data(), out.encoded_bytes);
        } else if (ws_version == 3) {
            packet.resize(4 + out.encoded_bytes);
            packet[0] = 0;
            packet[1] = 0;
            uint16_t size = htons((uint16_t)out.encoded_bytes);
            memcpy(packet.data() + 2, &size, 2);
            memcpy(packet.data() + 4, encoded.data(), out.encoded_bytes);
        } else {
            packet.assign(encoded.begin(), encoded.begin() + out.encoded_bytes);
        }
        if (esp_websocket_client_send_bin(client,
                reinterpret_cast<const char *>(packet.data()), (int)packet.size(),
                pdMS_TO_TICKS(1000)) < 0) {
            ESP_LOGW(TAG, "Не удалось отправить аудиокадр");
        }
    }
}

static bool connect_websocket(const std::string &url, const std::string &token)
{
    std::string headers;
    if (!token.empty()) {
        if (token.rfind("Bearer ", 0) == 0) headers += "Authorization: " + token + "\r\n";
        else headers += "Authorization: Bearer " + token + "\r\n";
    }
    headers += "Protocol-Version: " + std::to_string(ws_version) + "\r\n";
    headers += "Device-Id: " + device_mac + "\r\n";
    headers += "Client-Id: " + client_uuid + "\r\n";
    headers += "User-Agent: Pip/1.1.0\r\n";

    esp_websocket_client_config_t config = {};
    config.uri = url.c_str();
    config.headers = headers.c_str();
    config.crt_bundle_attach = esp_crt_bundle_attach;
    config.buffer_size = 4096;
    config.network_timeout_ms = 15000;
    config.pingpong_timeout_sec = 30;
    config.disable_auto_reconnect = false;
    config.enable_close_reconnect = true;
    config.task_stack = 4096;

    esp_websocket_client_handle_t client = esp_websocket_client_init(&config);
    if (!client) {
        ESP_LOGE(TAG, "Не удалось создать WebSocket-клиент");
        return false;
    }
    ws_client.store(client);
    esp_err_t err = esp_websocket_register_events(client, WEBSOCKET_EVENT_ANY, websocket_event, nullptr);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Не удалось зарегистрировать WebSocket-события: %s", esp_err_to_name(err));
        ws_client.store(nullptr);
        esp_websocket_client_destroy(client);
        return false;
    }
    err = esp_websocket_client_start(client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Не удалось запустить WebSocket: %s", esp_err_to_name(err));
        ws_client.store(nullptr);
        esp_websocket_client_destroy(client);
        return false;
    }
    set_state(XIAOZHI_STATE_CONNECTING, "Подключаюсь к XiaoZhi…");
    return true;
}

static bool process_activation(cJSON *root, WifiManager &wifi)
{
    cJSON *activation = cJSON_GetObjectItemCaseSensitive(root, "activation");
    if (!cJSON_IsObject(activation)) return false;

    std::string code, challenge, message;
    (void)read_string(activation, "code", &code);
    (void)read_string(activation, "challenge", &challenge);
    (void)read_string(activation, "message", &message);
    if (code.empty()) return false;

    if (message.empty()) {
        message = "Открой xiaozhi.me на телефоне и введи этот код.";
    }
    set_activation(code.c_str(), message.c_str());
    if (challenge.empty()) {
        set_state(XIAOZHI_STATE_ERROR, "Сервер не прислал данные активации");
        set_hint("В ответе XiaoZhi отсутствует challenge. Повторяю запрос к серверу…");
        return true;
    }

    ESP_LOGI(TAG, "Получен код активации XiaoZhi");
    return activate_until_bound(wifi, challenge);
}

static void xiaozhi_task(void *arg)
{
    (void)arg;
    auto &wifi = WifiManager::GetInstance();
    load_identity();

    for (;;) {
        while (!wifi_service(wifi)) {
            update_wifi_info(wifi);
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        update_wifi_info(wifi);

        set_state(XIAOZHI_STATE_ACTIVATING, "Получаю настройки XiaoZhi…");
        cJSON *root = query_service();
        if (!root) {
            set_state(XIAOZHI_STATE_ERROR, "Не удалось получить ответ XiaoZhi");
            set_hint("Проверь подключение к интернету. Повторяю запрос…");
            vTaskDelay(pdMS_TO_TICKS(10000));
            continue;
        }

        bool activated = process_activation(root, wifi);
        cJSON_Delete(root);
        if (activated) {
            root = nullptr;
            while (wifi.IsConnected() && !root) {
                set_state(XIAOZHI_STATE_ACTIVATING, "Активация подтверждена. Получаю настройки…");
                root = query_service();
                if (!root) vTaskDelay(pdMS_TO_TICKS(5000));
            }
        } else {
            // No activation object means the service considers this device already bound.
        }
        if (!root) {
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        std::string ws_url, ws_token;
        int version = 1;
        bool have_ws = configure_websocket(root, &ws_url, &ws_token, &version);
        cJSON *mqtt = cJSON_GetObjectItemCaseSensitive(root, "mqtt");
        if (!have_ws && cJSON_IsObject(mqtt)) {
            ESP_LOGW(TAG, "Сервис вернул MQTT-конфигурацию, но этот прототип использует WebSocket");
            set_state(XIAOZHI_STATE_ERROR, "Сервер выбрал MQTT вместо WebSocket");
            set_hint("Нужна MQTT-ветка протокола. Код активации уже сохранён на сервисе.");
        }
        cJSON_Delete(root);

        if (!have_ws) {
            vTaskDelay(pdMS_TO_TICKS(10000));
            continue;
        }

        ws_version = version;
        set_state(XIAOZHI_STATE_CONNECTING, "Подключаюсь к серверу XiaoZhi…");
        if (!connect_websocket(ws_url, ws_token)) {
            set_state(XIAOZHI_STATE_ERROR, "Не удалось подключиться к XiaoZhi");
            vTaskDelay(pdMS_TO_TICKS(10000));
            continue;
        }

        // esp_websocket_client owns the reconnect loop. Keep the task alive while Wi-Fi remains available.
        while (wifi.IsConnected() && get_ws() != nullptr && !wifi_setup_requested.load()) {
            update_wifi_info(wifi);
            vTaskDelay(pdMS_TO_TICKS(500));
        }
        update_wifi_info(wifi);

        ws_connected.store(false);
        listening.store(false);
        remote_speaking.store(false);
        auto client = get_ws();
        ws_client.store(nullptr);
        if (client) {
            (void)esp_websocket_client_stop(client);
            (void)esp_websocket_client_destroy(client);
        }
        if (opus_decoder) {
            esp_opus_dec_close(opus_decoder);
            opus_decoder = nullptr;
            decoder_sample_rate = 0;
            decoder_frame_duration = 0;
        }
    }
}

extern "C" void xiaozhi_toggle_listening(void)
{
    auto client = get_ws();
    if (!client || !ws_connected.load()) {
        set_hint("Сначала дождись подключения к XiaoZhi.");
        return;
    }

    std::string sid;
    {
        std::lock_guard<std::mutex> lock(session_mutex);
        sid = session_id;
    }
    if (sid.empty()) {
        set_hint("Жду подтверждения голосового канала от сервера…");
        return;
    }

    bool start = !listening.load();
    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "session_id", sid.c_str());
    cJSON_AddStringToObject(root, "type", "listen");
    cJSON_AddStringToObject(root, "state", start ? "start" : "stop");
    if (start) cJSON_AddStringToObject(root, "mode", "manual");
    std::string message = make_json(root);
    if (ws_send_text(message)) {
        set_listening(start);
        set_hint(start ? "Слушаю… нажми кнопку ещё раз, когда закончишь." : "Отправляю запись на XiaoZhi…");
    }
}

static void xiaozhi_init_task(void *arg)
{
    (void)arg;

    // Wi-Fi provisioning must work without reserving the voice queues and Opus encoder.
    // Audio resources are created only when the user opens the AI app.
    set_state(XIAOZHI_STATE_WIFI, "Настраиваю Wi-Fi…");
    WifiManagerConfig config;
    config.ssid_prefix = "Pip-Xiaozhi";
    config.language = "ru-RU";

    auto &wifi = WifiManager::GetInstance();
    wifi.SetEventCallback([](WifiEvent event, const std::string &data) {
        switch (event) {
        case WifiEvent::Connecting:
            ESP_LOGI(TAG, "Wi-Fi: подключаюсь к %s", data.c_str());
            break;
        case WifiEvent::Connected:
            ESP_LOGI(TAG, "Wi-Fi подключён: %s", data.c_str());
            break;
        case WifiEvent::Disconnected:
            ESP_LOGW(TAG, "Wi-Fi отключён: %s", data.c_str());
            break;
        case WifiEvent::ConfigModeEnter:
            ESP_LOGI(TAG, "Открыта точка настройки Pip-Xiaozhi");
            break;
        default:
            break;
        }
    });

    if (!wifi.Initialize(config)) {
        set_state(XIAOZHI_STATE_ERROR, "Не удалось запустить Wi-Fi");
        set_hint("Пип продолжит работать без ИИ. Попробуй снова открыть приложение.");
        vQueueDelete(mic_queue);
        vQueueDelete(speaker_queue);
        mic_queue = nullptr;
        speaker_queue = nullptr;
        started.store(false);
        vTaskDelete(nullptr);
        return;
    }

    if (SsidManager::GetInstance().GetSsidList().empty()) {
        wifi.StartConfigAp();
        wifi_station_started = false;
        wifi_was_config_mode = true;
    } else {
        wifi.StartStation();
        wifi_station_started = true;
        wifi_was_config_mode = false;
    }
    update_wifi_info(wifi);

    TaskHandle_t network_task = nullptr;
    BaseType_t network_ok = xTaskCreatePinnedToCore(
        xiaozhi_task, "xiaozhi", 8192, nullptr, 3, &network_task, 0);
    if (network_ok != pdPASS) {
        set_state(XIAOZHI_STATE_ERROR, "Не удалось запустить Wi-Fi");
        set_hint("Не хватило памяти для сетевой задачи. Перезапусти Pip и попробуй снова.");
        started.store(false);
        vTaskDelete(nullptr);
        return;
    }

    ESP_LOGI(TAG, "Wi-Fi and XiaoZhi network task started; audio is lazy-loaded");
    vTaskDelete(nullptr);
}

extern "C" void xiaozhi_start(void)
{
    bool expected = false;
    if (!started.compare_exchange_strong(expected, true)) return;

    set_state(XIAOZHI_STATE_STARTING, "Запускаю XiaoZhi…");
    BaseType_t ok = xTaskCreatePinnedToCore(
        xiaozhi_init_task, "xiaozhi_init", 4096, nullptr, 3, nullptr, 0);
    if (ok != pdPASS) {
        started.store(false);
        size_t free_internal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        size_t largest_internal = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        ESP_LOGE(TAG, "Не удалось создать задачу инициализации: free internal=%u, largest block=%u",
                 (unsigned)free_internal, (unsigned)largest_internal);
        set_state(XIAOZHI_STATE_ERROR, "Не удалось запустить Wi-Fi");
        set_hint("Недостаточно внутренней памяти для запуска Wi-Fi. Перезапусти Pip и попробуй снова.");
    }
}

extern "C" bool xiaozhi_audio_start(void)
{
    if (audio_started.load()) return true;
    if (!started.load()) xiaozhi_start();
    if (!started.load()) return false;

    bool expected = false;
    if (!audio_started.compare_exchange_strong(expected, true)) return true;

    if (!alloc_audio_scratch()) {
        audio_started.store(false);
        set_state(XIAOZHI_STATE_ERROR, "Не хватило PSRAM для голосового модуля");
        set_hint("Для аудиобуферов XiaoZhi не хватило внешней памяти. Перезапусти Pip и попробуй снова.");
        return false;
    }

    if (!mic_queue) mic_queue = xQueueCreate(3, sizeof(MicFrame));
    if (!speaker_queue) speaker_queue = xQueueCreate(6, sizeof(PcmFrame));
    if (!mic_queue || !speaker_queue) {
        if (mic_queue) vQueueDelete(mic_queue);
        if (speaker_queue) vQueueDelete(speaker_queue);
        mic_queue = nullptr;
        speaker_queue = nullptr;
        free_audio_scratch();
        audio_started.store(false);
        set_state(XIAOZHI_STATE_ERROR, "Не хватило памяти для голосового модуля");
        set_hint("Wi-Fi работает, но для голосового модуля не хватило памяти.");
        return false;
    }

    TaskHandle_t encoder_task = nullptr;
    BaseType_t ok = xTaskCreatePinnedToCore(
        audio_tx_task, "xiaozhi_audio_tx", 6144, nullptr, 2, &encoder_task, 1);
    if (ok != pdPASS) {
        vQueueDelete(mic_queue);
        vQueueDelete(speaker_queue);
        mic_queue = nullptr;
        speaker_queue = nullptr;
        free_audio_scratch();
        audio_started.store(false);
        set_state(XIAOZHI_STATE_ERROR, "Не удалось запустить голосовой модуль");
        set_hint("Wi-Fi работает. Недостаточно памяти для Opus-кодировщика.");
        return false;
    }

    ESP_LOGI(TAG, "XiaoZhi voice encoder task started");
    return true;
}
