#include <string>

#include <esp_log.h>
#include <wifi_manager.h>
#include <ssid_manager.h>

static const char *TAG = "xiaozhi_wifi";
static bool started;

extern "C" void xiaozhi_start(void)
{
    if (started) {
        return;
    }

    WifiManagerConfig config;
    config.ssid_prefix = "Pip-Xiaozhi";
    config.language = "ru-RU";

    auto &wifi = WifiManager::GetInstance();
    wifi.SetEventCallback([](WifiEvent event, const std::string &data) {
        switch (event) {
        case WifiEvent::Scanning:
            ESP_LOGI("xiaozhi_wifi", "Сканирование Wi-Fi");
            break;
        case WifiEvent::Connecting:
            ESP_LOGI("xiaozhi_wifi", "Подключение к сети: %s", data.c_str());
            break;
        case WifiEvent::Connected:
            ESP_LOGI("xiaozhi_wifi", "Wi-Fi подключён: %s", data.c_str());
            break;
        case WifiEvent::Disconnected:
            ESP_LOGW("xiaozhi_wifi", "Wi-Fi отключён: %s", data.c_str());
            break;
        case WifiEvent::ConfigModeEnter:
            ESP_LOGI("xiaozhi_wifi", "Открыта точка настройки Pip-Xiaozhi");
            break;
        case WifiEvent::ConfigModeExit:
            ESP_LOGI("xiaozhi_wifi", "Выход из режима настройки Wi-Fi");
            break;
        }
    });

    if (!wifi.Initialize(config)) {
        ESP_LOGE(TAG, "Не удалось инициализировать Wi-Fi");
        return;
    }

    started = true;

    if (SsidManager::GetInstance().GetSsidList().empty()) {
        ESP_LOGI(TAG, "Сохранённой сети нет, запускаю точку настройки");
        wifi.StartConfigAp();
    } else {
        ESP_LOGI(TAG, "Запускаю подключение к сохранённой сети");
        wifi.StartStation();
    }
}

extern "C" bool xiaozhi_wifi_is_connected(void)
{
    return WifiManager::GetInstance().IsConnected();
}
