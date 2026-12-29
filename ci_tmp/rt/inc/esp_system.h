#pragma once
enum esp_reset_reason_t{ESP_RST_POWERON=1}; extern int RESET_REASON; inline esp_reset_reason_t esp_reset_reason(){return (esp_reset_reason_t)RESET_REASON;}
