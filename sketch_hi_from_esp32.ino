#include <WiFi.h>

// === НАСТРОЙКИ HOTSPOT ===
const char* ssid = "vanbahrn-hotspot";     // Имя вашей точки доступа
const char* password = "1357924680";      // Пароль (минимум 8 символов)

// === СТАТИЧЕСКИЙ IP ДЛЯ ESP32 ===
// Мы знаем, что ноутбук имеет IP 10.42.0.1, дадим ESP32 IP 10.42.0.100
IPAddress local_IP(10, 42, 0, 100);
IPAddress gateway(10, 42, 0, 1);    // IP ноутбука
IPAddress subnet(255, 255, 255, 0);
IPAddress primaryDNS(8, 8, 8, 8);
IPAddress secondaryDNS(8, 8, 4, 4);

// === TCP-СЕРВЕР ===
WiFiServer server(3333);

void setup() {
  Serial.begin(115200);
  Serial.println();
  Serial.print("Настройка статического IP... ");

  if (!WiFi.config(local_IP, gateway, subnet, primaryDNS, secondaryDNS)) {
    Serial.println("Ошибка!");
  } else {
    Serial.println("Готово");
  }

  Serial.print("Подключение к ");
  Serial.println(ssid);

  WiFi.begin(ssid, password);

  // Ждём подключения (максимум 10 секунд)
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500);
    Serial.print(".");
    attempts++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nWi-Fi подключён!");
    Serial.print("IP-адрес ESP32: ");
    Serial.println(WiFi.localIP()); // Будет 10.42.0.100
    server.begin();
    Serial.println("TCP-сервер запущен на порту 3333");
  } else {
    Serial.println("\nНе удалось подключиться к Wi-Fi. Проверьте SSID и пароль.");
  }
}

void loop() {
  if (WiFi.status() != WL_CONNECTED) {
    // Если соединение потеряно, пробуем переподключиться
    WiFi.reconnect();
    delay(5000);
    return;
  }

  WiFiClient client = server.accept();
  if (client) {
    Serial.println("Клиент подключён");
    client.println("Привет от ESP32! Время: " + String(millis() / 1000) + " сек");
    client.stop();
    Serial.println("Соединение закрыто");
  }
  delay(10);
}