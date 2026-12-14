# ITE RED – ESP32

Arduino Nano ESP32 měří teplotu (DS18B20), vlhkost (DHT11) a osvětlení (BH1750). Hodnoty ukazuje na OLED a posílá přes Wi-Fi jako MQTT JSON.

**Sestavení:** ESP-IDF 6.1, cíl `esp32s3`. Zkopírujte `main/secrets.example.h` na `main/secrets.h`, vyplňte přístupy a spusťte `idf.py build flash monitor`.
