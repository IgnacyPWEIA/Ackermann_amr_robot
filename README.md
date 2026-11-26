# Ackermann AMR – oprogramowanie platformy badawczej

Repozytorium zawiera oprogramowanie wbudowane oraz aplikację komputerową do kołowego robota mobilnego z układem kierowniczym Ackermanna, zrealizowanego w ramach pracy dyplomowej inżynierskiej na Wydziale Elektrotechniki i Automatyki Politechniki Gdańskiej.

## Zawartość repozytorium

* `firmware/esp32_ackermann.ino` – firmware dla mikrokontrolera ESP32-S3-N8R8 (Arduino/FreeRTOS): obsługa magistrali I²C (BNO085 + 2× VL53L5CX) na rdzeniu 0 oraz serwera WebSocket, portu USB, telemetrii (90 ms), enkoderów w przerwaniach i sterowania LEDC PWM na rdzeniu 1.
* `index.html` – aplikacja operatorsko-diagnostyczna (JavaScript + Three.js): wizualizacja 3D, filtr Kalmana 1D, mapa zajętości 2D, planer A*, algorytmy śledzenia trasy (LQR+FF+I, rollout MPC, Pure Pursuit, Stanley) oraz moduł testów stanowiskowych i eksportu CSV/PNG.

## Uruchomienie aplikacji

1. Pobierz repozytorium (Code -> Download ZIP) i rozpakuj pliki lokalnie.
2. Otwórz plik `index.html` bezpośrednio w przeglądarce (Chrome / Edge).
3. Połącz komputer z siecią Wi-Fi robota (WebSocket `ws://192.168.4.1:81`) lub podłącz ESP32-S3 przewodem USB (Web Serial API, `115200 bit/s`).
