# Autonomiczny Pojazd
Autonomiczny pojazd wykrywający i omijający przeszkody oparty o ESP32-S3. Projekt napisany w oparciu o ESP-IDF z wykorzystaniem FreeRTOS.
<p align="left"><img src="https://github.com/user-attachments/assets/24e7be40-d509-43f0-b22e-bc818f2c459e" width="480"></p>

## Działanie pojazdu
<p>Pojazd podąża za trasą na podstawie wyznaczonego kąta do mety. Przeszkody na trasie są wykrywane za pomocą czujników ultradźwiękowych i omijane wzdłuż ich krawędzi zgodnie z algorytmem Bug2. 
Układ zawiera także czujnik Halla wykrywający pole magnetyczne taśmy wyznaczającej metę i czujnik odbiciowy wykrywający granice planszy.
<br><br>Przejazd uruchamiany jest za pomocą komendy wysyłaniej protokołem BLE, a po zakończeniu przejazdu wysyła dane na temat czasu przejazdu, przejechanej odległości i zużytej energii</p>


