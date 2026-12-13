# Konfiguracja programu SimHub

## 1. Wymagane wtyczki (`Settings -> Plugins`)
* **Custom serial devices** - wysyłanie ramki `SH;` przez USB UART,
* **PersistantTrackerPlugin** - wyliczanie delty czasu okrążenia (OLED),
* **Spotter** - wykrywanie rywali z lewej i prawej strony (Radar 2D),
* **Joystick Plugin** - odczyt przycisku na kierownicy Fanatec,
* **Keyboard Input** - odczyt klawisza `M` z klawiatury komputera.

## 2. Wyłączenie skanera Arduino
W **Arduino -> My Hardware** wyłącz automatyczne skanowanie portów COM, żeby SimHub nie blokował portu ESP32.

## 3. Konfiguracja portu (`Custom serial devices`)
1. Kliknij **Add new serial device**.
2. Wybierz port **COM** płytki ESP32 i ustaw **Baudrate = `115200`**.
3. Opcje **DTR** oraz **RTS** zostaw **odznaczone**.
4. W **Update messages** kliknij **Add message**, ustaw **`30 Hz`**, kliknij **`fx`** i wybierz **NCalc formula**.
5. Wklej wybraną formułę:
   * `ncalc_formula_wheel_button.txt` - przycisk na kierownicy Fanatec,
   * `ncalc_formula_keyboard.txt` - klawisz `M` na klawiaturze PC,
   * `ncalc_formula_both_wheel_and_keyboard.txt` - oba jednocześnie.

## 4. Przypisanie własnego przycisku
Jeśli chcesz użyć innego przycisku na kierownicy niż przykładowy `B08`:
1. Usuń `[InputStatus.JoystickPlugin.Fanatec_Wheel_B08]` z ostatniej linijki.
2. Kliknij **Insert property**, wpisz `JoystickPlugin` i wciśnij wybrany przycisk na kierownicy (wartość zmieni się z `0` na `1`).
3. Kliknij go dwukrotnie, zatwierdź **OK** i ustaw suwak urządzenia u góry na **Enabled**.

## 5. Kalibracja dodatków
* **Car Settings:** `Minimum RPM % = 70%`, `Redline % = 96%`.
* **Spotter -> Settings:** zaznacz **Enable Spotter**.
* **Games:** kliknij **Configure Game** przy używanym symulatorze.
